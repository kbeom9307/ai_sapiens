// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <thread>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include "arm.hpp"

namespace
{
using namespace ai_sapiens_cartesian;
using namespace std::chrono_literals;
using Controller = controller_interface::ControllerInterface;
using Callback = controller_interface::CallbackReturn;
using Result = controller_interface::return_type;
using Poses = geometry_msgs::msg::PoseArray;

std::string robot_description()
{
  // Exercise exactly the same tests against a local 7-DOF K1 URDF, when available.
  if (const char * path = std::getenv("K1_TEST_URDF")) {
    std::ifstream file(path);
    if (!file) {throw std::runtime_error("Cannot open K1_TEST_URDF");}
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  }
  std::ostringstream xml;
  xml << "<robot name='fixture'><link name='torso_link'/>";
  const std::array<std::string, 7> axes{"0 0 1", "0 1 0", "1 0 0", "0 1 0", "1 0 0", "0 1 0", "0 0 1"};
  for (const std::string side : {"left", "right"}) {
    std::string parent = "torso_link";
    for (size_t i = 0; i < dof; ++i) {
      const auto joint = side + std::to_string(i);
      const auto link = i + 1 == dof ? side + "_wrist_yaw_link" : joint + "_link";
      xml << "<link name='" << link << "'/><joint type='revolute' name='" << joint
          << "'><origin xyz='0.07 0 0.04'/><parent link='" << parent
          << "'/><child link='" << link << "'/><axis xyz='" << axes[i]
          << "'/><limit effort='40' velocity='5' lower='-3.14' upper='3.14'/></joint>";
      parent = link;
    }
  }
  return xml.str() + "</robot>";
}

KDL::Chain chain_for(const std::string & xml, size_t side)
{
  KDL::Tree tree;
  KDL::Chain chain;
  const std::string tip = side == 0 ? "left_wrist_yaw_link" : "right_wrist_yaw_link";
  if (!kdl_parser::treeFromString(xml, tree) || !tree.getChain("torso_link", tip, chain)) {
    throw std::runtime_error("Missing wrist chain");
  }
  return chain;
}

KDL::Frame fk(KDL::Chain & chain, const Joints & q)
{
  KDL::ChainFkSolverPos_recursive solver(chain);
  KDL::JntArray joints(dof);
  for (size_t j = 0; j < dof; ++j) {joints(j) = q[j];}
  KDL::Frame pose;
  if (solver.JntToCart(joints, pose) != 0) {throw std::runtime_error("Invalid fixture");}
  return pose;
}

Joints posture(size_t side)
{return {0.32, side == 0 ? 0.6 : -0.6, -0.35, 0.8, 0.25, -0.18, 0.37};}

JointRange unrestricted_test_range()
{
  JointRange range;
  range.lower.fill(-3.14);
  range.upper.fill(3.14);
  return range;
}

geometry_msgs::msg::Pose to_msg(const KDL::Frame & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.p.x();
  msg.position.y = pose.p.y();
  msg.position.z = pose.p.z();
  pose.M.GetQuaternion(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
  return msg;
}

TEST(WristMath, SixAxisTorqueMatchesVirtualWorkAtBothWristOrigins)
{
  const auto xml = robot_description();
  for (size_t side = 0; side < 2; ++side) {
    auto chain = chain_for(xml, side);
    const auto q = posture(side);
    Arm arm(chain, KDL::Vector::Zero(), unrestricted_test_range());
    ASSERT_TRUE(arm.observe(q, {}));
    const KDL::Frame measured = fk(chain, q);
    Gains gains{};
    gains.stiffness.fill(1.);
    gains.torque_limit.fill(100.);
    gains.max_linear_speed = gains.max_angular_speed = gains.torque_rate = 1000.;
    for (int axis = 0; axis < 6; ++axis) {
      KDL::Twist offset = KDL::Twist::Zero();
      offset[axis] = 0.01;
      arm.reset();
      ASSERT_TRUE(arm.step(KDL::addDelta(measured, offset, 1.), gains, 0.01));
      // Independent numerical pose derivative, including angular axes in torso coordinates.
      for (size_t j = 0; j < dof; ++j) {
        constexpr double h = 1e-4;
        auto plus = q, minus = q;
        plus[j] += h;
        minus[j] -= h;
        const auto column = KDL::diff(fk(chain, minus), fk(chain, plus), 2. * h);
        EXPECT_NEAR(arm.effort()[j], 0.01 * column[axis], 1e-7);
      }
    }
  }
}

TEST(WristMath, DampingDissipatesEnergyAndTorqueIsSlewAndMagnitudeLimited)
{
  auto chain = chain_for(robot_description(), 1);
  Arm arm(chain, KDL::Vector::Zero(), unrestricted_test_range());
  Joints dq{};
  dq.fill(0.4);
  ASSERT_TRUE(arm.observe(posture(1), dq));
  arm.reset();
  Gains gains{};
  gains.damping.fill(20.);
  gains.joint_damping = 1.;
  gains.torque_limit.fill(0.02);
  gains.max_linear_speed = gains.max_angular_speed = 1.;
  gains.torque_rate = 0.5;
  Joints last{};
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(arm.step(arm.pose(), gains, 0.01));
    double power = 0.;
    for (size_t j = 0; j < dof; ++j) {
      EXPECT_LE(std::abs(arm.effort()[j]), 0.02000001);
      EXPECT_LE(std::abs(arm.effort()[j] - last[j]), 0.00500001);
      power += arm.effort()[j] * dq[j];
    }
    EXPECT_LT(power, 0.);
    last = arm.effort();
  }
}

TEST(WristMath, JointLimitSuppressesOutwardTorque)
{
  auto chain = chain_for(robot_description(), 0);
  auto q = posture(0);
  auto range = unrestricted_test_range();
  range.upper[0] = q[0];
  Arm arm(chain, KDL::Vector::Zero(), range);
  Gains gains{};
  gains.joint_damping = 1.;
  gains.torque_limit.fill(2.);
  gains.max_linear_speed = gains.max_angular_speed = gains.torque_rate = 100.;
  Joints velocity{};
  velocity[0] = -0.4;
  ASSERT_TRUE(arm.observe(q, velocity));
  arm.reset();
  ASSERT_TRUE(arm.step(arm.pose(), gains, 0.01));
  EXPECT_EQ(arm.effort()[0], 0.);
  velocity[0] = 0.4;
  ASSERT_TRUE(arm.observe(q, velocity));
  ASSERT_TRUE(arm.step(arm.pose(), gains, 0.01));
  EXPECT_LT(arm.effort()[0], 0.);
  q[0] += 0.06;
  EXPECT_FALSE(arm.observe(q, velocity));
}

TEST(WristMath, WristPayloadChangesGravityTorqueButNotControlledPose)
{
  const auto q = posture(1);
  auto bare = chain_for(robot_description(), 1);
  auto loaded = bare;
  const KDL::Vector com(0.04, 0.02, -0.06);
  constexpr double mass = 0.4;
  loaded.addSegment(KDL::Segment("payload", KDL::Joint(KDL::Joint::Fixed),
    KDL::Frame::Identity(), KDL::RigidBodyInertia(mass, com)));
  const KDL::Vector gravity(0., 0., -9.81);
  Arm empty(bare, gravity, unrestricted_test_range());
  Arm payload(loaded, gravity, unrestricted_test_range());
  Gains gains{};
  gains.torque_limit.fill(100.);
  gains.max_linear_speed = gains.max_angular_speed = gains.torque_rate = 1000.;
  for (auto * arm : {&empty, &payload}) {
    ASSERT_TRUE(arm->observe(q, {}));
    arm->reset();
    ASSERT_TRUE(arm->step(arm->pose(), gains, 0.1));
  }
  EXPECT_TRUE(KDL::Equal(empty.pose(), payload.pose(), 1e-12));
  for (size_t j = 0; j < dof; ++j) {
    auto plus = q, minus = q;
    constexpr double h = 1e-5;
    plus[j] += h;
    minus[j] -= h;
    const double dh = (fk(bare, plus) * com).z() - (fk(bare, minus) * com).z();
    EXPECT_NEAR(payload.effort()[j] - empty.effort()[j], mass * 9.81 * dh / (2*h), 1e-7);
  }
}

class Plugin : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    ctrl = loader.createSharedInstance("ai_sapiens_bilateral_cartesian_impedance/BilateralController");
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "bilateral_eef_controller";
    params.controller_manager_update_rate = 500;
    params.robot_description = robot_description();
    params.node_options = ctrl->define_custom_node_options();
    params.node_options.parameter_overrides({
      rclcpp::Parameter("stiffness", std::vector<double>(6, 10.)),
      rclcpp::Parameter("damping", std::vector<double>(6, 0.)),
      rclcpp::Parameter("torque_limits", std::vector<double>(7, 3.)),
      rclcpp::Parameter("gravity", std::vector<double>(3, 0.)),
      rclcpp::Parameter("target_timeout", 0.35)});
    ASSERT_EQ(ctrl->init(params), Result::OK);
    ASSERT_EQ(ctrl->configure().label(), "inactive");
    const auto cmd_names = ctrl->command_interface_configuration().names;
    const auto state_names = ctrl->state_interface_configuration().names;
    ASSERT_EQ(cmd_names.size(), 56u);
    ASSERT_EQ(state_names.size(), 28u);
    for (size_t a = 0; a < 2; ++a) {
      auto chain = chain_for(params.robot_description, a);
      rest.poses.push_back(to_msg(fk(chain, posture(a))));
      for (size_t j = 0; j < dof; ++j) {feedback[2 * (a * dof + j)] = posture(a)[j];}
    }
    rest.header.frame_id = "torso_link";
    std::vector<hardware_interface::LoanedCommandInterface> lc;
    std::vector<hardware_interface::LoanedStateInterface> ls;
    ch.reserve(cmd_names.size());
    sh.reserve(state_names.size());
    // Supply the handles in reverse order, as a hardware resource manager may.
    for (size_t i = cmd_names.size(); i-- > 0;) {
      const auto p = cmd_names[i].find('/');
      ch.emplace_back(cmd_names[i].substr(0, p), cmd_names[i].substr(p + 1), &output[i]);
      lc.emplace_back(ch.back());
    }
    for (size_t i = state_names.size(); i-- > 0;) {
      const auto p = state_names[i].find('/');
      sh.emplace_back(state_names[i].substr(0, p), state_names[i].substr(p + 1), &feedback[i]);
      ls.emplace_back(sh.back());
    }
    ctrl->assign_interfaces(std::move(lc), std::move(ls));
    ASSERT_EQ(ctrl->get_node()->activate().label(), "active");
    executor.add_node(ctrl->get_node()->get_node_base_interface());
    pub = sender.create_publisher<Poses>("/bilateral_eef_controller/target_poses", 1);
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!pub->get_subscription_count() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_GT(pub->get_subscription_count(), 0u);
  }

  void TearDown() override
  {
    if (ctrl) {
      if (ctrl->get_node()->get_current_state().label() == "active") {ctrl->get_node()->deactivate();}
      ctrl->release_interfaces();
      ctrl.reset();
    }
  }
  void send(Poses msg, bool stamp = true)
  {
    if (stamp) {msg.header.stamp = sender.now();}
    pub->publish(msg);
    const auto end = std::chrono::steady_clock::now() + 25ms;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }
  Result tick() {return ctrl->update(sender.now(), rclcpp::Duration::from_seconds(0.01));}
  double peak(size_t a)
  {
    double value = 0.;
    for (size_t j = 0; j < dof; ++j) {value = std::max(value, std::abs(output[4*(a*dof+j)+1]));}
    return value;
  }
  pluginlib::ClassLoader<Controller> loader{"controller_interface", "controller_interface::ControllerInterface"};
  std::array<double, 56> output{};
  std::array<double, 28> feedback{};
  std::vector<hardware_interface::CommandInterface> ch;
  std::vector<hardware_interface::StateInterface> sh;
  std::shared_ptr<Controller> ctrl;
  rclcpp::Node sender{"eef_test_sender"};
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<Poses>::SharedPtr pub;
  Poses rest;
};

TEST_F(Plugin, IndependentWristTargetsAndTimeoutHold)
{
  auto target = rest;
  target.poses[1].position.x += 0.02;
  send(target);
  ASSERT_EQ(tick(), Result::OK);
  EXPECT_NEAR(peak(0), 0., 1e-8);
  EXPECT_GT(peak(1), 1e-5);
  for (size_t j = 0; j < 14; ++j) {
    EXPECT_DOUBLE_EQ(output[4*j], feedback[2*j]);
    EXPECT_DOUBLE_EQ(output[4*j+2], 0.);
    EXPECT_DOUBLE_EQ(output[4*j+3], 0.);
  }
  std::this_thread::sleep_for(370ms);
  ASSERT_EQ(tick(), Result::OK);
  EXPECT_NEAR(peak(1), 0., 1e-8);
  // The timeout hold reference is captured once, not updated with every sample.
  feedback[2 * dof] += 0.02;
  ASSERT_EQ(tick(), Result::OK);
  EXPECT_GT(peak(1), 1e-5);
}

TEST_F(Plugin, MalformedStaleAndPreviousActivationPairsAreIgnored)
{
  auto target = rest;
  target.poses[0].position.x += 0.04;
  auto bad = target;
  bad.poses[1].orientation.w = std::numeric_limits<double>::quiet_NaN();
  send(bad);
  bad = target;
  bad.header.frame_id = "pelvis";
  send(bad);
  bad = target;
  bad.poses.resize(1);
  send(bad);
  bad = target;
  bad.header.stamp = sender.now() - rclcpp::Duration::from_seconds(2.);
  send(bad, false);
  ASSERT_EQ(tick(), Result::OK);
  EXPECT_NEAR(peak(0), 0., 1e-8);
  target.header.stamp = sender.now();
  send(target, false);
  bad = rest;
  bad.header.stamp = rclcpp::Time(target.header.stamp) - rclcpp::Duration::from_seconds(0.001);
  send(bad, false);
  ASSERT_EQ(tick(), Result::OK);
  EXPECT_GT(peak(0), 1e-5);
  EXPECT_EQ(ctrl->get_node()->deactivate().label(), "inactive");
  EXPECT_EQ(ctrl->get_node()->activate().label(), "active");
  send(target, false);
  ASSERT_EQ(tick(), Result::OK);
  EXPECT_NEAR(peak(0), 0., 1e-8);
}

TEST_F(Plugin, InvalidFeedbackDampsBothArmsAndLatchesFault)
{
  auto target = rest;
  target.poses[1].position.x += 0.03;
  send(target);
  ASSERT_EQ(tick(), Result::OK);
  ASSERT_GT(peak(1), 1e-5);
  feedback[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(tick(), Result::ERROR);
  feedback[3] = 0.;
  EXPECT_EQ(tick(), Result::ERROR);
  for (size_t j = 0; j < 14; ++j) {
    EXPECT_DOUBLE_EQ(output[4*j+1], 0.);
    EXPECT_DOUBLE_EQ(output[4*j+2], 0.);
    EXPECT_DOUBLE_EQ(output[4*j+3], 1.);
  }
}
}  // namespace
