// SPDX-License-Identifier: Apache-2.0
#include "arm.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <controller_interface/helpers.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <urdf/model.h>

namespace ai_sapiens_cartesian
{
using Callback = controller_interface::CallbackReturn;
using Result = controller_interface::return_type;
using Msg = geometry_msgs::msg::PoseArray;
using Clock = std::chrono::steady_clock;
using Config = controller_interface::InterfaceConfiguration;

struct Target
{
  std::array<KDL::Frame, 2> pose;
  Clock::time_point expires{};
  uint64_t generation = 0;
};

class BilateralController final : public controller_interface::ControllerInterface
{
  using CommandHandle = std::reference_wrapper<hardware_interface::LoanedCommandInterface>;
  using StateHandle = std::reference_wrapper<hardware_interface::LoanedStateInterface>;

public:
  Callback on_init() override
  {
    try {
      auto_declare<std::string>("base_frame", "torso_link");
      auto_declare<std::vector<std::string>>("eef_frames", {"left_wrist_yaw_link", "right_wrist_yaw_link"});
      auto_declare<std::vector<double>>("stiffness", {});
      auto_declare<std::vector<double>>("damping", {});
      auto_declare<std::vector<double>>("torque_limits", {});
      auto_declare<std::vector<double>>("gravity", {0., 0., -9.81});
      for (const auto * side : {"left", "right"}) {
        auto_declare<double>(std::string(side) + ".payload_mass", 0.);
        auto_declare<std::vector<double>>(std::string(side) + ".payload_com", {0., 0., 0.});
      }
      auto_declare<double>("joint_damping", 0.2);
      auto_declare<double>("fallback_kd", 1.);
      auto_declare<double>("max_linear_speed", 0.15);
      auto_declare<double>("max_angular_speed", 0.7);
      auto_declare<double>("max_torque_rate", 30.);
      auto_declare<double>("target_timeout", 0.25);
    } catch (const std::exception & e) {return configuration_error(e.what());}
    return Callback::SUCCESS;
  }

  Callback on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      base_ = get_node()->get_parameter("base_frame").as_string();
      const auto tips = get_node()->get_parameter("eef_frames").as_string_array();
      if (base_.empty() || tips.size() != 2 || tips[0] == tips[1]) {
        throw std::invalid_argument("Expected a base and two distinct EEF frames in left/right order");
      }
      gains_.stiffness = vector_parameter<6>("stiffness", 0.);
      gains_.damping = vector_parameter<6>("damping", 0.);
      gains_.torque_limit = vector_parameter<dof>("torque_limits", 0.);
      for (double v : gains_.torque_limit) {
        if (v <= 0.) {throw std::invalid_argument("torque_limits must be positive");}
      }
      gains_.joint_damping = scalar("joint_damping", true);
      gains_.max_linear_speed = scalar("max_linear_speed");
      gains_.max_angular_speed = scalar("max_angular_speed");
      gains_.torque_rate = scalar("max_torque_rate");
      fallback_kd_ = scalar("fallback_kd");
      timeout_ = scalar("target_timeout");
      const auto gravity = vector_parameter<3>("gravity");
      urdf::Model model;
      KDL::Tree tree;
      if (!model.initString(get_robot_description()) || !kdl_parser::treeFromUrdfModel(model, tree)) {
        throw std::invalid_argument("Cannot parse robot_description");
      }
      commands_.clear();
      states_.clear();
      std::vector<std::string> joints;
      for (size_t side = 0; side < 2; ++side) {
        KDL::Chain chain;
        if (!tree.getChain(base_, tips[side], chain) || chain.getNrOfJoints() != dof) {
          throw std::invalid_argument("Expected seven joints from " + base_ + " to " + tips[side]);
        }
        size_t j = 0;
        JointRange range;
        for (const auto & segment : chain.segments) {
          const auto & joint = segment.getJoint();
          if (joint.getType() == KDL::Joint::Fixed) {continue;}
          const auto & name = joint.getName();
          const auto spec = model.getJoint(name);
          if (std::find(joints.begin(), joints.end(), name) != joints.end() || !spec ||
            !spec->limits || spec->type != urdf::Joint::REVOLUTE ||
            gains_.torque_limit[j] > spec->limits->effort)
          {
            throw std::invalid_argument("Overlapping chains, invalid joint or torque limit: " + name);
          }
          range.lower[j] = spec->limits->lower;
          range.upper[j] = spec->limits->upper;
          ++j;
          joints.push_back(name);
          for (const auto * field : {"position", "feedforward", "proportional", "derivative"}) {
            commands_.push_back(name + "/" + field);
          }
          for (const auto * field : {"position", "velocity"}) {states_.push_back(name + "/" + field);}
        }
        const std::string prefix = side == 0 ? "left." : "right.";
        const double mass = scalar(prefix + "payload_mass", true);
        const auto com = vector_parameter<3>(prefix + "payload_com");
        // Identity transform adds only the lumped tool inertia for gravity.
        // The controlled frame remains exactly the wrist URDF origin.
        chain.addSegment(KDL::Segment("payload", KDL::Joint(KDL::Joint::Fixed),
          KDL::Frame::Identity(), KDL::RigidBodyInertia(mass, {com[0], com[1], com[2]})));
        arms_[side] = std::make_unique<Arm>(chain, KDL::Vector(gravity[0], gravity[1], gravity[2]), range);
      }
      subscription_ = get_node()->create_subscription<Msg>("~/target_poses", rclcpp::QoS(1),
        [this](Msg::ConstSharedPtr msg) {receive(*msg);});
    } catch (const std::exception & e) {return configuration_error(e.what());}
    return Callback::SUCCESS;
  }

  Config command_interface_configuration() const override
  {return {controller_interface::interface_configuration_type::INDIVIDUAL, commands_};}
  Config state_interface_configuration() const override
  {return {controller_interface::interface_configuration_type::INDIVIDUAL, states_};}

  Callback on_activate(const rclcpp_lifecycle::State &) override
  {
    cmd_.clear();
    state_.clear();
    if (!controller_interface::get_ordered_interfaces(command_interfaces_, commands_, "", cmd_)) {
      return configuration_error("Missing arm command interfaces");
    }
    if (!damp()) {return configuration_error("Could not initialize arm commands");}
    if (!controller_interface::get_ordered_interfaces(state_interfaces_, states_, "", state_) ||
      !observe())
    {return configuration_error("Missing arm state interfaces or invalid initial feedback");}
    for (size_t a = 0; a < 2; ++a) {
      arms_[a]->reset();
      hold_pose_[a] = arms_[a]->pose();
    }
    tracking_ = false;
    faulted_ = false;
    for (size_t a = 0; a < 2; ++a) {
      for (size_t j = 0; j < dof; ++j) {
        if (!cmd_[4 * (a * dof + j)].get().set_value(q_[a][j])) {
          return configuration_error("Could not seed joint position from feedback");
        }
      }
    }
    activated_ns_.store(get_node()->now().nanoseconds());
    generation_.fetch_add(1);  // odd while active
    return Callback::SUCCESS;
  }

  Callback on_deactivate(const rclcpp_lifecycle::State &) override
  {
    if (generation_.load() % 2) {generation_.fetch_add(1);}
    const bool ok = damp();
    cmd_.clear();
    state_.clear();
    return ok ? Callback::SUCCESS : Callback::ERROR;
  }

  Result update(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    const double dt = period.seconds();
    if (faulted_ || !(dt > 0.) || dt > timeout_ || !observe()) {return fault();}
    const auto * target = target_buffer_.readFromRT();
    const bool fresh = target && target->generation == generation_.load() &&
      (target->generation % 2) && Clock::now() < target->expires;
    if (tracking_ && !fresh) {
      for (size_t a = 0; a < 2; ++a) {
        arms_[a]->hold();
        hold_pose_[a] = arms_[a]->pose();
      }
    }
    tracking_ = fresh;
    for (size_t a = 0; a < 2; ++a) {
      if (!arms_[a]->step(fresh ? target->pose[a] : hold_pose_[a], gains_, dt)) {return fault();}
    }
    for (size_t a = 0; a < 2; ++a) {
      for (size_t j = 0; j < dof; ++j) {
        const size_t i = 4 * (a * dof + j);
        const double torque = arms_[a]->effort()[j];
        if (!cmd_[i].get().set_value(q_[a][j]) ||
          !cmd_[i + 1].get().set_value(torque) ||
          !cmd_[i + 2].get().set_value(0.) || !cmd_[i + 3].get().set_value(0.))
        {return fault();}
      }
    }
    return Result::OK;
  }

private:
  Callback configuration_error(const std::string & why)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", why.c_str());
    return Callback::ERROR;
  }

  double scalar(const std::string & key, bool allow_zero = false) const
  {
    const double v = get_node()->get_parameter(key).as_double();
    if (!std::isfinite(v) || v < 0. || (!allow_zero && v == 0.)) {
      throw std::invalid_argument("Invalid " + key);
    }
    return v;
  }

  template<size_t N>
  std::array<double, N> vector_parameter(const std::string & key,
    double minimum = -std::numeric_limits<double>::infinity()) const
  {
    const auto values = get_node()->get_parameter(key).as_double_array();
    if (values.size() != N || !std::all_of(values.begin(), values.end(), [minimum](double v) {
        return std::isfinite(v) && v >= minimum;}))
    {throw std::invalid_argument("Invalid size or value for " + key);}
    std::array<double, N> result;
    std::copy(values.begin(), values.end(), result.begin());
    return result;
  }

  void receive(const Msg & msg)
  {
    const uint64_t epoch = generation_.load();
    if (!(epoch % 2) || msg.header.frame_id != base_ || msg.poses.size() != 2 ||
      msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000u) {return;}
    const int64_t stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    const double age = (get_node()->now().nanoseconds() - stamp) * 1e-9;
    if (stamp <= activated_ns_.load() || age < 0. || age >= timeout_ ||
      (last_epoch_ == epoch && stamp <= last_stamp_)) {return;}
    Target pair;
    for (size_t a = 0; a < 2; ++a) {
      const auto & p = msg.poses[a].position;
      const auto & r = msg.poses[a].orientation;
      const double norm = std::hypot(std::hypot(r.x, r.y), std::hypot(r.z, r.w));
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || std::abs(norm - 1.) > 1e-3) {return;}
      pair.pose[a] = KDL::Frame(KDL::Rotation::Quaternion(r.x/norm, r.y/norm, r.z/norm, r.w/norm),
        {p.x, p.y, p.z});
    }
    pair.expires = Clock::now() + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(timeout_ - age));
    pair.generation = epoch;
    target_buffer_.writeFromNonRT(pair);
    last_epoch_ = epoch;
    last_stamp_ = stamp;
  }

  bool observe()
  {
    for (size_t a = 0; a < 2; ++a) {
      Joints velocity;
      for (size_t j = 0; j < dof; ++j) {
        const size_t i = 2 * (a * dof + j);
        const auto q = state_[i].get().get_optional();
        const auto dq = state_[i + 1].get().get_optional();
        if (!q || !dq) {return false;}
        q_[a][j] = *q;
        velocity[j] = *dq;
      }
      if (!arms_[a]->observe(q_[a], velocity)) {return false;}
    }
    return true;
  }

  bool damp()
  {
    bool ok = cmd_.size() == 8 * dof;
    for (size_t i = 0; i + 3 < cmd_.size(); i += 4) {
      ok = cmd_[i + 1].get().set_value(0.) && ok;
      ok = cmd_[i + 2].get().set_value(0.) && ok;
      ok = cmd_[i + 3].get().set_value(fallback_kd_) && ok;
    }
    return ok;
  }

  Result fault()
  {
    faulted_ = true;
    damp();
    return Result::ERROR;
  }

  Gains gains_{};
  std::string base_;
  double timeout_{}, fallback_kd_{};
  std::array<std::unique_ptr<Arm>, 2> arms_;
  std::array<Joints, 2> q_{};
  std::array<KDL::Frame, 2> hold_pose_;
  bool tracking_{false}, faulted_{false};
  std::vector<std::string> commands_, states_;
  std::vector<CommandHandle> cmd_;
  std::vector<StateHandle> state_;
  std::atomic<uint64_t> generation_{0};
  std::atomic<int64_t> activated_ns_{0};
  uint64_t last_epoch_{0};
  int64_t last_stamp_{0};
  realtime_tools::RealtimeBuffer<Target> target_buffer_;
  rclcpp::Subscription<Msg>::SharedPtr subscription_;
};
}  // namespace ai_sapiens_cartesian

PLUGINLIB_EXPORT_CLASS(ai_sapiens_cartesian::BilateralController, controller_interface::ControllerInterface)
