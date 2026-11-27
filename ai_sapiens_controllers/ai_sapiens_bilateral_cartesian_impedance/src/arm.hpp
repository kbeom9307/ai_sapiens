// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <string>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>

namespace ai_sapiens_cartesian
{
constexpr size_t dof = 7;
using Joints = std::array<double, dof>;
using Axes = std::array<double, 6>;
struct JointRange
{
  Joints lower, upper;
};
struct Gains
{
  Axes stiffness, damping;
  Joints torque_limit;
  double max_linear_speed, max_angular_speed, torque_rate, joint_damping;
};

// Poses, twists, wrenches and Jacobian columns use the same torso frame
// and the origin of the last wrist link. There is no hand/tool offset.
class Arm
{
public:
  Arm(KDL::Chain chain, const KDL::Vector & gravity, const JointRange & range);
  Arm(const Arm &) = delete;
  Arm & operator=(const Arm &) = delete;
  bool observe(const Joints & positions, const Joints & velocities);
  void hold();
  void reset();
  bool step(const KDL::Frame & target, const Gains & gains, double dt);
  const KDL::Frame & pose() const {return measured_;}
  const Joints & effort() const {return effort_;}

private:
  KDL::Chain chain_;
  JointRange range_;
  KDL::ChainFkSolverPos_recursive fk_;
  KDL::ChainJntToJacSolver jac_solver_;
  KDL::ChainDynParam dynamics_;
  KDL::JntArray q_{dof}, gravity_{dof};
  KDL::Jacobian jacobian_{dof};
  Joints dq_{}, effort_{};
  KDL::Frame measured_, reference_;
};
}  // namespace ai_sapiens_cartesian
