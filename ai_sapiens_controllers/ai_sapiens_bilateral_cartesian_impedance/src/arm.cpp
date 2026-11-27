// SPDX-License-Identifier: Apache-2.0
#include "arm.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ai_sapiens_cartesian
{
Arm::Arm(KDL::Chain chain, const KDL::Vector & gravity, const JointRange & range)
: chain_(std::move(chain)), range_(range), fk_(chain_), jac_solver_(chain_), dynamics_(chain_, gravity)
{
  if (chain_.getNrOfJoints() != dof) {
    throw std::invalid_argument("Each EEF chain must contain seven joints");
  }
}

bool Arm::observe(const Joints & positions, const Joints & velocities)
{
  for (size_t j = 0; j < dof; ++j) {
    if (!std::isfinite(positions[j]) || !std::isfinite(velocities[j])) {return false;}
    // The established upper-body feedback tolerance is three degrees.
    if (positions[j] < range_.lower[j] - 0.05236 || positions[j] > range_.upper[j] + 0.05236) {
      return false;
    }
    q_(j) = positions[j];
  }
  dq_ = velocities;
  return fk_.JntToCart(q_, measured_) == 0 && jac_solver_.JntToJac(q_, jacobian_) == 0 &&
         dynamics_.JntToGravity(q_, gravity_) == 0;
}

void Arm::hold() {reference_ = measured_;}

void Arm::reset()
{
  hold();
  effort_.fill(0.);
}

static KDL::Vector limit_norm(const KDL::Vector & vector, double limit)
{
  const double norm = vector.Norm();
  return norm > limit ? vector * (limit / norm) : vector;
}

bool Arm::step(const KDL::Frame & target, const Gains & gains, double dt)
{
  // KDL::diff returns both components in the common base frame. Applying the
  // bounded increments on the left keeps the rotation update in that frame.
  const auto delta = KDL::diff(reference_, target);
  const KDL::Twist increment(limit_norm(delta.vel, gains.max_linear_speed * dt),
    limit_norm(delta.rot, gains.max_angular_speed * dt));
  reference_ = KDL::addDelta(reference_, increment, 1.0);
  const auto error = KDL::diff(measured_, reference_);
  const auto desired_velocity = increment / dt;
  Axes wrench{};
  for (size_t axis = 0; axis < 6; ++axis) {
    double velocity = 0.;
    for (size_t j = 0; j < dof; ++j) {velocity += jacobian_(axis, j) * dq_[j];}
    wrench[axis] = gains.stiffness[axis] * error[axis] +
      gains.damping[axis] * (desired_velocity[axis] - velocity);
  }
  for (size_t j = 0; j < dof; ++j) {
    double torque = gravity_(j) - gains.joint_damping * dq_[j];
    for (size_t axis = 0; axis < 6; ++axis) {torque += jacobian_(axis, j) * wrench[axis];}
    if (!std::isfinite(torque)) {return false;}
    torque = std::clamp(torque, -gains.torque_limit[j], gains.torque_limit[j]);
    const double change = gains.torque_rate * dt;
    effort_[j] += std::clamp(torque - effort_[j], -change, change);
    // At a hard position limit remove any outward effort, including a previous
    // sample's torque still present in the slew limiter.
    if (q_(j) <= range_.lower[j]) {effort_[j] = std::max(0., effort_[j]);}
    if (q_(j) >= range_.upper[j]) {effort_[j] = std::min(0., effort_[j]);}
  }
  return true;
}
}  // namespace ai_sapiens_cartesian
