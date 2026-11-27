# Bilateral Cartesian impedance for K1 7-DOF arms

The ROS 2 Jazzy plugin `ai_sapiens_bilateral_cartesian_impedance/BilateralController` tracks a pair of absolute wrist poses. The left and right EEFs are the URDF origins of `left_wrist_yaw_link` and `right_wrist_yaw_link`. Positions and orientations use `torso_link` coordinates. Finger joints and palm/tool offsets are outside both kinematic chains. A different URDF can supply different frame names if the two chains are disjoint and each contains seven revolute joints.

## Build and configure

In a ROS 2 workspace containing this fork and its dependencies:

```bash
colcon build --packages-select ai_sapiens_bilateral_cartesian_impedance
source install/setup.bash
colcon test --packages-select ai_sapiens_bilateral_cartesian_impedance
colcon test-result --verbose
```

The test suite loads the plugin with paired pose messages and loaned command/state interfaces. To repeat its kinematics, gravity, lifecycle and fault tests with the 7-DOF robot description, set `K1_TEST_URDF` to the absolute path of the expanded K1 URDF when running `colcon test`.

Load [k1_7dof_example.yaml](config/k1_7dof_example.yaml) alongside the seven-axis bringup parameters in the controller manager. In that example the instance is named `bilateral_eef_controller`. Both the manager and the controller need their respective parameters (when using the Jazzy spawner, pass the file with `--param-file`). The example gains, torque caps and slew rates are development values. Select them for the actual arm, payload and actuator limits before physical use.

The plugin claims the 14 arm joints' `position`, `feedforward`, `proportional` and `derivative` command interfaces and reads `position` and `velocity` feedback. Switch both existing arm controllers out in the same strict controller-manager switch that activates this controller. Coordinate the handoff with the upper-body application so it seeds its targets from current feedback before returning to joint mode. Hands retain their own controllers.

## Send targets

Send one `geometry_msgs/msg/PoseArray` on `/bilateral_eef_controller/target_poses` (`~/target_poses` on the instance). Each message contains:

- `header.frame_id` equal to the configured base frame and a current ROS timestamp after activation.
- `poses[0]` for the left wrist and `poses[1]` for the right wrist, in metres and unit quaternions (x, y, z, w). Both are absolute poses in the same frame.
- Both poses even when only one wrist moves. Supply the other wrist's intended hold pose.

Stream fresh targets more often than `target_timeout`. Messages with a wrong frame, wrong count, stale, future or non-increasing timestamp, non-finite position or invalid quaternion are discarded as a pair. A model producing joint targets can calculate these wrist poses by forward kinematics of those targets in the same URDF. The plugin subscribes directly to Cartesian targets.

## Control law and handoff

Each control tick uses both measured joint positions and velocities. Per arm it computes the wrist frame and geometric Jacobian J, limits the linear and angular reference speeds, and evaluates

```text
pose error = [p_ref - p; log(R_ref R_measuredᵀ)]
wrench     = K * pose_error + D * (reference_twist - J * joint_velocity)
torque     = Jᵀ * wrench + model_gravity - joint_damping * joint_velocity
```

K and D are diagonal in the base frame; linear axes precede angular axes. Set them independently in the six-element parameter arrays. The torque output is magnitude and slew limited. At a URDF joint position limit the controller immediately removes outward torque. Joint Kp and Kd are zero during active Cartesian control; commanded joint positions mirror measured positions and the computed torque uses `feedforward`. Redundant elbow motion is damped. Six-dimensional wrist targets do not specify a seventh joint posture.

On activation both references start at the measured wrists. After a target timeout both measured wrist poses are captured once and held. A fresh pair resumes tracking. On deactivation or invalid feedback the plugin clears feedforward and joint stiffness and requests joint damping with `fallback_kd`. Damping alone does not hold the arms against gravity. A feedback or write fault requires a new activation; controller-manager hardware error handling must address disconnected or stale drives. The position tolerance beyond URDF limits is three degrees, matching the K1 upper-body feedback check.

Gravity is a constant vector in the base frame, appropriate for a fixed upright torso. The URDF provides inertia through each wrist. For the attached hand and tool, supply equivalent payload mass (kg) and centre of mass (m in the wrist frame). Example payloads are zero. Tool forces are not measured by this controller and joint torque caps do not prescribe a contact force in newtons.

### K1 with HX4-D12 hands

For an **offline motor-only model**, generate a separate URDF from the expanded 7-DOF description:

```sh
ros2 run ai_sapiens_bilateral_cartesian_impedance model_hx4_motor_mass.py k1.urdf k1_hx4_motor_only.urdf
```

Each HX4-D12 contains twelve XM335-T323-T actuators at 27 g each, giving 0.324 kg of known components per hand. The generator puts each motor's mass at its joint origin at zero finger angles and combines these point masses with the corresponding wrist inertia. This preserves the arm links, joint transforms and wrist EEFs and makes the mass visible to the wrist-ended gravity calculation. Keep the additional payload parameters at zero for this motor-only example. [HX4-D12 parts](https://docs.robotis.com/docs/systems/hx_friends/#hx-friends-hx4-d12) · [XM335-T323-T specifications](https://docs.robotis.com/docs/dxl/model_reference/x_series/xm_series/xm335-t323/#specifications)

The joint origins approximate the motor centres. Palm, frames, sensors, wiring, attached tools and changes in finger configuration are outside this model. For physical gravity compensation with a measured complete assembly, use the original URDF and its payload mass and wrist-frame centre of mass.
