English · [简体中文](README.zh-CN.md)

# InfraBot ROS 2

ROS 2 Jazzy driver for the InfraBot H7C seven-axis arm. It is a ros2_control hardware interface built on the [InfraBot SDK](https://github.com/YaolinDong/infrabot-sdk), plus launch files and controller configuration.

| Package | Contents |
|---|---|
| `infrabot_hardware` | `infrabot_hardware/InfrabotSystem`: J1–J7 position commands; position, velocity and effort states |
| `infrabot_bringup` | URDF with ros2_control, controller configuration and optional tool profiles |
| `infrabot_moveit_config` | MoveIt 2 and RViz with a flange or tool TCP planning tip |
| `infrabot_gazebo` | Gazebo Harmonic simulation of the bare arm |

The robot model comes from [infrabot_description](https://github.com/YaolinDong/infrabot-description).

## Build

```bash
sudo apt install python3-vcstool python3-colcon-common-extensions python3-rosdep libssl-dev
source /opt/ros/jazzy/setup.bash
mkdir -p ~/infrabot_ws/src && cd ~/infrabot_ws/src
git clone https://github.com/YaolinDong/infrabot-ros2.git
vcs import . < infrabot-ros2/infrabot.repos
cd ~/infrabot_ws
rosdep install --from-paths src --ignore-src -y --skip-keys infrabot_sdk
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DINFRABOT_BUILD_GUI=OFF
source install/setup.bash
```

Build outside a conda environment so that colcon uses the system Python. `infrabot.repos` pins the [C++ SDK v0.2.3](https://github.com/YaolinDong/infrabot-sdk/releases/tag/v0.2.3) and [description v0.1.1](https://github.com/YaolinDong/infrabot-description/tree/v0.1.1). Compilation requires the tool API introduced in SDK 0.2.2. In an existing workspace, check the revision of `src/infrabot-sdk` and rebuild the driver against the new C++ SDK. Updating the pip package alone leaves the linked driver unchanged.

## Run

Without hardware:

```bash
ros2 launch infrabot_bringup infrabot.launch.py use_mock_hardware:=true
```

Check the [hardware precautions](#behaviour-on-the-arm) before starting the bare arm.

```bash
ros2 launch infrabot_bringup infrabot.launch.py robot_ip:=192.168.0.50
```

Try a trajectory in the mock session above. This example uses an absolute seven-joint goal.

```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [Joint_1, Joint_2, Joint_3, Joint_4, Joint_5, Joint_6, Joint_7],
    points: [{positions: [0.0, 0.5, 0.0, 0.8, 0.0, 0.3, 0.0], time_from_start: {sec: 5}}]}}"
```

`robot_controller:=forward_position_controller` starts a forward position controller instead.

## Behaviour on the arm

| Hardware state | What the driver does |
|---|---|
| configure | Connects, waits for telemetry and selects the MIT drive profile |
| activate | **Enables J1–J7**, verifies a stationary IDLE hold, enters RT_JOINT and streams from the MCU hold |
| deactivate, error | Controlled stop. The arm stays enabled and holds |
| cleanup, shutdown | Disconnects. The controller keeps holding the arm |

The driver never disables the drives. The controller stops the arm if the stream stops for 100 ms or telemetry goes stale. There is one telemetry receiver per PC. While the driver runs, keep the Qt panel and other programs calling `Robot.connect()` closed on this PC. The `read_tool` command below and SDK example 18 query the tool without taking over telemetry. The MCU's hand-guiding, impedance, admittance and gripper modes remain separate.

> [!WARNING]
> Starting the launch file enables the arm. Clear the workspace and wire an independent hardware emergency stop first. Read [SAFETY.md](https://github.com/YaolinDong/infrabot/blob/main/SAFETY.md).

### Position commands under load

Rebuild `infrabot_hardware` and `infrabot_bringup` together. The real driver requires calibrated zeros, telemetry v3 and MCU hold readback. Return to IDLE before activation. The driver checks for 40 ms of stationary feedback from all seven drives with zero velocity and torque feed-forward. An activation failure can leave the arm enabled.

Use measured joint angles for planning and for both position controllers. The driver captures the measured pose `q0` and the MCU's holding command `h0` once at activation. For a desired pose `q`, the MIT position target is `h0 + (q - q0) + (G(q) - G(q0)) / Kp`. The model uses the upright H7C, its identified spring terms and the selected tool's mass and flange-relative CoM. Torque feed-forward stays zero. Keep the load unchanged. A mechanical rest bearing part of the weight can invalidate the initial support estimate.

The [hardware trajectory defaults](infrabot_bringup/config/hardware_trajectory.yaml) check every encoder against the geometric trajectory within 0.012 rad along the path and 0.009 rad at the goal, with 0.5 s to settle. Check the action result. A large tracking error aborts the goal. A supported target outside the joint limits, excessive support or a discontinuous command causes a driver error and controlled stop. Stream continuous references to the forward controller. Mock, Gazebo and Isaac keep their own behavior.

### Experimental lift from a rest (H7C test fixture only)

The default driver does **not** transfer weight from a rest. `enable_lift_preparation:=true` is a separate, single-use hardware test for a verified upright H7C, an empty calibrated gripper with a checked collision box, and a stationary folded pose. Use only the trajectory controller and an isolated ROS domain. It was bench-tested on the arm on 2026-12-19 (load transfer, lift and a J7 round trip); it is a test fixture, not a safety-rated interlock.

With that driver and `move_group` using the same profile, `ros2 run infrabot_moveit_config prepare_lift --robot-ip <IP> --tool-profile <JSON>` checks the current pose and previews 56 samples. Without `--execute` it never requests load transfer or a trajectory. The driver itself enables the arm. With `--execute`, the client asks for `LIFT`, checks the scene and start again, and supervises a gradual J2/J4/J7 support adjustment before asking J2 and J4 to each advance 0.110 rad in 14 s. It does not rotate the wrist or return automatically. The client records the preview and feedback under `lift-logs/` unless `--log-dir` is provided.

Motion above 0.02 rad/s pauses the ramp. During loading and settling only J2/J4/J7 may briefly exceed 0.05 rad/s, with an immediate ceiling of 0.10 rad/s and a 0.5 s persistence limit. The J4 effort limit is 7.5 N·m during transfer; 9.5 N·m is allowed only during the commanded lift. After transfer the client samples paths from both the reference and the measured loaded pose to the original endpoint. It does not add the rise to the target. These discrete checks cannot cover every possible physical path.

A lift guard trip requests orderly trajectory deactivation and release of command interfaces only after all seven drives have returned fresh feedback confirming a stationary, enabled IDLE hold after STOP. The state broadcaster can remain active. The first fault stays available until cleanup; direct reactivation is blocked. Missing telemetry or an unconfirmed stop remains a hardware error. A successful trajectory result means the configured tolerances were met, not that J7 returned exactly to its initial angle. For repeatability tests compare all returns to the first start.

The support ramp can move the arm even before the trajectory. A collision box, joint torques and calculated tool height do not prove clearance or release from the rest. Check the actual fixture, tool, cables and fall protection, keep everyone outside the workspace and have an independent emergency stop available. Do not push an enabled arm. On a fault, verify the stop and investigate before any restart; the drives may still be enabled. The ROS supervision service is not a safety-rated interlock.

## MoveIt 2

The seven-joint `arm` group plans from `base_link` to `Link_flange` by default. With an [optional tool profile](#optional-tool-profile), the tip becomes `tool_tcp`. The default OMPL planner uses KDL and sends trajectories to the existing joint trajectory controller. Speed is limited to 3.14 rad/s. The 2.0 rad/s² acceleration limit is a tunable planning default. The gripper has no planning group.

For a mock session, set the local domain in each terminal and launch the following commands in separate terminals.

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch infrabot_bringup infrabot.launch.py use_mock_hardware:=true launch_rviz:=false
ros2 launch infrabot_moveit_config move_group.launch.py
ros2 launch infrabot_moveit_config moveit_rviz.launch.py
```

The named `ready` state passed mesh collision checking. The all-zero state has contact between Link_2 and Link_7. For planning previews select a valid start such as `ready`; execution also requires the measured start state to match the trajectory. The real-arm launch in **Run** enables drives. Keep hardware and simulation sessions separate.

## Simulation

Launch the fixed-base [Gazebo Harmonic model](infrabot_gazebo/README.md) with `ros2 launch infrabot_gazebo infrabot_gazebo.launch.py headless:=true`. Use it in place of mock bringup. Gazebo runs physics at a nominal 1 ms step and publishes the simulation clock; pass `use_sim_time:=true` to both MoveIt launch files. The full collision meshes are included. Wall-clock rates depend on the host. Gazebo and Isaac use the description package limits (3.14 rad/s and 36/36/25/25/9/9/9 N·m for J1–J7); MoveIt applies its 3.14 rad/s planning limit and the trajectory controller follows the timed commands. Direct trajectory clients must supply appropriately timed goals.

## Optional tool profile

The default model ends at `Link_flange`. For a calibrated TCP, pass the **same** `tool_profile` to bringup, move_group and MoveIt RViz. A fixed joint from `Link_flange` to `tool_tcp` supplies the planning tip and TF. A tool with positive mass also gets a `tool_com` frame. J1–J7 remain the only commanded joints.

Use [firmware v0.3.1](https://github.com/YaolinDong/infrabot-firmware/releases/tag/v0.3.1) with SDK v0.2.3. Identify the payload and calibrate TCP position and orientation on the controller, then save and activate the profile. Queries return the applied revision. Drafts and saved edits stay separate until applied.

| `tool_profile` | Behavior |
|---|---|
| Omitted | Use the bare arm for planning and gravity changes. Skip tool queries even if a tool is active on the MCU |
| Path to a JSON file | Mock hardware and offline planning read the file. Hardware bringup checks it against the controller before starting |
| `controller` | Read the applied profile from `robot_ip`. Mock bringup and MoveIt with `use_sim_time:=true` reject this option |

For a first mock session without a board, use the [test profile](infrabot_bringup/test/tool_profile.json). Replace `$HOME/h7c-tool.json` in all three launch commands below with `$HOME/infrabot_ws/src/infrabot-ros2/infrabot_bringup/test/tool_profile.json`. Use that example only with mock hardware.

With the board connected and the ROS workspace sourced, the following read-only query creates a snapshot without registering for telemetry. Use an unused file name and check that the command succeeds before using its output.

```bash
(set -C && ros2 run infrabot_hardware read_tool 192.168.0.50 > "$HOME/h7c-tool.json")
```

Alternatively use [SDK example 18](https://github.com/YaolinDong/infrabot-sdk/blob/v0.2.3/docs/tools.md) to export the same JSON with `python examples/python/18_tool_info.py --ip 192.168.0.50 --export "$HOME/h7c-tool.json"` in the SDK checkout. For offline planning use a local file. Run the following launches in separate terminals with the same isolated ROS domain.

```bash
ros2 launch infrabot_bringup infrabot.launch.py use_mock_hardware:=true launch_rviz:=false tool_profile:="$HOME/h7c-tool.json"
ros2 launch infrabot_moveit_config move_group.launch.py tool_profile:="$HOME/h7c-tool.json"
ros2 launch infrabot_moveit_config moveit_rviz.launch.py tool_profile:="$HOME/h7c-tool.json"
```

When using `tool_profile:=controller` on hardware, pass the same `robot_ip` to all three launch files. Each process takes its own snapshot. The driver verifies the name, slot, revision, mass, center of mass and TCP during configuration and activation. A missing reply or mismatch blocks startup. **Hardware launch enables the arm.** Stop motion before changing tools, then restart bringup, MoveIt and RViz together. Queries run outside the 1 kHz loop.

**TCP and mass do not describe collision geometry.** To model a tool as a box, add a `collision_box` object to the JSON file. Set `size_m`, `center_m` and `rpy_rad` to three-element arrays measured in the flange frame. The box is added to the flange for visualization and collision checking. No box is added automatically. This option does not update a Gazebo or Isaac physics model.

## Compatibility

The previous bare-arm hardware test used firmware 0.2.0, SDK 0.2.1 and protocol 1.1 on ROS 2 Jazzy and Ubuntu 24.04. The joint driver uses RT_JOINT. The optional MCU tool query requires protocol 1.2 with `INFRABOT_CAP_TOOL`. Firmware 0.3.0 cannot report the active tool.

[Apache-2.0](LICENSE) · [Changelog](CHANGELOG.md) · [Contributing](CONTRIBUTING.md)

Copyright © 2026 YaolinDong (董耀琳)
