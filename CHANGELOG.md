# Changelog

## 0.2.2 — 2026-12-20

- Preserve the MCU hold across time-zero trajectories, cancellation and repeated goals. The real MIT driver uses encoder coordinates and adjusts the position target for changes in arm and tool gravity. Activation requires a stationary, verified MCU hold. The hardware trajectory controller checks every joint's path and goal errors.
- Add an opt-in, single-use H7C bench lift. The client previews the path, requires operator confirmation and keeps a live lease. After the transfer it rechecks the scene from both the reference and the measured loaded pose to the original endpoint. Rebuild `infrabot_hardware`, `infrabot_bringup` and `infrabot_moveit_config` together.
- Pause the support ramp above 0.02 rad/s. During loading and settling, only J2/J4/J7 may briefly exceed 0.05 rad/s (up to 0.10 rad/s, at most 0.5 s). Their positive rise limits are 10/20/12 mrad, plus J6 up to 7 mrad with the wrist on the stand (measured 4 mrad); sag is limited to 5 mrad. Compare effort to the commanded MIT spring torque. Reject creep above 2.1 mrad once loaded.
- During the commanded lift, ramp in 1.10 N·m of upward J4 friction compensation through the MIT spring over 2 s. Only this phase allows J4 breakaway effort up to 9.5 N·m instead of 7.5 N·m and J2/J4 speeds up to 0.25 rad/s. J2/J4 retain a 12 mrad sag limit and 3.1 mrad settling bound.
- Latch the first lift fault for the supervision client. On a lift guard trip, release the trajectory controller via hardware self-deactivation only after fresh post-stop feedback from all seven drives confirms a stationary, enabled IDLE hold. Keep the hardware error path if the stop cannot be confirmed. A controlled stop is not a drive disable or an emergency stop.

## 0.2.1 — 2026-12-16

- Add an optional tool profile for bringup, MoveIt and RViz. Use an SDK JSON export or read the controller at launch without registering a second telemetry receiver. The seven commanded joints stay unchanged.
- Publish fixed tool frames through robot_state_publisher, plan to `tool_tcp` and optionally add a measured collision box. The driver verifies the selected profile against the MCU before enabling. Empty `tool_profile` keeps the original bare-arm behavior.
- Pin SDK v0.2.3 and require the tool API introduced in v0.2.2 at build time. Check both mock launch variants and run the installed `read_tool` against the SDK loopback controller in CI.

## 0.2.0 — 2026-11-29

- Add an H7C MoveIt 2 planning group and Gazebo Harmonic simulation using the bringup trajectory controller. Both operate on J1–J7.

## 0.1.3 — 2026-11-28

- Builds against SDK 0.2: `find_package(infrabot_sdk 0.2)`, and `infrabot.repos` pins SDK 0.2.1. The SDK calls the driver makes are unchanged.
- Tested on the arm with firmware 0.2.0 (protocol 1.1): `/joint_states` at 1000 Hz, joint trajectories reached within 1 mrad, and a launch on an arm that was already enabled took over from its hold position. Ctrl+C requested a controlled stop and the arm stayed enabled. Taking the telemetry away from the driver made it request a controlled stop too.

## 0.1.2 — 2026-11-24

- `infrabot.repos` pins SDK 0.1.3. Tested on the arm with firmware 0.1.1: `/joint_states` at 1000 Hz and joint trajectories reached.
- The mock-hardware launch test runs in its own ROS domain and checks that the controller manager it reaches loads only `mock_components/GenericSystem` before it sends a goal. Before, the test could reach a running arm in the default domain and move it.

## 0.1.1 — 2026-11-24

- The controller manager runs at 1 kHz instead of 500 Hz, so every trajectory sample reaches the SDK joint stream.

## 0.1.0 — 2026-11-24

- ros2_control system `infrabot_hardware/InfrabotSystem` for J1–J7: position commands streamed at 1 kHz through the SDK, position, velocity and effort states.
- Controlled stop on deactivation and errors. The driver never disables the drives.
- `infrabot_bringup`: URDF with ros2_control, mock hardware option, joint trajectory and forward position controllers, launch file.
- Plugin load test and a mock-hardware launch test.
