# Changelog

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
