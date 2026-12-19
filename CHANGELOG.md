# Changelog

## Unreleased

- Add a bench-test-only, opt-in H7C load-transfer and lift preparation workflow. It previews the path in MoveIt, requires operator confirmation and a live supervisory client, and stops on tracking, effort or feedback faults. Validated in loopback and in an arm bench test on 2026-12-19; it is not an emergency-stop system.

- Preserve the MCU hold across time-zero trajectories, cancellation and repeated goals. The real MIT driver uses encoder coordinates and adjusts the position target for changes in arm and tool gravity.
- Verify stationary feedback and the MCU hold at activation. Apply per-joint path and goal tolerances to the real trajectory controller. Rebuild `infrabot_hardware` and `infrabot_bringup` together.
- Load transfer advances the support ramp only while the arm is quiet: motion pauses it, a short support-release transient above 0.05 rad/s must settle within 0.5 s, and a paused transfer fails after 3 s. A compliant stand only unloads by extending, so while the support ramps J2 may rise up to 0.010 rad, J4 up to 0.020 rad and J7 up to 0.008 rad; a sag stays limited to 0.005 rad, and once loaded no joint may move more than 0.0021 rad before the lift. Settling compares joint effort with the commanded MIT spring torque instead of the full model torque, which a raised arm on a compliant stand cannot reach. The lift widens only the J2/J4 trajectory path tolerance by the measured rise; the driver still limits a sag to 0.012 rad. Loading including pauses is limited to 16 s and the client waits 20 s. Lift faults name the joint, measured value, limit, phase, support percentage and feedback age. On a fault the driver waits for the MCU controlled-stop confirmation and keeps `/infrabot/prepare_lift` answering so the client shows the reason instead of a supervision timeout.
- During the lift, J4 feeds its measured upward static friction (1.10 N·m, ramped over 2 s) forward through the MIT spring, and the lift phase accepts the measured J4 breakaway peaks (effort limit 9.5 N·m) and J2/J4 stick-slip velocity spikes (0.20 rad/s). The position bounds are unchanged; a jam at the 0.012 rad limit still exceeds the effort limit. Measured with the arm airborne: J4 holds about 5.8–5.9 N·m against a 6.0 N·m model, resting 1.10 N·m above gravity after an upward approach with breakaway peaks up to 8.2 N·m and speed spikes near 0.12 rad/s.
- After the lift moves, joints it does not drive may rest inside a static friction band (J1 5, J3 6, J5/J6 7, J7 9 mrad; J2/J4 keep 3.1 mrad) and the lift axes accept speed spikes up to 0.25 rad/s; the client applies the same rest band and rise bound in its post-lift check. J7 may rise up to 12 mrad while the stand unloads (measured 8 mrad from a lower seated start).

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
