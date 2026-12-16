# Contributing

Report problems with the ROS 2 version, the firmware and SDK versions, the launch command and the log.

Build the Jazzy workspace as in the [README](README.md). From the workspace root, source the install and run the offline tests.

```bash
source install/setup.bash
colcon test --return-code-on-test-failure --packages-select infrabot_hardware infrabot_bringup infrabot_moveit_config infrabot_gazebo
colcon test-result --verbose
python3 -B src/infrabot-ros2/tools/check_tool_sync.py src/infrabot-sdk
```

The last check compiles the controller fixture from the SDK revision in `infrabot.repos`. It uses loopback and dynamically allocated UDP ports to run the installed `read_tool`, then reads its JSON into MoveIt. No physical controller, drive power or Python SDK wheel is required. The standalone reader accepts `read_tool CONTROLLER_IP [COMMAND_PORT TELEMETRY_PORT]`, with UDP 5001 and 5000 as defaults. Keep tool checks enabled when updating the SDK pin.

Use English commit subjects of the form `type(scope): description`. Changes to the wire protocol belong in [infrabot-firmware](https://github.com/YaolinDong/infrabot-firmware) and [infrabot-sdk](https://github.com/YaolinDong/infrabot-sdk).
