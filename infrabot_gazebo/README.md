English · [简体中文](README.zh-CN.md)

# H7C in Gazebo Harmonic

Build the ROS workspace with Jazzy and infrabot_description 0.1.1, then source its install. In each simulation terminal use a local ROS domain.

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch infrabot_gazebo infrabot_gazebo.launch.py headless:=true
```

Set `headless:=false` for the graphical world. Gazebo owns the controller manager. The bringup YAML configures the joint state broadcaster and position trajectory controller for J1–J7. The physics step is 1 ms; the delivery rate depends on how fast the host runs the world. Check `/clock`, `/joint_states` and `ros2 control list_controllers`. For MoveIt, start `move_group.launch.py` and `moveit_rviz.launch.py` from infrabot_moveit_config with `use_sim_time:=true`. J8 is outside the model.

The Gazebo spawn model gives the lower stops of Joint_2 and Joint_4 a 0.0001 rad clearance below zero. At an exact zero stop, the Harmonic/DART position drive can stick even with a positive position target. ROS still publishes the nominal zero lower limits, and the controller command limits are unchanged.

## Check measured joint tracking

From the root of a built and sourced colcon workspace with no other controller or simulator in this domain:

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
INFRABOT_GAZEBO_TEST_STEP=0.1 colcon test --packages-select infrabot_gazebo --return-code-on-test-failure --ctest-args -R test_joint_step -V
colcon test-result --verbose
```

The headless launch test starts a fresh arm at zero. It checks measured positions after two-second steps and returns on each axis (0.05 rad in CI). J2 and J4 exercise the negative direction by returning to zero. The final six-second trajectory goes from zero to `ready`, holds for five seconds, then returns to zero. Each measured joint must be within 0.01 rad of its target.

## Troubleshooting

If a spawner reports `Failed getting a result from calling /controller_manager/switch_controller`, first check for a leftover Gazebo instance publishing a second `/clock` with `pgrep -af "gz sim"`. Stop the stale simulation before relaunching.

For `Failed to acquire lock in 20 seconds`, the spawner uses a file lock shared across ROS domains. Run `pgrep -af 'controller_manager/spawner'` and stop the leftover spawner from the interrupted launch. Once no spawner holds the lock, a leftover file can be removed with `rm -f "${ROS_HOME:-$HOME/.ros}/locks/ros2-control-controller-spawner.lock"`.
