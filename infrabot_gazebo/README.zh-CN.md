[English](README.md) · 简体中文

# Gazebo Harmonic 中的 H7C

使用 Jazzy 和 infrabot_description 0.1.1 构建工作区，再加载 install 环境。每个仿真终端使用本机 ROS 域。

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch infrabot_gazebo infrabot_gazebo.launch.py headless:=true
```

图形界面使用 `headless:=false`。Gazebo 在仿真进程内运行控制器管理器，从 bringup 的 YAML 加载关节状态广播器和七轴位置轨迹控制器。物理步长为 1 ms，实际发布频率取决于主机运行速度。可检查 `/clock`、`/joint_states` 和 `ros2 control list_controllers`。使用 MoveIt 时分别启动 infrabot_moveit_config 的 `move_group.launch.py` 和 `moveit_rviz.launch.py`，都传入 `use_sim_time:=true`。模型覆盖 J1–J7。

Gazebo 生成实体时，将 Joint_2、Joint_4 的物理下限放在零位以下 0.0001 rad。Harmonic/DART 的位置驱动在精确零下限处可能卡住，即使收到正向目标也不动。ROS 发布的模型和控制器的指令下限仍为零。

## 验证七轴实际跟随

在已构建并加载环境的 colcon 工作区根目录运行，确保同一域内没有其他控制器或仿真器。

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
INFRABOT_GAZEBO_TEST_STEP=0.1 colcon test --packages-select infrabot_gazebo --return-code-on-test-failure --ctest-args -R test_joint_step -V
colcon test-result --verbose
```

无头测试从零位启动，逐轴发送两秒的小目标并返回，用反馈检查全部七轴。CI 的步幅为 0.05 rad。J2、J4 通过从正目标回到零位验证负向运动。最后用六秒从零位到 `ready`，保持五秒，再回零。每轴允许的最大误差为 0.01 rad。

## 排错

若 spawner 报 `Failed getting a result from calling /controller_manager/switch_controller`，先用 `pgrep -af "gz sim"` 查是否有残留仿真实例争用 `/clock`。确认并关闭旧实例后再启动。

若报 `Failed to acquire lock in 20 seconds`，spawner 使用的文件锁跨 ROS 域共享。用 `pgrep -af 'controller_manager/spawner'` 找到并停止上次中断的 launch 遗留的 spawner。确认没有 spawner 持锁后，若仍有残留文件，可用 `rm -f "${ROS_HOME:-$HOME/.ros}/locks/ros2-control-controller-spawner.lock"` 清理。
