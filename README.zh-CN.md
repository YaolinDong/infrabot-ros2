[English](README.md) · 简体中文

# InfraBot ROS 2

InfraBot H7C 七轴机械臂的 ROS 2 Jazzy 驱动：基于 [InfraBot SDK](https://github.com/YaolinDong/infrabot-sdk) 的 ros2_control 硬件接口，以及 launch 文件和控制器配置。

| 功能包 | 内容 |
|---|---|
| `infrabot_hardware` | `infrabot_hardware/InfrabotSystem`：J1–J7 位置指令；位置、速度、力矩状态 |
| `infrabot_bringup` | 带 ros2_control 的 URDF、控制器配置和可选工具档案 |
| `infrabot_moveit_config` | MoveIt 2 规划和 RViz，规划末端默认为裸法兰，可选工具 TCP |
| `infrabot_gazebo` | Gazebo Harmonic 裸臂仿真 |

机械臂模型来自 [infrabot_description](https://github.com/YaolinDong/infrabot-description)。

## 编译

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

请在 conda 环境之外编译，让 colcon 使用系统 Python。`infrabot.repos` 固定 [C++ SDK v0.2.3](https://github.com/YaolinDong/infrabot-sdk/releases/tag/v0.2.3) 和 [描述包 v0.1.1](https://github.com/YaolinDong/infrabot-description/tree/v0.1.1)。驱动编译需要 SDK 0.2.2 起提供的工具接口。已有工作区请先核对 `src/infrabot-sdk` 的版本，用新的 C++ SDK 重新编译驱动。单独升级 pip 包不会更新已链接的 C++ 驱动。

## 运行

不接硬件：

```bash
ros2 launch infrabot_bringup infrabot.launch.py use_mock_hardware:=true
```

连接机械臂：

```bash
ros2 launch infrabot_bringup infrabot.launch.py robot_ip:=192.168.0.50
```

用轨迹控制器运动：

```bash
ros2 action send_goal /joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [Joint_1, Joint_2, Joint_3, Joint_4, Joint_5, Joint_6, Joint_7],
    points: [{positions: [0.0, 0.5, 0.0, 0.8, 0.0, 0.3, 0.0], time_from_start: {sec: 5}}]}}"
```

加 `robot_controller:=forward_position_controller` 可改用位置直通控制器。

## 在机械臂上的行为

| 硬件状态 | 驱动做什么 |
|---|---|
| configure | 连接控制器，等待遥测，选择 MIT 驱动模式 |
| activate | **使能 J1–J7**，进入 RT_JOINT，从当前保持位置开始发指令 |
| deactivate、出错 | 受控停止，机械臂保持使能并停在原地 |
| cleanup、shutdown | 断开连接，控制器继续保持机械臂 |

驱动不会主动失能驱动器。指令流中断 100 ms 或遥测过期时，控制器会让机械臂停下。每台 PC 只有一个遥测接收端。运行驱动时，不要在同一台电脑上使用 Qt 控制界面或另一个调用 `Robot.connect()` 的程序。下文的 `read_tool` 和 SDK 示例 18 仅查询工具，不接管遥测。重力补偿、阻抗、导纳和夹爪控制暂未接入 ROS 2。

> [!WARNING]
> 启动 launch 文件会使能机械臂。请先清空工作范围，并接好独立的硬件急停。请阅读 [SAFETY.md](https://github.com/YaolinDong/infrabot/blob/main/SAFETY.md)。

## MoveIt 2

`arm` 规划组默认从 `base_link` 到 `Link_flange`，包含 J1–J7。使用[可选工具档案](#可选工具档案)时，末端为 `tool_tcp`。默认 OMPL 规划器使用 KDL，通过已有的关节轨迹控制器执行。速度上限 3.14 rad/s，加速度 2.0 rad/s² 是可调的工程初值。夹爪未接入。

每个仿真终端先设置本机域，再在三个终端分别启动以下命令。

```bash
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch infrabot_bringup infrabot.launch.py use_mock_hardware:=true launch_rviz:=false
ros2 launch infrabot_moveit_config move_group.launch.py
ros2 launch infrabot_moveit_config moveit_rviz.launch.py
```

`ready` 位姿通过了网格碰撞检查；全零位姿的 Link_2 与 Link_7 接触。预览规划时可选 `ready` 为起点，执行时实际关节状态还须与轨迹起点吻合。上文真机启动命令会使能驱动器，请分开使用真机与仿真会话。

## 仿真

使用 `ros2 launch infrabot_gazebo infrabot_gazebo.launch.py headless:=true` 启动[固定底座 Gazebo Harmonic 模型](infrabot_gazebo/README.zh-CN.md)，此时只运行 Gazebo 的控制器管理器。物理步长 1 ms，使用原始碰撞网格，实际频率取决于主机。两个 MoveIt launch 都传入 `use_sim_time:=true` 以跟随仿真时钟。Gazebo 与 Isaac 使用描述包中的实际限值（3.14 rad/s，J1–J7 力矩依次为 36/36/25/25/9/9/9 N·m）；MoveIt 按 3.14 rad/s 规划，轨迹控制器按轨迹时序执行。直接向控制器发目标时，调用方应给出合适的运动时间。

## 可选工具档案

默认模型仍以 `Link_flange` 为末端。使用标定后的 TCP 时，给 bringup、move_group 和 MoveIt RViz 传入**同一个** `tool_profile`。系统从法兰添加固定坐标系 `tool_tcp`，作为规划末端并发布 TF。质量大于零时还会添加 `tool_com` 质心坐标系。受控关节仍只有 J1–J7。

建议配合[固件 v0.3.1](https://github.com/YaolinDong/infrabot-firmware/releases/tag/v0.3.1) 和 SDK v0.2.3。请先在控制板上完成负载辨识、TCP 位置和方向标定，然后保存并启用对应档案。读取的是当前生效的修订版，草稿和只保存未切换的改动不会替换它。

| `tool_profile` | 使用方式 |
|---|---|
| 省略 | 沿用裸臂模型，跳过工具查询和比对。即使 MCU 启用了工具，规划末端也仍是法兰 |
| JSON 路径 | mock 和离线规划从文件加载。实机 bringup 会在启动前向控制器核对该文件 |
| `controller` | 通过 `robot_ip` 查询当前工具。mock 启动和 `use_sim_time:=true` 的 MoveIt 启动拒绝此选项 |

首次试用时，可以在 mock 环境中使用[测试档案](infrabot_bringup/test/tool_profile.json)。将下方三个启动命令中的 `$HOME/h7c-tool.json` 都换成工作区的 `$HOME/infrabot_ws/src/infrabot-ros2/infrabot_bringup/test/tool_profile.json`。该档案只用于模拟测试。

连接控制板后，可在已加载 ROS 工作区的终端中读取生效档案，查询不会注册新的遥测接收端。请使用尚不存在的文件名，并确认命令成功后再使用输出。

```bash
(set -C && ros2 run infrabot_hardware read_tool 192.168.0.50 > "$HOME/h7c-tool.json")
```

也可以在 SDK 仓库用[示例 18](https://github.com/YaolinDong/infrabot-sdk/blob/v0.2.3/docs/tools.zh-CN.md)执行 `python examples/python/18_tool_info.py --ip 192.168.0.50 --export "$HOME/h7c-tool.json"` 导出相同格式。离线规划使用本地文件，在同一隔离 ROS 域的三个终端分别运行以下命令。

```bash
ros2 launch infrabot_bringup infrabot.launch.py use_mock_hardware:=true launch_rviz:=false tool_profile:="$HOME/h7c-tool.json"
ros2 launch infrabot_moveit_config move_group.launch.py tool_profile:="$HOME/h7c-tool.json"
ros2 launch infrabot_moveit_config moveit_rviz.launch.py tool_profile:="$HOME/h7c-tool.json"
```

实机使用 `tool_profile:=controller` 时，三个启动命令需使用相同的 `robot_ip`。各进程独立读取快照。驱动在配置和激活阶段复核工具名称、槽位、修订号、质量、质心和 TCP。查询失败或参数不匹配会拒绝启动。**实机启动会使能机械臂。** 请先停止运动再更换工具，随后一起重启 bringup、MoveIt 和 RViz。工具查询在 1 kHz 循环之外执行。

**TCP 和质量无法确定碰撞外形。** 需要碰撞盒时，在 JSON 中添加 `collision_box` 对象，把 `size_m`、`center_m`、`rpy_rad` 分别设为法兰坐标系下实测的三元素数组。外形附加在法兰上，用于显示和碰撞检查。默认不添加碰撞盒，也不会修改 Gazebo 或 Isaac 的物理模型。

## 版本兼容

此前实机验证的裸臂组合为固件 0.2.0、SDK 0.2.1、协议 1.1、ROS 2 Jazzy 和 Ubuntu 24.04。关节驱动使用 RT_JOINT。可选的 MCU 工具查询要求协议 1.2 和 `INFRABOT_CAP_TOOL` 能力位。固件 0.3.0 无法回读生效工具。

[Apache-2.0](LICENSE) · [更新记录](CHANGELOG.md) · [参与贡献](CONTRIBUTING.md)

Copyright © 2026 YaolinDong（董耀琳）
