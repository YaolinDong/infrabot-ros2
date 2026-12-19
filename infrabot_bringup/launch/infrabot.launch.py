# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 Yaolin Dong
"""Start the H7C ros2_control stack: real hardware or mock components."""
from ipaddress import IPv4Address

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import xacro

from infrabot_bringup.tool_model import add_tool, bringup_tool


def _stack(context):
    robot_ip = str(IPv4Address(LaunchConfiguration('robot_ip').perform(context)))
    mock = IfCondition(LaunchConfiguration('use_mock_hardware')).evaluate(context)
    robot_controller = LaunchConfiguration('robot_controller')
    lift = IfCondition(LaunchConfiguration('enable_lift_preparation')).evaluate(context)
    if lift and (mock or robot_controller.perform(context) != 'joint_trajectory_controller'):
        raise ValueError('Lift preparation requires the H7C hardware and trajectory controller')
    launch_rviz = LaunchConfiguration('launch_rviz')
    tool = bringup_tool(LaunchConfiguration('tool_profile').perform(context), robot_ip, mock=mock)
    if lift and (not tool or not tool.get('collision_box') or tool['mass_kg'] <= 0):
        raise ValueError('Lift preparation requires a verified tool and a collision box')
    path = PathJoinSubstitution([FindPackageShare('infrabot_bringup'), 'urdf',
                                 'infrabot_h7c.urdf.xacro']).perform(context)
    model = xacro.process_file(path, mappings={
        'robot_ip': robot_ip, 'use_mock_hardware': 'true' if mock else 'false',
        'enable_lift_preparation': 'true' if lift else 'false',
    }).toxml()
    description = ParameterValue(add_tool(model, tool, check_hardware=not mock), value_type=str)
    controllers = PathJoinSubstitution([FindPackageShare('infrabot_bringup'), 'config',
                                        'infrabot_controllers.yaml'])
    controller_files = [controllers]
    if not mock:
        controller_files.append(PathJoinSubstitution([
            FindPackageShare('infrabot_bringup'), 'config', 'hardware_trajectory.yaml']))
    rviz_config = PathJoinSubstitution([FindPackageShare('infrabot_description'), 'rviz',
                                        'infrabot.rviz'])

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=controller_files, output='screen',
             remappings=[('~/robot_description', '/robot_description')]),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager']),
        Node(package='controller_manager', executable='spawner',
             arguments=[robot_controller, '--controller-manager', '/controller_manager']),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             condition=IfCondition(launch_rviz), output='log'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.0.50',
                              description='IP address of the H7C controller'),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='Use mock_components instead of the arm'),
        DeclareLaunchArgument('robot_controller', default_value='joint_trajectory_controller',
                              choices=['joint_trajectory_controller', 'forward_position_controller'],
                              description='Arm controller to start'),
        DeclareLaunchArgument('launch_rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('enable_lift_preparation', default_value='false',
                              description='Opt into the supervised H7C support transfer and lift'),
        DeclareLaunchArgument('tool_profile', default_value='',
                              description='Bare arm by default. Use controller or an SDK JSON file.'),
        OpaqueFunction(function=_stack),
    ])
