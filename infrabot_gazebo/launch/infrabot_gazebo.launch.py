from pathlib import Path
from xml.etree import ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def after_success(process, successor):
    def on_exit(event, context):
        if event.returncode == 0:
            return [successor]
        return [EmitEvent(event=Shutdown(reason=f'{event.process_name} exited with {event.returncode}'))]
    return RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit))


def spawn_description(description):
    """Give the physics stops a small clearance at the commanded zero pose."""
    robot = ET.fromstring(description)
    for name in ('Joint_2', 'Joint_4'):
        limit = robot.find(f"joint[@name='{name}']/limit")
        if float(limit.attrib['lower']) == 0.0:
            # Harmonic/DART can stick at a coincident lower stop, even on a positive command.
            limit.set('lower', '-0.0001')
    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    bringup = Path(get_package_share_directory('infrabot_bringup'))
    world = Path(get_package_share_directory('infrabot_gazebo')) / 'worlds/infrabot_empty.sdf'
    gz_launch = Path(get_package_share_directory('ros_gz_sim')) / 'launch/gz_sim.launch.py'
    headless = LaunchConfiguration('headless')
    description = xacro.process_file(str(bringup / 'urdf/infrabot_h7c.urdf.xacro'),
                                     mappings={'use_gazebo': 'true'}).toxml()
    create = Node(package='ros_gz_sim', executable='create', output='screen',
                  arguments=['-world', 'infrabot', '-string', spawn_description(description),
                             '-name', 'infrabot_h7c', '-allow_renaming', 'true'])

    def spawner(name):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--param-file', str(bringup / 'config/infrabot_controllers.yaml')])

    broadcaster = spawner('joint_state_broadcaster')
    trajectory = spawner('joint_trajectory_controller')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        IncludeLaunchDescription(str(gz_launch), condition=IfCondition(headless),
                                 launch_arguments={'gz_args': f'--headless-rendering -s -r -v 3 "{world}"',
                                                   'on_exit_shutdown': 'true'}.items()),
        IncludeLaunchDescription(str(gz_launch), condition=UnlessCondition(headless),
                                 launch_arguments={'gz_args': f'-r -v 1 "{world}"',
                                                   'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str),
                          'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        after_success(create, broadcaster), after_success(broadcaster, trajectory), create,
    ])
