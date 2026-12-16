from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder

from infrabot_bringup.tool_model import apply_moveit_tool, load_tool


def _nodes(context):
    config = (MoveItConfigsBuilder('infrabot_h7c', package_name='infrabot_moveit_config')
              .planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    source = LaunchConfiguration('tool_profile').perform(context)
    tool = load_tool(source, LaunchConfiguration('robot_ip').perform(context),
                     offline=IfCondition(LaunchConfiguration('use_sim_time')).evaluate(context))
    apply_moveit_tool(config, tool)
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    share = FindPackageShare('infrabot_moveit_config')
    return [
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'moveit.rviz'])],
             parameters=[config.robot_description, config.robot_description_semantic,
                         config.planning_pipelines, config.robot_description_kinematics,
                         config.joint_limits, config.trajectory_execution, clock]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.0.50'),
        DeclareLaunchArgument('tool_profile', default_value='',
                              description='Same controller or SDK JSON profile as bringup'),
        OpaqueFunction(function=_nodes),
    ])
