from pathlib import Path
from xml.etree import ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory


def share(name):
    return Path(get_package_share_directory(name))


CONFIG = share('infrabot_moveit_config') / 'config'
JOINTS = [f'Joint_{i}' for i in range(1, 8)]


def load(path):
    return yaml.safe_load(path.read_text())


def test_semantic_model():
    srdf = ET.parse(CONFIG / 'infrabot_h7c.srdf').getroot()
    assert srdf.get('name') == 'infrabot_h7c'
    assert srdf.find("group[@name='arm']/chain").attrib == {
        'base_link': 'base_link', 'tip_link': 'Link_flange'}
    assert srdf.find('virtual_joint').attrib == {
        'name': 'world_joint', 'type': 'fixed', 'parent_frame': 'world', 'child_link': 'base_link'}
    assert srdf.find('end_effector').attrib == {
        'name': 'flange', 'parent_link': 'Link_flange', 'group': 'flange', 'parent_group': 'arm'}
    flange = srdf.find("group[@name='flange']")
    assert [(x.tag, x.attrib) for x in flange] == [('link', {'name': 'Link_flange'})]
    links = ['base_link', *(f'Link_{i}' for i in range(1, 8)), 'Link_flange']
    pairs = {(x.get('link1'), x.get('link2')) for x in srdf.findall("disable_collisions[@reason='Adjacent']")}
    assert pairs == set(zip(links, links[1:]))
    for name in ('zero', 'ready'):
        pose = srdf.find(f"group_state[@name='{name}'][@group='arm']")
        values = {j.get('name'): float(j.get('value')) for j in pose.findall('joint')}
        assert set(values) == set(JOINTS)
        expected = dict.fromkeys(JOINTS, 0) if name == 'zero' else load(CONFIG/'initial_positions.yaml')['initial_positions']
        assert values == expected
    assert set(load(CONFIG/'kinematics.yaml')) == {g.get('name') for g in srdf.findall('group')}


def test_optional_tcp_tip():
    from moveit_configs_utils import MoveItConfigsBuilder
    from infrabot_bringup.tool_model import apply_moveit_tool
    config = (MoveItConfigsBuilder('infrabot_h7c', package_name='infrabot_moveit_config')
              .planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    desc = config.robot_description['robot_description']
    apply_moveit_tool(config, None)
    assert config.robot_description['robot_description'] == desc
    apply_moveit_tool(config, dict(id=1, name='Probe', revision=3, mass_kg=.25,
                                  com_m=[0, 0, .02], tcp_m=[0, 0, .1], rpy_rad=[0, 0, .3]))
    srdf = ET.fromstring(config.robot_description_semantic['robot_description_semantic'])
    urdf = ET.fromstring(config.robot_description['robot_description'])
    assert len(urdf.findall("joint[@type='revolute']")) == 7
    assert srdf.find("group[@name='arm']/chain").get('tip_link') == 'tool_tcp'
    assert srdf.find('end_effector').get('parent_link') == 'tool_tcp'
    assert urdf.find("joint[@name='tool_tcp_joint']/child").get('link') == 'tool_tcp'


def test_limits_and_controllers():
    urdf = ET.parse(share('infrabot_description')/'urdf/infrabot_h7c.urdf')
    limits = load(CONFIG/'joint_limits.yaml')['joint_limits']
    assert set(limits) == set(JOINTS)
    for joint, limit in limits.items():
        assert limit['has_velocity_limits'] and limit['has_acceleration_limits']
        assert 0 < limit['max_velocity'] <= min(3.14, float(urdf.find(f"joint[@name='{joint}']/limit").get('velocity')))
        assert limit['max_acceleration'] == 2.0
    name = 'joint_trajectory_controller'
    bringup = load(share('infrabot_bringup')/'config/infrabot_controllers.yaml')
    manager = load(CONFIG/'moveit_controllers.yaml')['moveit_simple_controller_manager']
    assert manager['controller_names'] == [name]
    assert bringup['controller_manager']['ros__parameters'][name]['type'] == 'joint_trajectory_controller/JointTrajectoryController'
    assert manager[name]['type'] == 'FollowJointTrajectory'
    assert manager[name]['action_ns'] == 'follow_joint_trajectory'
    assert manager[name]['joints'] == bringup[name]['ros__parameters']['joints'] == JOINTS
