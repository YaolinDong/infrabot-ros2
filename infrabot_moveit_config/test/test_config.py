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
