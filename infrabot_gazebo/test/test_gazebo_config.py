from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro


@pytest.mark.parametrize(('args', 'plugin'), [
    ({}, 'infrabot_hardware/InfrabotSystem'),
    ({'use_mock_hardware': 'true'}, 'mock_components/GenericSystem'),
    ({'use_gazebo': 'true'}, 'gz_ros2_control/GazeboSimSystem'),
    ({'use_gazebo': 'true', 'use_mock_hardware': 'true'}, 'gz_ros2_control/GazeboSimSystem'),
])
def test_hardware_selection(args, plugin):
    share = Path(get_package_share_directory('infrabot_bringup'))
    path = share / 'urdf/infrabot_h7c.urdf.xacro'
    robot = ET.fromstring(xacro.process_file(str(path), mappings=args.copy()).toxml())
    assert [p.text for p in robot.findall('ros2_control/hardware/plugin')] == [plugin]
    assert [j.get('name') for j in robot.findall('ros2_control/joint')] == [f'Joint_{i}' for i in range(1, 8)]
    is_gazebo = 'use_gazebo' in args
    assert (robot.find("link[@name='world']") is not None) == is_gazebo
    simulator = robot.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']")
    assert (simulator is not None) == is_gazebo
    if is_gazebo:
        assert robot.find("joint[@name='world_joint']/child").get('link') == 'base_link'
        assert Path(simulator.findtext('parameters')) == share/'config/infrabot_controllers.yaml'
