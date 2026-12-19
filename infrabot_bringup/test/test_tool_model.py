# SPDX-License-Identifier: Apache-2.0
"""Exercise the SDK JSON format and launch-time model without a controller."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

from infrabot_bringup.tool_model import add_tool, bringup_tool, load_tool, validate_tool

TOOL = dict(id=2, name='Probe A', revision=3, mass_kg=0.31, com_m=[.04, -.01, .03],
            tcp_m=[.1, .02, .003], rpy_rad=[.15, -.2, .35])


def model(mock):
    folder = Path(get_package_share_directory('infrabot_bringup'))
    return xacro.process_file(str(folder / 'urdf/infrabot_h7c.urdf.xacro'),
                              mappings={'use_mock_hardware': 'true' if mock else 'false'}).toxml()


def test_static_support_uses_the_description_in_joint_order_only_on_hardware():
    path = Path(get_package_share_directory('infrabot_description')) / 'config/h7c_friction.yaml'
    friction = yaml.safe_load(path.read_text())
    assert friction['friction_model'] == 'linear'
    key = "ros2_control/hardware/param[@name='static_springs']"
    assert ET.fromstring(model(True)).find(key) is None
    params = ET.fromstring(model(False)).findtext(key)
    assert list(map(float, params.split())) == [
        friction['joints'][f'Joint_{i}']['spring'] for i in range(1, 8)]


def test_real_trajectory_checks_all_seven_joints():
    folder = Path(get_package_share_directory('infrabot_bringup')) / 'config'
    overlay = yaml.safe_load((folder / 'hardware_trajectory.yaml').read_text())
    defaults = overlay['controller_manager']['ros__parameters']['defaults']
    assert defaults['deactivate_controllers_on_hardware_self_deactivate'] is True
    jtc = overlay['joint_trajectory_controller']['ros__parameters']
    assert jtc['interpolate_from_desired_state']
    assert jtc['set_last_command_interface_value_as_state_on_activation']
    assert jtc['constraints'] == {
        f'Joint_{i}': {'trajectory': 0.012, 'goal': 0.009} for i in range(1, 8)}


def test_no_probe_or_implicit_geometry(tmp_path):
    path = tmp_path / 'tool with spaces.json'
    path.write_text(json.dumps(TOOL))
    with pytest.raises(ValueError):
        load_tool('controller', '127.0.0.1', offline=True)
    raw = model(True)
    assert add_tool(raw, load_tool('', '')) == raw
    p = load_tool(str(path), '', offline=True)
    xml = ET.fromstring(add_tool(raw, p))
    assert len(xml.findall("joint[@type='revolute']")) == 7
    assert len(xml.findall("ros2_control/joint")) == 7
    assert xml.find("link[@name='Link_flange']/collision") is None
    assert xml.find("joint[@name='tool_tcp_joint']/parent").get('link') == 'Link_flange'
    assert xml.find("joint[@name='tool_tcp_joint']/origin").attrib == {
        'xyz': '0.1 0.02 0.003', 'rpy': '0.15 -0.2 0.35'}
    assert xml.find("joint[@name='tool_com_joint']/origin").get('xyz') == '0.04 -0.01 0.03'
    assert xml.find("ros2_control/hardware/param[@name='expected_tool']") is None
    with pytest.raises(ValueError):
        add_tool(raw, p, check_hardware=True)


def test_expected_identity_and_explicit_box():
    box = dict(size_m=[.04, .05, .12], center_m=[0, 0, .06], rpy_rad=[0, 0, 0])
    xml = ET.fromstring(add_tool(model(False), dict(TOOL, collision_box=box), check_hardware=True))
    for kind in ('visual', 'collision'):
        tag = xml.find(f"link[@name='Link_flange']/{kind}")
        assert tag.find('geometry/box').get('size') == '0.04 0.05 0.12'
    hw = xml.find('ros2_control/hardware')
    assert hw.findtext("param[@name='expected_tool_name']") == TOOL['name']
    fields = hw.findtext("param[@name='expected_tool']").split()
    assert list(map(float, fields)) == [2, 3, .31, *TOOL['com_m'], *TOOL['tcp_m'], *TOOL['rpy_rad']]


def test_flange_is_the_identity_without_com_or_geometry():
    flange = dict(id=8, name='Flange', revision=0, mass_kg=0, com_m=[0] * 3,
                  tcp_m=[0] * 3, rpy_rad=[0] * 3)
    xml = ET.fromstring(add_tool(model(True), flange))
    assert xml.find("joint[@name='tool_tcp_joint']/origin").attrib == {
        'xyz': '0.0 0.0 0.0', 'rpy': '0.0 0.0 0.0'}
    assert xml.find("link[@name='tool_com']") is None
    assert xml.find("link[@name='Link_flange']/collision") is None
    with pytest.raises(ValueError):
        validate_tool(dict(flange, tcp_m=[0, 0, 0.01]))


def test_mock_rejects_controller_without_a_query(monkeypatch):
    def unexpected_query(*args, **kwargs):
        pytest.fail('Mock launch tried to reach a controller')

    monkeypatch.setattr('infrabot_bringup.tool_model.subprocess.run', unexpected_query)
    with pytest.raises(ValueError, match='local tool_profile'):
        bringup_tool('controller', '127.0.0.2', mock=True)


def test_hardware_preflight(tmp_path, monkeypatch):
    from types import SimpleNamespace
    probes = []

    def query(args, **_kwargs):
        probes.append(args)
        return SimpleNamespace(returncode=0, stdout=json.dumps(TOOL))

    monkeypatch.setattr('infrabot_bringup.tool_model.subprocess.run', query)
    path = tmp_path / 'config.json'
    path.write_text(json.dumps(dict(TOOL, tcp_m=[0, 0, .2])))
    assert bringup_tool('', '127.0.0.2', mock=False) is None
    assert bringup_tool(str(path), '127.0.0.2', mock=True)['tcp_m'][2] == .2
    assert not probes
    with pytest.raises(RuntimeError, match='differs from the planning model'):
        bringup_tool(str(path), '127.0.0.2', mock=False)
    assert probes[0][-1] == '127.0.0.2'
    path.write_text(json.dumps(TOOL))
    assert bringup_tool(str(path), '127.0.0.2', mock=False) == TOOL
    assert bringup_tool('controller', '127.0.0.2', mock=False) == TOOL
    assert len(probes) == 3


@pytest.mark.parametrize('bad', [
    dict(id=8), dict(name='Flange'), dict(revision=0), dict(revision=True), dict(name='a<bad>'),
    dict(mass_kg=-.5), dict(com_m=[0, 0]), dict(tcp_m=[0, 0, 120]), dict(rpy_rad=[0, 0, 90]),
    dict(tcp_m=[0, 0, float('nan')]), dict(collision_box={}),
    dict(collision_box=dict(size_m=[1, 0, .1], center_m=[0, 0, 0], rpy_rad=[0, 0, 0])),
])
def test_invalid_profile(bad):
    with pytest.raises(ValueError):
        validate_tool(dict(TOOL, **bad))
