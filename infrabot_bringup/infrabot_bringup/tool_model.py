# SPDX-License-Identifier: Apache-2.0
"""One fixed tool snapshot for robot_state_publisher, ros2_control and MoveIt."""
import json
import math
from pathlib import Path
import re
import subprocess
import xml.etree.ElementTree as ET


def _number(x, limit):
    return type(x) in (int, float) and -limit <= x <= limit and math.isfinite(x)


def _vector(values, limit):
    return isinstance(values, list) and len(values) == 3 and all(_number(v, limit) for v in values)


def validate_tool(p):
    """Validate the SDK export. An optional box is measured independently."""
    required = {'name', 'id', 'revision', 'mass_kg', 'com_m', 'tcp_m', 'rpy_rad'}
    if not isinstance(p, dict) or set(p) - {'collision_box'} != required:
        raise ValueError('Expected an InfraBot tool profile with SI units')
    if (type(p['id']) is not int or not 0 <= p['id'] <= 8 or
            type(p['revision']) is not int or not 0 <= p['revision'] <= 65535 or
            not isinstance(p['name'], str) or p['name'].strip() != p['name'] or
            not re.fullmatch(r'[a-zA-Z0-9_ -]{1,13}', p['name'])):
        raise ValueError('Invalid tool identity')
    if (not _number(p['mass_kg'], 10) or p['mass_kg'] < 0 or
            not _vector(p['com_m'], 1) or not _vector(p['tcp_m'], 1) or
            not _vector(p['rpy_rad'], 3.14160)):
        raise ValueError('Invalid mass, CoM or TCP. Check metres, kg and radians.')
    if p['id'] == 8:
        if (p['name'] != 'Flange' or p['revision'] or p['mass_kg'] or
                any(p['com_m'] + p['tcp_m'] + p['rpy_rad']) or 'collision_box' in p):
            raise ValueError('Flange must be the bare identity frame')
    elif not p['revision'] or p['name'] == 'Flange':
        raise ValueError('A saved tool needs its own name and revision')
    if 'collision_box' in p:
        b = p['collision_box']
        if (not isinstance(b, dict) or set(b) != {'size_m', 'center_m', 'rpy_rad'} or
                not _vector(b['size_m'], 2) or min(b['size_m']) <= 0 or
                not _vector(b['center_m'], 1) or not _vector(b['rpy_rad'], 3.14160)):
            raise ValueError('Invalid collision_box in flange coordinates')
    return p


def load_tool(source, robot_ip, *, offline=False):
    """No network access by default or for a file. Never probe from a mock launch."""
    if not source:
        return None
    if source == 'controller':
        if offline:
            raise ValueError('Offline launch requires a local tool_profile JSON file')
        from ament_index_python.packages import get_package_prefix
        reader = Path(get_package_prefix('infrabot_hardware')) / 'lib/infrabot_hardware/read_tool'
        result = subprocess.run([str(reader), robot_ip], capture_output=True, text=True, timeout=3)
        if result.returncode:
            raise RuntimeError(f'Could not read the active tool: {result.stderr.strip()}')
        text = result.stdout
    else:
        text = Path(source).expanduser().read_text(encoding='utf-8')
    return validate_tool(json.loads(text))


def bringup_tool(source, robot_ip, *, mock):
    """Fail before starting any ROS node if a real arm and a file disagree."""
    requested = load_tool(source, robot_ip, offline=mock)
    if mock or requested is None or source == 'controller':
        return requested
    applied = load_tool('controller', robot_ip)

    def values(p):
        return [p['mass_kg'], *p['com_m'], *p['tcp_m'], *p['rpy_rad']]

    if (any(requested[k] != applied[k] for k in ('name', 'revision', 'id')) or
            any(abs(a - b) > 1e-6 for a, b in zip(values(requested), values(applied)))):
        raise RuntimeError(
            f"Active tool {applied['name']} r{applied['revision']} differs from the planning model. "
            "Export the current tool and restart bringup and MoveIt together.")
    return requested


def _vec(v):
    return ' '.join(str(float(x)) for x in v)


def add_tool(urdf, tool, *, check_hardware=False):
    """Add fixed TF frames. No geometry or inertia is inferred from a mass."""
    if tool is None:
        return urdf
    validate_tool(tool)
    model = ET.fromstring(urdf)
    flange = model.find("link[@name='Link_flange']")
    if flange is None:
        raise ValueError('Missing Link_flange')

    def frame(name, xyz, rpy):
        if model.find(f"link[@name='{name}']") is not None:
            raise ValueError(f'Duplicate link {name}')
        ET.SubElement(model, 'link', name=name)
        joint = ET.SubElement(model, 'joint', name=f'{name}_joint', type='fixed')
        ET.SubElement(joint, 'parent', link='Link_flange')
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=_vec(xyz), rpy=_vec(rpy))

    frame('tool_tcp', tool['tcp_m'], tool['rpy_rad'])
    if tool['mass_kg'] > 0:
        frame('tool_com', tool['com_m'], [0, 0, 0])
    if 'collision_box' in tool:
        box = tool['collision_box']
        for kind in ('visual', 'collision'):
            element = ET.SubElement(flange, kind, name='tool_box')
            ET.SubElement(element, 'origin', xyz=_vec(box['center_m']), rpy=_vec(box['rpy_rad']))
            ET.SubElement(ET.SubElement(element, 'geometry'), 'box', size=_vec(box['size_m']))
            if kind == 'visual':
                material = ET.SubElement(element, 'material', name='tool_bounds')
                ET.SubElement(material, 'color', rgba='0.1 0.6 0.9 0.45')
    if check_hardware:
        hardware = model.find('ros2_control/hardware')
        if hardware is None or hardware.findtext('plugin') != 'infrabot_hardware/InfrabotSystem':
            raise ValueError('Tool cross-check requires InfrabotSystem')
        ET.SubElement(hardware, 'param', name='expected_tool_name').text = tool['name']
        fields = [tool['id'], tool['revision'], tool['mass_kg'], *tool['com_m'],
                  *tool['tcp_m'], *tool['rpy_rad']]
        ET.SubElement(hardware, 'param', name='expected_tool').text = ' '.join(map(str, fields))
    return ET.tostring(model, encoding='unicode')


def apply_moveit_tool(config, tool):
    """Make tool_tcp the planning tip, keeping exactly seven movable joints."""
    if tool is None:
        return
    config.robot_description['robot_description'] = add_tool(
        config.robot_description['robot_description'], tool)
    semantic = config.robot_description_semantic
    model = ET.fromstring(semantic['robot_description_semantic'])
    model.find("group[@name='arm']/chain").set('tip_link', 'tool_tcp')
    model.find("group[@name='flange']/link").set('name', 'tool_tcp')
    model.find("end_effector[@name='flange']").set('parent_link', 'tool_tcp')
    semantic['robot_description_semantic'] = ET.tostring(model, encoding='unicode')
