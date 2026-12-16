#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check the installed read_tool and MoveIt model against an SDK source checkout."""
import argparse
import math
from pathlib import Path
import subprocess
import tempfile
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_prefix
from moveit_configs_utils import MoveItConfigsBuilder

from infrabot_bringup.tool_model import apply_moveit_tool, load_tool


def check(sdk, work):
    fixture = work / 'tool_board'
    subprocess.run([
        'c++', '-std=c++17', '-pthread', '-UNDEBUG', '-I', sdk / 'include',
        '-I', sdk / 'src', '-I', sdk / 'tests', Path(__file__).with_name('tool_test_board.cpp'),
        '-o', fixture,
    ], check=True)
    reader = Path(get_package_prefix('infrabot_hardware')) / 'lib/infrabot_hardware/read_tool'
    for ports in [('0', '5000'), ('5001', '65536'), ('5001x', '5000')]:
        invalid = subprocess.run([reader, '127.0.0.2', *ports], capture_output=True, timeout=5)
        assert invalid.returncode == 2 and not invalid.stdout
    path = work / 'profile.json'
    with subprocess.Popen([fixture], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True) as board:
        try:
            command, telemetry = board.stdout.readline().split()
            with path.open('x') as output:
                subprocess.run([reader, '127.0.0.2', command, telemetry],
                               stdout=output, check=True, timeout=5)
            board.communicate(timeout=5)
            if board.returncode:
                raise RuntimeError('Loopback controller rejected the reader behavior')
        finally:
            if board.poll() is None:
                board.kill()

    tool = load_tool(str(path), '', offline=True)
    assert (tool['name'], tool['id'], tool['revision']) == ('Gripper 4310', 2, 3)
    assert math.isclose(tool['mass_kg'], .64, abs_tol=1e-6)
    assert math.isclose(tool['com_m'][0], .064, abs_tol=1e-6)
    assert math.isclose(tool['tcp_m'][2], .1, abs_tol=1e-6)
    assert math.isclose(tool['rpy_rad'][2], math.pi / 2, abs_tol=1e-6)
    config = (MoveItConfigsBuilder('infrabot_h7c', package_name='infrabot_moveit_config')
              .planning_pipelines(pipelines=['ompl']).to_moveit_configs())
    apply_moveit_tool(config, tool)
    urdf = ET.fromstring(config.robot_description['robot_description'])
    srdf = ET.fromstring(config.robot_description_semantic['robot_description_semantic'])
    assert srdf.find("group[@name='arm']/chain").get('tip_link') == 'tool_tcp'
    assert len(urdf.findall("joint[@type='revolute']")) == 7
    for frame, field in [('tool_tcp', 'tcp_m'), ('tool_com', 'com_m')]:
        origin = urdf.find(f"joint[@name='{frame}_joint']/origin")
        assert list(map(float, origin.get('xyz').split())) == tool[field]
        expected = tool['rpy_rad'] if frame == 'tool_tcp' else [0., 0., 0.]
        assert list(map(float, origin.get('rpy').split())) == expected
    print('Loopback tool query, JSON import and MoveIt frames passed')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sdk', type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as directory:
        check(args.sdk.resolve(), Path(directory))
