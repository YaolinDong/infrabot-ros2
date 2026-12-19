# SPDX-License-Identifier: Apache-2.0
"""Offline checks. No ROS node is created."""
import importlib.util
import math
from pathlib import Path

import pytest

PATH = Path(__file__).resolve().parents[1] / 'scripts/prepare_lift.py'
spec = importlib.util.spec_from_file_location('prepare_lift', PATH)
lift = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lift)
START = [-.066, .004, .004, .036, -.002, -.016, .024]


def test_only_shoulder_and_elbow_move():
    goal = lift.goal_for(START)
    first, end, hold = goal.trajectory.points
    assert list(goal.trajectory.joint_names) == lift.JOINTS
    assert list(first.positions) == START
    assert list(end.positions) == pytest.approx([-.066, .114, .004, .146, -.002, -.016, .024])
    assert list(hold.positions) == list(end.positions)
    assert [p.time_from_start.sec for p in (first, end, hold)] == [0, 14, 15]
    assert all(not any(p.velocities) and not any(p.accelerations) for p in (first, end, hold))
    assert 1.875 * lift.DISTANCE / lift.DURATION < .015
    assert [t.position for t in goal.path_tolerance] == [.012]*7
    assert [t.position for t in goal.goal_tolerance] == [.009]*7
    assert goal.goal_time_tolerance.nanosec == 500000000


@pytest.mark.parametrize('q', [START[:6], [0.]*7, [math.nan]+START[1:],
                               [0., .4, 0., .45, 0., 0., 0.]])
def test_reject_ineligible_pose(q):
    with pytest.raises(RuntimeError):
        lift.goal_for(q)


def test_preview_samples_full_path_and_rejects_midpoint_violations():
    def evaluate(q):
        return [[0., 0., (q[1]-START[1])*.29]]*3
    checked = lift.validate_path(START, evaluate)
    assert len(checked) == 56
    assert checked[0]['q_rad'] == START
    assert checked[-1]['q_rad'] == lift.pose(START, lift.DISTANCE)
    for invalid in ([.02, 0., .01], [0., 0., -.005], [0., 0., math.nan]):
        with pytest.raises(RuntimeError):
            lift.validate_path(START, lambda q: [invalid]*3 if .05 < q[1] < .07 else evaluate(q))
    with pytest.raises(RuntimeError):
        lift.validate_path(START, lambda _: [[0., 0., 0.]]*3)


def test_loaded_path_rechecks_scene_and_does_not_add_rise_to_target():
    # Recorded 2026-12-19: J2 +2, J4 +11, J6 +2, J7 +4 mrad during transfer.
    entry = [-.033, .003, -.034, .046, -.047, -.004, .010]
    loaded = [-.033, .005, -.034, .057, -.047, -.002, .014]
    points = []
    lift.check_loaded_path(entry, loaded, points.append)
    assert points[:56] == list(lift.path_samples(entry))
    assert points[56] == loaded
    end = lift.pose(entry, lift.DISTANCE)
    assert max(q[3] for q in points) == pytest.approx(end[3])
    for a, b in zip(points[56:], points[57:] + [end]):
        assert lift.difference(a, b) <= .002000001

    def blocked(q):
        if .07 < q[3] < .08 and q[6] > entry[6]:
            raise RuntimeError('loaded path collision')

    with pytest.raises(RuntimeError, match='loaded path collision'):
        lift.check_loaded_path(entry, loaded, blocked)
    with pytest.raises(RuntimeError, match='承重后姿态'):
        lift.check_loaded_path(entry, lift.pose(entry, .025), blocked)


def test_rest_band_and_rise_bounds():
    end = lift.pose(START, lift.DISTANCE)
    assert lift.tracked(end, end)
    # Recorded after one lift: J5 rested 4 mrad below and J7 4 mrad above the
    # reference. Both pass with the post-lift rest band, neither with the tight
    # transfer rest bound.
    arm = list(end)
    arm[4] -= .004
    arm[6] += .004
    assert lift.tracked(arm, end, lift.RISE, lift.REST)
    assert not lift.tracked(arm, end, lift.RISE)
    assert lift.lifted(arm, end, lift.RISE, lift.REST)
    # The recorded J7 rise from a lower seated start stays inside RISE.
    arm = list(end)
    arm[6] += .008
    assert lift.tracked(arm, end, lift.RISE, lift.REST)
    assert lift.lifted(arm, end, lift.RISE, lift.REST)
    # The recorded J6 rise with the wrist on the stand stays inside RISE; an
    # extra rise does not.
    arm = list(end)
    arm[5] += .004
    assert lift.tracked(arm, end, lift.RISE)
    arm[5] = end[5] + .0072
    assert not lift.tracked(arm, end, lift.RISE)
    # A real sag, a short endpoint or an extra rise is still rejected.
    bad = list(end)
    bad[4] -= .0072
    assert not lift.lifted(bad, end, lift.RISE, lift.REST)
    bad = list(end)
    bad[3] += .006
    assert not lift.lifted(bad, end, lift.RISE, lift.REST)
    bad = list(end)
    bad[1] -= .004
    assert not lift.lifted(bad, end, lift.RISE, lift.REST)


def test_missing_endpoints_wait_only_during_discovery_and_conflicts_fail_fast():
    class Graph:
        count = 0
        trajectory = 0
        calls = 0

        def count_services(self, name):
            assert name == lift.SUPPORT
            return self.count

        def count_publishers(self, name):
            return self.trajectory if name.endswith('/joint_trajectory') else 1

        def spin(self):
            self.calls += 1
            self.count = 1

    graph = Graph()
    graph.node = graph
    with pytest.raises(RuntimeError, match='未就绪'):
        lift.Lift.check_endpoints(graph)
    assert graph.calls == 0
    lift.Lift.check_endpoints(graph, wait_for_discovery=True)
    assert graph.calls == 1
    graph.count = 2
    with pytest.raises(RuntimeError, match='重复'):
        lift.Lift.check_endpoints(graph, wait_for_discovery=True)
    graph.count = 1
    graph.trajectory = 1
    with pytest.raises(RuntimeError, match='其他轨迹输入'):
        lift.Lift.check_endpoints(graph, wait_for_discovery=True)
    assert graph.calls == 1
