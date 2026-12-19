#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Preview a fixed H7C lift. Execution requires the opt-in driver and local confirmation."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance, JointTrajectoryControllerState
from moveit_msgs.srv import GetPositionFK, GetStateValidity
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint

from infrabot_bringup.tool_model import bringup_tool

JOINTS = [f'Joint_{i}' for i in range(1, 8)]
JTC = '/joint_trajectory_controller'
STATE = JTC + '/controller_state'
SUPPORT = '/infrabot/prepare_lift'
DURATION = 14
DISTANCE = 0.110
MIN_Q = [-.18, 0, -.06, .01, -.10, -.10, -.10]
MAX_Q = [.18, .06, .06, .09, .10, .10, .10]
LINKS = ['Link_4', 'Link_7', 'tool_tcp']
# Rise allowed while the stand unloads (driver kRise plus one telemetry quantum).
RISE = [0, .0101, 0, .0201, 0, .0071, .0121]
# Rest band after the lift for joints it does not drive (driver kLiftRest plus
# one telemetry quantum). Measured: J5 -4 mrad, J7 +4 mrad after the lift.
REST = [.0051, .0031, .0061, .0031, .0071, .0071, .0091]
# Driver limits: 0.3 s arming, 16 s loading including pauses, 2 s settling.
TRANSFER_TIMEOUT = 20.


def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def difference(a, b):
    return max(abs(x-y) for x, y in zip(a, b, strict=True))


def tracked(measured, reference, rise=None, rest=None):
    # A supported axis may stay raised after the stand unloads; a sag may not.
    # Joints the lift does not drive may rest inside their static friction band.
    rise = rise or [0]*7
    rest = rest or [.0031]*7
    return all(-r < m-f < max(r, up)
               for m, f, r, up in zip(measured, reference, rest, rise, strict=True))


def pose(start, distance):
    return [q + distance if i in (1, 3) else q for i, q in enumerate(start)]


def lifted(measured, end, rise=None, rest=None):
    # The endpoint joints must reach the commanded pose; the others may rest in
    # their static friction band or stay at the rise the stand allowed.
    return (min(measured[1], measured[3]) > .100 and tracked(measured, end, rise, rest) and
            all(abs(measured[i]-end[i]) < .0051 for i in (1, 3)))


def goal_for(start):
    # Zero endpoint velocities and accelerations select the JTC quintic spline.
    check(len(start) == 7 and all(lo <= q <= hi for q, lo, hi in zip(start, MIN_Q, MAX_Q)),
          '起点不在折叠姿态测试范围内')
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    end = pose(start, DISTANCE)
    for t, q in ((0, start), (DURATION, end), (DURATION + 1, end)):
        goal.trajectory.points.append(JointTrajectoryPoint(
            positions=list(q), velocities=[0.]*7, accelerations=[0.]*7, time_from_start=Duration(sec=t)))
    goal.path_tolerance = [JointTolerance(name=j, position=.012) for j in JOINTS]
    goal.goal_tolerance = [JointTolerance(name=j, position=.009) for j in JOINTS]
    goal.goal_time_tolerance = Duration(nanosec=500000000)
    return goal


def verify_model(xml, tool):
    model = ET.fromstring(xml)
    box = model.find("link[@name='Link_flange']/collision[@name='tool_box']")
    check(box is not None, '未加载工具碰撞盒')
    expected = tool['collision_box']
    for node, key, attr in [('origin', 'center_m', 'xyz'), ('origin', 'rpy_rad', 'rpy'),
                            ('geometry/box', 'size_m', 'size')]:
        actual = list(map(float, box.find(node).get(attr).split()))
        check(difference(actual, expected[key]) < 1e-6, '碰撞盒与预览配置不一致')
    origin = model.find("joint[@name='tool_tcp_joint']/origin")
    check(origin is not None, '缺少工具 TCP')
    for attr, field in [('xyz', 'tcp_m'), ('rpy', 'rpy_rad')]:
        check(difference(list(map(float, origin.get(attr).split())), tool[field]) < 1e-6,
              'TCP 与工具档案不一致')
    return model


def path_samples(start):
    return (pose(start, DISTANCE*k/55) for k in range(56))


def check_loaded_path(reference, measured, validate):
    # Transfer can raise J4 by 20 mrad even though the JTC reference stays
    # fixed. Check both the nominal path and a straight recovery from the
    # loaded pose to the SAME endpoint, not another 0.110 rad from measured.
    check(tracked(measured, reference, RISE), '承重后姿态超出预览范围')
    end = pose(reference, DISTANCE)
    for q in path_samples(reference):
        validate(q)
    if difference(reference, measured) > 1e-6:
        intervals = math.ceil(difference(measured, end) / .002)
        for k in range(intervals):  # endpoint already checked above
            validate([a + (b-a)*k/intervals for a, b in zip(measured, end, strict=True)])


def validate_path(start, evaluate):
    # Both joints use the same monotone time law. Uniform joint-space samples
    # bound the interval between collision checks to 0.002 rad per moving axis.
    path = []
    for q in path_samples(start):
        points = evaluate(q)
        check(len(points) == len(LINKS) and all(len(v) == 3 and all(map(math.isfinite, v))
              for v in points), '无效正运动学结果')
        if not path:
            initial = points
        for point, zero in zip(points, initial):
            check(math.dist(point[:2], zero[:2]) <= .015 and -.001 <= point[2]-zero[2] <= .040,
                  '预测位移超出抬臂范围')
        if path:
            check(all(v[2] >= prev[2] - 1e-6 for v, prev in zip(points, path[-1]['xyz_m'])),
                  '抬臂中出现反向高度变化')
        path.append({'q_rad': q, 'xyz_m': points})
    check(all(.027 <= pt[2]-z[2] <= .038 for pt, z in zip(points, initial)),
          '预测升高不在预期范围')
    return path


class Lift:
    def __init__(self, node, args, log):
        self.node = node
        self.args = args
        self.log = log
        self.phase = 'check'
        self.samples = []
        self.effort = None
        self.pulse = self.pending_pulse = None
        self.last_request = 0.
        self.reply = ''
        self.services = {}
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(JointTrajectoryControllerState, STATE, self.state, qos)
        node.create_subscription(JointState, '/joint_states', self.joints, qos)

    def state(self, m):
        check(list(m.joint_names) == JOINTS, '轨迹控制器关节顺序错误')
        r, q, v = map(list, (m.reference.positions, m.feedback.positions, m.feedback.velocities))
        check(all(len(a) == 7 and all(map(math.isfinite, a)) for a in (r, q, v)),
              '轨迹控制器反馈不完整')
        self.samples.append((stamp(m), r, q, v))
        if self.effort is not None:
            self.log.writerow([self.phase, stamp(m), *r, *q, *v, *self.effort])

    def joints(self, m):
        check(len(m.name) == 7 and set(m.name) == set(JOINTS) and len(m.effort) == 7 and
              all(map(math.isfinite, m.effort)), '关节力矩反馈不完整')
        self.effort = [m.effort[m.name.index(j)] for j in JOINTS]
        self.effort_stamp = stamp(m)

    def fresh(self):
        now = time.time()
        check(self.samples and self.effort is not None and
              all(-.02 <= now-t < .10 for t in (self.samples[-1][0], self.effort_stamp)),
              '关节位置或力矩反馈已过期')

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=.005)
        if self.pulse is None:
            return
        now = time.monotonic()
        if self.pending_pulse is not None:
            if not self.pending_pulse.done():
                check(now-self.last_request < .080, '驱动没有及时确认监控请求')
                return
            result = self.pending_pulse.result()
            self.pending_pulse = None
            check(result.success, '承重过渡已中止 '+result.message)
            if self.reply != result.message:
                self.reply = result.message
                print('驱动阶段', self.reply, flush=True)
        # Freshness is checked before asking for the next lease: when the
        # driver stops, it deactivates the controllers and the feedback topics
        # stop, so its failure reason must be read first.
        self.fresh()
        if now-self.last_request >= .020:
            self.last_request = now
            self.pending_pulse = self.pulse.call_async(SetBool.Request(data=True))

    def wait(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done():
            check(time.monotonic() < end, 'ROS 应答超时')
            self.spin()
        return future.result()

    def call(self, service, name, request):
        if name not in self.services:
            client = self.node.create_client(service, name)
            check(client.wait_for_service(timeout_sec=5), name+' 不可用')
            self.services[name] = client
        check(self.node.count_services(name) == 1, name+' 缺失或不唯一')
        return self.wait(self.services[name].call_async(request), 3.)

    def params(self, name, keys):
        response = self.call(GetParameters, name+'/get_parameters', GetParameters.Request(names=keys))
        return dict(zip(keys, map(parameter_value_to_python, response.values), strict=True))

    def stationary(self, seconds, rise=None, rest=None):
        i = len(self.samples)
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.spin()
        self.fresh()
        rows = self.samples[i:]
        check(len(rows) >= 20 and rows[-1][0]-rows[0][0] > .8*seconds and
              all(0 < b[0]-a[0] < .10 for a, b in zip(rows, rows[1:])), '静止窗口反馈不连续')
        _, ref, q, _ = rows[-1]
        for _, r, y, v in rows:
            check(max(map(abs, v)) <= .05 and difference(y, q) < .0021 and
                  difference(r, ref) < .0002 and tracked(y, r, rise, rest),
                  '起点未稳定或跟踪偏差过大，请停止测试')
        return ref, q

    def check_endpoints(self, wait_for_discovery=False):
        deadline = time.monotonic() + (2. if wait_for_discovery else 0.)
        while True:
            # Missing discovery data may settle on first connection. Never wait
            # past a conflicting publisher, and never wait while under lease.
            counts = (self.node.count_publishers(STATE), self.node.count_publishers('/joint_states'),
                      self.node.count_services(SUPPORT))
            check(self.node.count_publishers(JTC+'/joint_trajectory') == 0 and max(counts) <= 1,
                  f'反馈、监督接口重复或存在其他轨迹输入：{counts}')
            if counts == (1, 1, 1):
                return
            check(time.monotonic() < deadline, f'反馈或监督接口未就绪：{counts}')
            self.spin()

    def verify(self):
        hw = self.call(ListHardwareComponents, '/controller_manager/list_hardware_components',
                       ListHardwareComponents.Request()).component
        cs = self.call(ListControllers, '/controller_manager/list_controllers',
                       ListControllers.Request()).controller
        check(len(hw) == 1 and hw[0].plugin_name == 'infrabot_hardware/InfrabotSystem' and
              hw[0].state.label == 'active', '实机硬件不匹配')
        check({c.name for c in cs if c.state == 'active'} ==
              {'joint_state_broadcaster', 'joint_trajectory_controller'}, '控制器状态错误')
        limits = {f'constraints.{joint}.{k}': v for joint in JOINTS
                  for k, v in [('trajectory', .012), ('goal', .009)]}
        limits.update({'constraints.goal_time': .5, 'interpolate_from_desired_state': True,
                       'open_loop_control': False, 'use_sim_time': False})
        check(self.params(JTC, list(limits)) == limits, '轨迹容差或执行参数不符')
        tool = bringup_tool(self.args.tool_profile, self.args.robot_ip, mock=False)
        check(tool and 'collision_box' in tool and tool['mass_kg'] > 0, '需要有效工具和碰撞盒')
        for name in ['/robot_state_publisher', '/move_group']:
            cfg = self.params(name, ['robot_description', 'use_sim_time'])
            check(not cfg['use_sim_time'], '实机测试不能使用仿真时钟')
            model = verify_model(cfg['robot_description'], tool)
            if name == '/robot_state_publisher':
                h = {e.get('name'): e.text for e in model.findall('ros2_control/hardware/param')}
                numbers = [tool['id'], tool['revision'], tool['mass_kg'],
                           *tool['com_m'], *tool['tcp_m'], *tool['rpy_rad']]
                check(h.get('robot_ip') == self.args.robot_ip and 'lift_static_offsets' in h and
                      h.get('expected_tool_name') == tool['name'] and
                      difference(list(map(float, h['expected_tool'].split())), numbers) < 1e-6,
                      '请使用带承重过渡的驱动及对应工具档案')
        self.check_endpoints(wait_for_discovery=True)
        print(f"已核对 {tool['name']} r{tool['revision']}，质量 {tool['mass_kg']*1000:.2f} g，"
              "碰撞盒及七轴容差一致。")

    def valid_robot_state(self, q):
        valid = GetStateValidity.Request(group_name='arm')
        valid.robot_state.joint_state.name = JOINTS
        valid.robot_state.joint_state.position = q
        check(self.call(GetStateValidity, '/check_state_validity', valid).valid,
              'MoveIt 碰撞或状态检查未通过')
        return valid.robot_state

    def evaluate(self, q):
        request = GetPositionFK.Request(robot_state=self.valid_robot_state(q), fk_link_names=LINKS)
        request.header.frame_id = 'base_link'
        reply = self.call(GetPositionFK, '/compute_fk', request)
        check(reply.error_code.val == 1 and list(reply.fk_link_names) == LINKS, '正运动学检查失败')
        return [[s.pose.position.x, s.pose.position.y, s.pose.position.z] for s in reply.pose_stamped]

    def execute(self, goal, reference, observed):
        client = ActionClient(self.node, FollowJointTrajectory, JTC+'/follow_joint_trajectory')
        pulse = self.node.create_client(SetBool, SUPPORT)
        pending = handle = None
        try:
            check(client.wait_for_server(timeout_sec=2) and pulse.wait_for_service(timeout_sec=2),
                  '执行服务未就绪')
            self.verify()
            # The scene may have changed while a person reviewed the preview.
            # Recheck it without an active lease, before any support is added.
            starts = (reference, observed) if difference(reference, observed) > 1e-6 else (reference,)
            for start in starts:
                for sample in path_samples(start):
                    self.valid_robot_state(sample)
            ref, q = self.stationary(.8)
            check(difference(ref, reference) < 1e-6 and difference(q, observed) < .0011,
                  '确认期间起点改变，未开始过渡')
            self.check_endpoints()
            self.phase = 'transfer'
            self.pulse = pulse
            deadline = time.monotonic()+TRANSFER_TIMEOUT
            while self.reply != 'loaded':
                check(self.reply not in ('lifting', 'done'), '驱动已使用，拒绝重复抬臂')
                check(time.monotonic() < deadline, '承重过渡超时')
                self.spin()
            ref, q = self.stationary(.4, RISE)
            print('承重后相对起点 J2/J4/J7 (mrad)',
                  [round(1000*(q[i]-reference[i]), 1) for i in (1, 3, 6)], flush=True)
            check(difference(ref, reference) < 1e-6 and tracked(q, reference, RISE),
                  '承重后姿态已偏移，禁止抬臂')
            # The planning scene may also have changed during the ramp. The
            # service calls spin the same lease and the driver retains its
            # time, effort and position guards throughout this recheck.
            check_loaded_path(reference, q, self.valid_robot_state)
            checked = q
            ref, q = self.stationary(.2, RISE)
            check(difference(ref, reference) < 1e-6 and difference(q, checked) < .0011,
                  '碰撞复核期间承重姿态改变，未发送抬臂轨迹')
            # The arm stays raised on the unloading stand until the lift
            # releases it. Widen only the J2/J4 path tolerance by that rise;
            # the driver still limits a sag to 0.012 rad.
            for tolerance in goal.path_tolerance:
                i = JOINTS.index(tolerance.name)
                if i in (1, 3):
                    tolerance.position = .012 + max(0., q[i]-reference[i])
            print('抬臂路径容差 J2/J4 (mrad)',
                  [round(1000*t.position, 1) for t in goal.path_tolerance if t.name in ('Joint_2', 'Joint_4')],
                  flush=True)
            self.check_endpoints()
            check(self.reply == 'loaded', '监督状态异常')
            self.phase = 'lift'
            print('承重反馈稳定，开始低速抬臂。', flush=True)
            pending = client.send_goal_async(goal)
            handle = self.wait(pending, 1.)
            check(handle.accepted, '目标被控制器拒绝')
            result = self.wait(handle.get_result_async(), DURATION + 4.)
            code = result.result.error_code
            check(result.status == 4 and code == 0,
                  f'抬臂已中止，状态 {result.status}，结果 {code} {result.result.error_string}')
            self.phase = 'verify'
            end = pose(reference, DISTANCE)
            ref, q = self.stationary(.8, RISE, REST)
            check(self.reply == 'done' and difference(ref, end) < 1e-5 and
                  lifted(q, end, RISE, REST),
                  '抬臂后位姿未满足要求，请勿转腕')
            self.pulse = None
            start = self.evaluate(observed)
            finish = self.evaluate(q)
            dz = [round(1000*(f[2]-s[2]), 2) for s, f in zip(start, finish)]
            print('反馈角 FK 升高 (mm)，肘部、腕部、TCP', dz)
            check(all(25 <= z <= 40 for z in dz), '实际升高不符合预期，请勿转腕')
            print('PASS 抬臂轨迹与保持检查。未执行转腕或回零。')
            print('请从臂展外确认腕部已完全离架、夹爪和线缆有余量，再单独决定是否测试 J7。')
        except BaseException:
            started = self.pulse is not None
            self.pulse = None
            if started:
                # Stop renewing first. A lost client must not need another
                # successful RPC to stop a running transfer or lift.
                try:
                    pulse.call_async(SetBool.Request(data=False))
                    if pending and handle is None:
                        handle = self.wait(pending, .5)
                    if handle and handle.accepted and handle.status not in (4, 5, 6):
                        self.wait(handle.cancel_goal_async(), .5)
                except Exception as exc:
                    print('停止请求未确认', exc, file=sys.stderr)
                print('请现场核实已停稳，驱动可能仍带力。危险时操作独立硬件急停。', file=sys.stderr)
            raise
        finally:
            client.destroy()
            self.node.destroy_client(pulse)

    def run(self, directory):
        self.verify()
        self.phase = 'preview'
        reference, observed = self.stationary(2.)
        goal = goal_for(reference)
        goal_for(observed)
        path = validate_path(reference, self.evaluate)
        if difference(observed, reference) > 1e-6:
            validate_path(observed, self.evaluate)
        (directory / 'preview.json').write_text(json.dumps(
            dict(links=LINKS, measured=observed, seconds=DURATION, samples=path), indent=2))
        print('起始实测 J1–J7 (rad)', [round(q, 5) for q in observed])
        print('承重补偿净增加时间约 8 秒，检测到运动会暂停，可能改变受力和姿态。'
              '复核承重后姿态与路径后，J2、J4 参考角各增加 0.110 rad，'
              '其余关节规划角不变，14 秒抬升，1 秒保持。')
        for i, name in enumerate(LINKS):
            delta = [round((b-a)*1000, 2) for a, b in
                     zip(path[0]['xyz_m'][i], path[-1]['xyz_m'][i])]
            print(name, '预计 XYZ 位移 (mm)', delta)
        print('规划仅检查模型与已知障碍物，无法检测支架接触、线缆或人员。')
        if not self.args.execute:
            print('仅预览，未开始承重过渡或执行轨迹。')
            return
        check(sys.stdin.isatty(), '实机执行需要交互式终端')
        print('仅限已核对负载的空夹爪。确认下方支架不会勾住、整段运动空间充足、'
              '防坠措施就绪、人员已退出、独立断动力急停可立即使用。')
        if input('确认承重过渡和一次抬臂请输入 LIFT，其他输入退出  ').strip() != 'LIFT':
            print('未执行。')
            return
        self.execute(goal, reference, observed)


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-ip', required=True)
    parser.add_argument('--tool-profile', required=True)
    parser.add_argument('--log-dir', type=Path, default=Path('lift-logs'))
    parser.add_argument('--execute', action='store_true', help='Ask before starting one transfer and lift')
    args = parser.parse_args()
    args.log_dir.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d-%H%M%S-lift-'), dir=args.log_dir))
    print('记录目录', out)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('infrabot_prepare_lift', start_parameter_services=False)
    try:
        with (out / 'feedback.csv').open('w') as stream:
            log = csv.writer(stream)
            log.writerow(['phase', 'stamp'] +
                         [field+j for field in ('ref_', 'q_', 'dq_', 'tau_') for j in JOINTS])
            Lift(node, args, log).run(out)
    except (KeyboardInterrupt, EOFError):
        sys.exit('用户中止，不自动重试。')
    except Exception as exc:
        sys.exit('未通过，请勿继续。'+str(exc))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
