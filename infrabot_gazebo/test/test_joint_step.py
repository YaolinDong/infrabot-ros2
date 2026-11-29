"""Exercise each H7C axis on an isolated, headless Gazebo instance."""
import math
import os
import subprocess
import time
import unittest
import uuid
from pathlib import Path
from xml.etree import ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch_testing.actions import ReadyToTest
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = [f'Joint_{i}' for i in range(1, 8)]
TOLERANCE = 0.01


@pytest.mark.launch_test
def generate_test_description():
    launch_path = Path(get_package_share_directory('infrabot_gazebo')) / 'launch/infrabot_gazebo.launch.py'
    partition = 'infrabot_step_' + uuid.uuid4().hex
    return LaunchDescription([
        SetEnvironmentVariable('GZ_PARTITION', partition),
        SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        IncludeLaunchDescription(str(launch_path), launch_arguments={'headless': 'true'}.items()),
        ReadyToTest(),
    ]), {'gz_partition': partition}


class TestJointSteps(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('gazebo_joint_step_test')
        self.addCleanup(self.node.destroy_node)
        self.latest = None
        self.stamp = None
        self.robot = None
        self.node.create_subscription(JointState, '/joint_states', self.on_sample, qos_profile_sensor_data)
        self.node.create_subscription(String, '/robot_description', self.on_description,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.action = ActionClient(self.node, FollowJointTrajectory,
                                   '/joint_trajectory_controller/follow_joint_trajectory')

    def on_description(self, msg):
        self.robot = ET.fromstring(msg.data)

    def on_sample(self, msg):
        values = dict(zip(msg.name, msg.position))
        self.latest = [values[j] for j in JOINTS]
        self.assertTrue(all(math.isfinite(q) for q in self.latest))
        self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def wait(self, predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while not predicate():
            self.assertLess(time.monotonic(), deadline, message)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def call_manager(self, service, name):
        client = self.node.create_client(service, '/controller_manager/' + name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=60), name)
            future = client.call_async(service.Request())
            self.wait(future.done, 10, name)
            return future.result()
        finally:
            self.node.destroy_client(client)

    def require_simulator(self):
        self.wait(lambda: self.robot is not None and self.latest is not None, 90, 'Gazebo description and feedback')
        plugin = self.robot.findall('ros2_control/hardware/plugin')
        self.assertEqual([p.text for p in plugin], ['gz_ros2_control/GazeboSimSystem'])
        self.assertIsNotNone(self.robot.find("gazebo/plugin[@name='gz_ros2_control::GazeboSimROS2ControlPlugin']"))
        self.assertEqual(self.node.get_node_names().count('controller_manager'), 1)
        hardware = self.call_manager(ListHardwareComponents, 'list_hardware_components').component
        self.assertEqual([(h.name, h.state.label) for h in hardware],
                         [(self.robot.find('ros2_control').get('name'), 'active')])
        # The Gazebo plugin can leave plugin_name empty; never accept a different named backend.
        self.assertIn(hardware[0].plugin_name, ('', plugin[0].text))

        def active():
            controllers = self.call_manager(ListControllers, 'list_controllers').controller
            return {'joint_trajectory_controller', 'joint_state_broadcaster'} <= {
                c.name for c in controllers if c.state == 'active'}
        self.wait(active, 60, 'both controllers active')
        self.assertTrue(self.action.wait_for_server(timeout_sec=10))

    def move(self, targets, seconds, label):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        goal.trajectory.points = [JointTrajectoryPoint(positions=targets, time_from_start=Duration(sec=seconds))]
        sent = self.action.send_goal_async(goal)
        self.wait(sent.done, 10, label)
        self.assertTrue(sent.result().accepted, label)
        done = sent.result().get_result_async()
        self.wait(done.done, 30, label)
        self.assertEqual(done.result().status, GoalStatus.STATUS_SUCCEEDED, label)
        self.assertEqual(done.result().result.error_code, FollowJointTrajectory.Result.SUCCESSFUL, label)
        stamp = self.stamp
        self.wait(lambda: self.stamp > stamp, 3, 'fresh feedback after ' + label)
        errors = [abs(measured - target) for measured, target in zip(self.latest, targets)]
        print(f'{label} target={targets} measured={self.latest} abs_error={errors}', flush=True)
        self.assertLessEqual(max(errors), TOLERANCE, label)

    def stop_simulator(self, partition):
        # ros_gz_sim starts a shell wrapper. Stop the test's server before launch tears down the shell.
        result = subprocess.run(
            ['gz', 'service', '-s', '/server_control', '--reqtype', 'gz.msgs.ServerControl',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', 'stop: true'],
            env=dict(os.environ, GZ_PARTITION=partition, GZ_IP='127.0.0.1'),
            capture_output=True, text=True, timeout=10, check=True)
        self.assertIn('data: true', result.stdout, result.stderr)

    def test_tracking(self, gz_partition):
        self.addCleanup(self.stop_simulator, gz_partition)
        self.require_simulator()
        step = float(os.environ.get('INFRABOT_GAZEBO_TEST_STEP', '0.05'))
        self.assertIn(step, (0.05, 0.1))
        zero = [0.0] * len(JOINTS)
        self.assertLessEqual(max(map(abs, self.latest)), TOLERANCE, 'zero initial pose')
        for i, name in enumerate(JOINTS):
            lower = float(self.robot.find(f"joint[@name='{name}']/limit").get('lower'))
            for offset in (step, -step):
                if offset < lower:
                    continue  # The return from +step exercises the negative direction at J2/J4.
                target = zero.copy()
                target[i] = offset
                self.move(target, 2, f'{name} {offset:+.2f}')
                self.move(zero, 2, f'{name} return from {offset:+.2f}')
        ready = [0., 0.7, 0., 0.8, 0., 0., 0.]
        self.move(ready, 6, 'zero to ready')
        start = self.stamp
        peaks = [0.] * len(ready)
        count = 0
        deadline = time.monotonic() + 30
        while self.stamp - start < 5.0:
            previous = self.stamp
            self.wait(lambda: self.stamp > previous, max(0, deadline - time.monotonic()), '5 s ready feedback')
            peaks = [max(p, abs(q - target)) for p, q, target in zip(peaks, self.latest, ready)]
            count += 1
        print(f'ready hold {self.stamp - start:.3f} s, {count} samples, peak_rad={peaks}', flush=True)
        self.assertLessEqual(max(peaks), TOLERANCE)
        self.move(zero, 6, 'ready to zero')
