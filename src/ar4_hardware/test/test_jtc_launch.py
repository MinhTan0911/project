import os
import time
import unittest
from pathlib import Path
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_msgs.msg import String

# This test moves every joint through the robot's own topic names. 2026-12-15: run on the default domain, it met a
# live robot launch and tripped it. The nodes started below inherit this domain.
os.environ['ROS_DOMAIN_ID'] = '77'


def generate_test_description():
    share = Path(get_package_share_directory('ar4_hardware'))
    description = (share / 'config/mock.urdf').read_text()
    manager = Node(package='controller_manager', executable='ros2_control_node',
                   parameters=[str(share / 'config/controllers_mock.yaml')], output='screen')
    return launch.LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]), manager,
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'joint_trajectory_controller']),
        launch_testing.actions.ReadyToTest(),
    ]), {'manager': manager}


class TestJtc(unittest.TestCase):
    def test_motion_and_fault(self):
        rclpy.init()
        node = rclpy.create_node('ar4_integration_test')
        states, diagnostics = [], []
        node.create_subscription(JointState, '/joint_states', lambda m: states.append(m), 100)
        def own_diagnostics(message):
            message.status = [s for s in message.status if s.name.startswith('ar4/mock/')]
            if len(message.status) == 6:
                diagnostics.append(message)
        node.create_subscription(DiagnosticArray, '/diagnostics', own_diagnostics, 100)
        client = ActionClient(node, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')
        try:
            self.assertTrue(client.wait_for_server(timeout_sec=20))
            end = time.monotonic() + 5
            while not states and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            self.assertTrue(states)
            end = time.monotonic() + 0.2
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            expected = dict(zip([f'joint_{i}' for i in range(1, 7)],
                                [0.1, -0.1, 0.2, -0.2, 0.15, -0.15]))
            for sample in states:
                for name, value in zip(sample.name, sample.position):
                    self.assertAlmostEqual(value, expected[name], delta=0.0001)
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [f'joint_{i}' for i in range(1, 7)]
            p = JointTrajectoryPoint()
            p.positions = [0.3] * 6
            p.time_from_start.sec = 2
            goal.trajectory.points = [p]
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            handle = future.result()
            self.assertIsNotNone(handle)
            self.assertTrue(handle.accepted)
            result = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result, timeout_sec=8)
            self.assertIsNotNone(result.result())
            self.assertEqual(result.result().result.error_code, 0)
            self.assertTrue(any(0.01 < s.position[0] < 0.28 for s in states))
            self.assertTrue(any(abs(v) > 0.01 for s in states for v in s.velocity))
            self.assertAlmostEqual(states[-1].position[0], 0.3, delta=0.025)
            self.assertTrue(diagnostics)
            self.assertEqual(diagnostics[-1].status[0].level, DiagnosticStatus.OK)
            # Discover the actual hardware component node rather than assuming its suffix.
            topics = node.get_topic_names_and_types()
            fault_topics = [name for name, _ in topics if name.endswith('/mock_fault')]
            self.assertEqual(len(fault_topics), 1)
            pub = node.create_publisher(String, fault_topics[0], 10)
            end = time.monotonic() + 3
            while pub.get_subscription_count() == 0 and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            # Inject the fault during a second active trajectory, then require abort.
            p.positions = [0.8] * 6
            p.time_from_start.sec = 3
            goal.trajectory.points = [p]
            moving = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, moving, timeout_sec=3)
            self.assertTrue(moving.result().accepted)
            interrupted = moving.result().get_result_async()
            end = time.monotonic() + 0.2
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
            fault = os.environ.get('AR4_TEST_FAULT', 'estop')
            pub.publish(String(data=fault))
            end = time.monotonic() + 3
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                observed = {v.key: v.value for v in diagnostics[-1].status[0].values}
                if (diagnostics[-1].status[0].level == DiagnosticStatus.ERROR
                        and observed['armed'] != '1'):
                    break
            self.assertEqual(diagnostics[-1].status[0].level, DiagnosticStatus.ERROR)
            values = {v.key: v.value for v in diagnostics[-1].status[0].values}
            if fault == 'estop':
                self.assertEqual(values['estop'], '1')
            if fault == 'limit_2':
                self.assertEqual({v.key: v.value for v in diagnostics[-1].status[1].values}['limit'], '1')
            if fault in ('usb_disconnect', 'restart', 'bus_down', 'driver_3_timeout'):
                self.assertEqual(values['stop_confirmed'], '0')
            if fault == 'usb_disconnect':
                self.assertEqual(values['armed'], 'unknown')
            elif fault != 'restart':
                self.assertEqual(values['armed'], '0')
            rclpy.spin_until_future_complete(node, interrupted, timeout_sec=3)
            self.assertIsNotNone(interrupted.result())
            self.assertNotEqual(interrupted.result().status, 4)  # SUCCEEDED forbidden
            pub.publish(String(data='reconnect'))
            end = time.monotonic() + 0.4
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            self.assertEqual(diagnostics[-1].status[0].level, DiagnosticStatus.ERROR)
            self.assertNotEqual({v.key: v.value for v in diagnostics[-1].status[0].values}['armed'], '1')
        finally:
            client.destroy()
            node.destroy_node()
            rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_manager_exit(self, proc_info, manager):
        launch_testing.asserts.assertExitCodes(proc_info, process=manager)
