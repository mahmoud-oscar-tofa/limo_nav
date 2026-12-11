"""Offline checks for the fixed, observation-only dashboard channels."""
import array
import unittest
from unittest.mock import Mock

try:
    from geometry_msgs.msg import PoseStamped
except ModuleNotFoundError as error:
    if error.name != 'geometry_msgs':
        raise
    raise unittest.SkipTest('ROS message packages are required for this fixture') from error
from rosidl_runtime_py.convert import message_to_ordereddict

import course_telemetry as relay


class DashboardTelemetryTest(unittest.TestCase):
    def test_round_trip(self):
        for topic, cls in relay.TOPICS.items():
            with self.subTest(topic=topic):
                msg = cls()
                if topic == '/map':
                    msg.info.height = 1
                    msg.info.width = 3
                    msg.info.resolution = .05
                    msg.info.origin.position.x = -1.5
                    msg.data = array.array('b', [-1, 0, 100])
                if topic == '/plan':
                    pose = PoseStamped()
                    pose.header.frame_id = 'map'
                    pose.pose.position.x = 2.
                    msg.poses = [pose]
                if topic == '/odom':
                    msg.header.stamp.sec = 123
                    msg.twist.twist.angular.z = .1
                if topic == '/mission/state':
                    msg.data = 'returning home'
                meta, body = relay.encode(topic, msg)
                actual = relay.decode(meta, bytes(body))
                self.assertEqual(message_to_ordereddict(actual), message_to_ordereddict(msg))

    def test_only_real_samples_create_dashboard_publisher(self):
        node = Mock()
        bridge = relay.DashboardPublishers(node)
        withdrawal = dict(topic='/odom', withdrawn=True)
        bridge.receive(withdrawal, b'')
        node.create_publisher.assert_not_called()
        meta, body = relay.encode('/odom', relay.Odometry())
        bridge.receive(meta, body)
        node.create_publisher.assert_called_once_with(relay.Odometry, '/course_dashboard/odom', bridge.qos)
        node.create_publisher.return_value.publish.assert_called_once()
        bridge.receive(withdrawal, b'')
        node.destroy_publisher.assert_called_once_with(node.create_publisher.return_value)


if __name__ == '__main__':
    unittest.main()
