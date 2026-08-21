import tempfile
import time
import unittest
from pathlib import Path

import launch
import launch_testing.actions
import rclpy
from launch_ros.actions import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


TEST_PCD = Path(tempfile.gettempdir()) / "x2_visualization_static_map_test.pcd"
TEST_PCD.write_text(
    "# .PCD v0.7 - Point Cloud Data file format\n"
    "VERSION 0.7\n"
    "FIELDS x y z\n"
    "SIZE 4 4 4\n"
    "TYPE F F F\n"
    "COUNT 1 1 1\n"
    "WIDTH 3\n"
    "HEIGHT 1\n"
    "VIEWPOINT 0 0 0 1 0 0 0\n"
    "POINTS 3\n"
    "DATA ascii\n"
    "0 0 0\n"
    "1 2 1\n"
    "2 4 3\n",
    encoding="ascii",
)


def generate_test_description():
    publisher = Node(
        package="x2_visualization",
        executable="static_pcd_publisher",
        parameters=[
            {
                "pcd_file": str(TEST_PCD),
                "frame_id": "map",
                "topic": "/test/static_map",
                "min_z": -1.0,
                "max_z": 1.5,
            }
        ],
    )
    return launch.LaunchDescription([publisher, launch_testing.actions.ReadyToTest()])


class TestStaticPcdPublisher(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()
        TEST_PCD.unlink(missing_ok=True)

    def setUp(self):
        self.node = rclpy.create_node("test_static_pcd_publisher")
        self.messages = []
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.subscription = self.node.create_subscription(
            PointCloud2, "/test/static_map", self.messages.append, qos
        )

    def tearDown(self):
        self.node.destroy_subscription(self.subscription)
        self.node.destroy_node()

    def test_publishes_static_map_with_transient_local_qos(self):
        deadline = time.monotonic() + 10.0
        while not self.messages and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.5)

        self.assertTrue(self.messages)
        message = self.messages[-1]
        self.assertEqual(message.header.frame_id, "map")
        self.assertEqual(message.width, 2)
        self.assertEqual(message.height, 1)
        self.assertEqual([field.name for field in message.fields], ["x", "y", "z"])
