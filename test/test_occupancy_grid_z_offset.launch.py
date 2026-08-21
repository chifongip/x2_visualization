import time
import unittest

import launch
import launch_testing.actions
import rclpy
from launch_ros.actions import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def generate_test_description():
    relay = Node(
        package="x2_visualization",
        executable="occupancy_grid_z_offset",
        parameters=[
            {
                "input_topic": "/test/input_map",
                "output_topic": "/test/output_map",
                "source_transient_local": False,
                "z_offset": -0.75,
            }
        ],
    )
    return launch.LaunchDescription([relay, launch_testing.actions.ReadyToTest()])


class TestOccupancyGridZOffset(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_occupancy_grid_z_offset")
        self.messages = []
        reliable_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.node.create_publisher(
            OccupancyGrid, "/test/input_map", reliable_qos
        )
        output_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.subscription = self.node.create_subscription(
            OccupancyGrid, "/test/output_map", self.messages.append, output_qos
        )

    def tearDown(self):
        self.node.destroy_publisher(self.publisher)
        self.node.destroy_subscription(self.subscription)
        self.node.destroy_node()

    def test_offsets_only_the_grid_visualization_origin(self):
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.info.resolution = 0.1
        grid.info.width = 2
        grid.info.height = 1
        grid.info.origin.position.x = 4.0
        grid.info.origin.position.y = -2.0
        grid.info.origin.position.z = 1.25
        grid.info.origin.orientation.w = 1.0
        grid.data = [0, 100]

        deadline = time.monotonic() + 10.0
        while not self.messages and time.monotonic() < deadline:
            self.publisher.publish(grid)
            rclpy.spin_once(self.node, timeout_sec=0.25)

        self.assertTrue(self.messages)
        output = self.messages[-1]
        self.assertEqual(output.header.frame_id, "map")
        self.assertEqual(output.info.origin.position.x, 4.0)
        self.assertEqual(output.info.origin.position.y, -2.0)
        self.assertAlmostEqual(output.info.origin.position.z, 0.5)
        self.assertEqual(list(output.data), [0, 100])
