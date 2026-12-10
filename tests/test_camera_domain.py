"""Synthetic local DDS integration checks. No camera device is needed."""
import os
import sys
import threading
import time
import unittest
from contextlib import ExitStack
from io import BytesIO
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'experiments'))
from camera_domain import camera_domain_relay

try:
    import rclpy
except ModuleNotFoundError:
    rclpy = None


@unittest.skipUnless(rclpy, 'source ROS 2 to run camera relay integration tests')
class CameraDomainTests(unittest.TestCase):
    def setUp(self):
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from PIL import Image
        from sensor_msgs.msg import CompressedImage

        self.addCleanup(patch.stopall)
        patch.dict(os.environ, ROS_LOCALHOST_ONLY='1').start()
        resources = ExitStack()
        self.addCleanup(resources.close)
        self.nodes = []
        for domain in (152, 153):
            ctx = Context()
            ctx.init(args=[], domain_id=domain)
            resources.callback(ctx.try_shutdown)
            node = Node(f'relay_test_{domain}', context=ctx)
            resources.callback(node.destroy_node)
            self.nodes.append(node)
        self.executor = SingleThreadedExecutor(context=self.nodes[1].context)
        self.executor.add_node(self.nodes[1])
        resources.callback(self.executor.shutdown)
        jpeg = BytesIO()
        Image.new('RGB', (640, 480), (10, 20, 30)).save(jpeg, format='JPEG')
        self.frame = CompressedImage()
        self.frame.header.frame_id = 'synthetic_rgb'
        self.frame.header.stamp.sec = 13
        self.frame.header.stamp.nanosec = 98765
        self.frame.format = 'rgb8; jpeg compressed bgr8'
        self.frame.data = jpeg.getvalue()

    def publish(self, topic):
        from sensor_msgs.msg import CompressedImage
        publisher = self.nodes[0].create_publisher(CompressedImage, topic, 1)
        stop = threading.Event()

        def write():
            while not stop.wait(.04):
                publisher.publish(self.frame)

        worker = threading.Thread(target=write)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(stop.set)

    def test_selected_domain_and_full_message(self):
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import CompressedImage
        self.publish('/synthetic_selected/compressed')
        leaked = []
        self.nodes[1].create_subscription(CompressedImage, '/synthetic_selected/compressed', leaked.append, 1)
        received = []
        with camera_domain_relay('/synthetic_selected/compressed', 152, 153) as forwarded:
            self.nodes[1].create_subscription(CompressedImage, forwarded, received.append, 1)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and not received:
                self.executor.spin_once(timeout_sec=.1)
        self.assertTrue(received)
        self.assertEqual(bytes(serialize_message(self.frame)), bytes(serialize_message(received[0])))
        self.assertEqual(leaked, [])
        self.assertFalse(any(t.name == 'jetmax-selected-camera' for t in threading.enumerate()))

    def test_missing_selected_topic_times_out_while_other_topic_is_active(self):
        self.publish('/unselected_rgb/compressed')
        started = time.monotonic()
        with self.assertRaisesRegex(TimeoutError, 'no CompressedImage'):
            with camera_domain_relay('/missing_rgb/compressed', 152, 153, first_frame_timeout=.45):
                self.fail('unselected frames must not satisfy the selected topic')
        self.assertLess(time.monotonic() - started, 4.)
        self.assertFalse(any(t.name == 'jetmax-selected-camera' for t in threading.enumerate()))


if __name__ == '__main__':
    unittest.main()
