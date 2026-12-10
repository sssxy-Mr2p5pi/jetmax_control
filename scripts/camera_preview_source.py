"""SSH stdin entry point on a JetMax running ROS 2 Humble."""
import json
import struct
import sys
import time

import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage


def main(topic):
    rclpy.init(args=[])
    node = rclpy.create_node('jetmax_camera_preview')
    qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.BEST_EFFORT)

    def receive(msg):
        data = bytes(msg.data)
        if len(data) > 4 * 1024 * 1024 or not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):
            return
        stamp = msg.header.stamp
        age_ms = (time.time_ns() - stamp.sec * 10**9 - stamp.nanosec) / 1e6
        if not 0 <= age_ms <= 600:
            return
        meta = json.dumps({'topic': topic, 'frame_id': msg.header.frame_id,
                           'ros_stamp': [stamp.sec, stamp.nanosec],
                           'source_age_ms_at_nano': age_ms}).encode()
        sys.stdout.buffer.write(struct.pack('!II', len(meta), len(data)) + meta + data)
        sys.stdout.buffer.flush()

    node.create_subscription(CompressedImage, topic, receive, qos)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[1])
