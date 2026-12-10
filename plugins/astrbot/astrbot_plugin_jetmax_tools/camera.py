"""Read one fresh RGB JPEG from the selected ROS 2 camera, in a private ROS context."""
import hashlib
import os
import time
import uuid


def fresh_frame():
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from rclpy.signals import SignalHandlerOptions
    topic = os.environ.get('JETMAX_CAMERA_TOPIC', '/camera2/image_raw/compressed')
    context = Context()
    rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor(context=context)
    node = None
    latest = []
    try:
        node = rclpy.create_node('jetmax_upper_image_' + uuid.uuid4().hex[:8], context=context)
        executor.add_node(node)
        def receive(msg):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if not 0 <= time.time_ns() - stamp <= 600_000_000 or len(msg.data)>4*1024*1024:
                return
            raw = bytes(msg.data)
            if raw.startswith(b'\xff\xd8') and raw.endswith(b'\xff\xd9'):
                latest[:] = [(raw, {'topic':topic, 'frame_id':msg.header.frame_id, 'stamp_ns':stamp,
                                     'sha256':hashlib.sha256(raw).hexdigest()})]
        node.create_subscription(CompressedImage, topic, receive, qos_profile_sensor_data)
        deadline = time.monotonic()+4
        while not latest and time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.1)
        if not latest:
            raise ValueError('selected camera has no fresh JPEG')
        return latest[0]
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.shutdown()
