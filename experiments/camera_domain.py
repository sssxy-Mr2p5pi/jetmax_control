"""Forward one compressed-image topic between two ROS domains on the same host."""
import os
import threading
import uuid
from contextlib import ExitStack, contextmanager


@contextmanager
def camera_domain_relay(topic, source_domain, destination_domain, *, first_frame_timeout=8.0):
    """Publish each selected ROS message unchanged on a private destination topic."""
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('camera relay requires ROS_LOCALHOST_ONLY=1')
    if source_domain == destination_domain or not all(0 <= domain <= 232 for domain in (source_domain, destination_domain)):
        raise ValueError('camera relay requires two distinct ROS domains in 0–232')
    if first_frame_timeout <= 0:
        raise ValueError('first_frame_timeout must be positive')

    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.validate_full_topic_name import validate_full_topic_name
    from sensor_msgs.msg import CompressedImage

    validate_full_topic_name(topic)
    token = uuid.uuid4().hex
    forwarded_topic = f'/jetmax_trial_rgb/camera_{token}/compressed'
    with ExitStack() as resources:
        def node(suffix, domain):
            ctx = Context()
            ctx.init(args=[], domain_id=domain)
            resources.callback(ctx.try_shutdown)
            item = Node(f'jetmax_rgb_{suffix}_{token}', context=ctx, use_global_arguments=False,
                        enable_rosout=False, start_parameter_services=False)
            resources.callback(item.destroy_node)
            return item

        source = node('in', source_domain)
        destination = node('out', destination_domain)
        writer = destination.create_publisher(CompressedImage, forwarded_topic, QoSProfile(depth=1))
        started = threading.Event()
        stop = threading.Event()
        errors = []

        def forward(message):
            writer.publish(message)
            started.set()

        source.create_subscription(CompressedImage, topic, forward,
                                   QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        executor = SingleThreadedExecutor(context=source.context)
        resources.callback(executor.shutdown)
        executor.add_node(source)

        def spin():
            try:
                while not stop.is_set():
                    executor.spin_once(timeout_sec=0.1)
            except Exception as exc:
                errors.append(exc)
                started.set()

        thread = threading.Thread(target=spin, name='jetmax-selected-camera', daemon=True)
        thread.start()

        def stop_worker():
            stop.set()
            executor.wake()
            thread.join(timeout=2)
            if thread.is_alive():
                raise RuntimeError('camera relay failed to stop')

        resources.callback(stop_worker)
        if not started.wait(first_frame_timeout):
            raise TimeoutError(f'no CompressedImage received from {topic} in ROS domain {source_domain}')
        if errors:
            raise RuntimeError('camera relay failed') from errors[0]
        yield forwarded_topic
        if errors:
            raise RuntimeError('camera relay failed') from errors[0]
