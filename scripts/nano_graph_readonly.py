"""Read graph and loaded interface in the running driver environment."""
import hashlib
import json
import os
from pathlib import Path
import sys
import time


def driver_environment():
    for p in Path("/proc").glob("[0-9]*"):
        try:
            args = (p / "cmdline").read_bytes().split(b"\0")
            if not any(b"/jetmax_joint_nodes/" in arg for arg in args):
                continue
            values = dict(pair.split(b"=", 1) for pair in (p / "environ").read_bytes().split(b"\0") if b"=" in pair)
            keys = ("PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "ROS_DOMAIN_ID",
                    "ROS_LOCALHOST_ONLY", "ROS_DISTRO", "RMW_IMPLEMENTATION", "CYCLONEDDS_URI")
            return {k:values[k.encode()].decode() for k in keys if k.encode() in values}
        except OSError:
            continue
    raise RuntimeError("active_driver_environment_missing")


def read_graph():
    from ament_index_python.packages import get_package_share_directory
    from jetmax_joint_interfaces.msg import JointState
    import rclpy
    from rclpy.action.graph import get_action_names_and_types
    rclpy.init()
    node = rclpy.create_node("jetmax_b04_readonly_inventory", enable_rosout=False, start_parameter_services=False)
    try:
        time.sleep(3)
        share = Path(get_package_share_directory("jetmax_joint_interfaces"))
        msg = share / "msg/JointState.msg"
        import xml.etree.ElementTree as ET
        rows = {}
        for topic, types in node.get_topic_names_and_types():
            if not topic.startswith(("/jetmax_hw/", "/camera", "/yolo", "/odom", "/cmd_vel", "/clock", "/nav")):
                continue
            rows[topic] = {"types": types, "publishers": [
                dict(node=p.node_namespace.rstrip("/") + "/" + p.node_name,
                     reliability=p.qos_profile.reliability.name, durability=p.qos_profile.durability.name,
                     depth=p.qos_profile.depth) for p in node.get_publishers_info_by_topic(topic)]}
        print(json.dumps(dict(domain=os.getenv("ROS_DOMAIN_ID", "0"), topics=rows,
                              actions=get_action_names_and_types(node), fields=JointState.get_fields_and_field_types(),
                              version=ET.parse(share / "package.xml").getroot().findtext("version"),
                              msg_sha256=hashlib.sha256(msg.read_bytes()).hexdigest()), indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if os.getenv("JETMAX_READONLY_GRAPH") == "1":
        read_graph()
    else:
        args = ["/usr/bin/python3", __file__]
        env = {**os.environ, **driver_environment(), "JETMAX_READONLY_GRAPH": "1"}
        os.execve(args[0], args, env)
