"""Read fresh states from the four drivers and verify the selected operating mode."""
import json
import sys
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from jetmax_joint_interfaces.msg import JointState

mode, output = sys.argv[1:]
if mode not in ('writable', 'restored'):
    raise ValueError(mode)
writable = mode == 'writable'
joints = ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')
topics = {j: '/jetmax_hw/' + j + '/state' for j in joints}
states = {}
rclpy.init()
node = rclpy.create_node('gripper_acceptance_state_check')

def observe(joint, msg):
    stamp_ns = msg.published_at.sec * 10**9 + msg.published_at.nanosec
    states[joint] = dict(joint=msg.joint, backend=msg.backend, phase=msg.phase,
                         control_enabled=msg.control_enabled, motion_configured=msg.motion_configured,
                         published_ns=stamp_ns, error=msg.error)

def ready():
    for j in joints:
        s = states.get(j)
        if (not s or s['joint'] != j or s['backend'] != 'real' or s['phase'] != 'idle' or s['error']
                or s['control_enabled'] != writable or s['motion_configured'] != (not writable or j == 'gripper')
                or not 0 <= time.time_ns() - s['published_ns'] < 500_000_000
                or node.count_publishers(topics[j]) != 1):
            return False
    return True

try:
    for joint in joints:
        node.create_subscription(JointState, topics[joint],
                                 lambda msg, joint=joint: observe(joint, msg), qos_profile_sensor_data)
    deadline = time.monotonic() + 9
    passed = False
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if ready():
            passed = True
            break
    Path(output).write_text(json.dumps(dict(mode=mode, verified=passed, states=states), indent=2))
    print(mode, 'verified' if passed else 'failed', flush=True)
finally:
    node.destroy_node()
    rclpy.shutdown()
sys.exit(0 if passed else 1)
