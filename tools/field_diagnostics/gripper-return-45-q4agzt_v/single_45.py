"""Send one absolute 45-degree PWM2 goal through the board's native Action client."""
import sys

import rclpy
from jetmax_joint_interfaces.action import SetGripperAngle
from rclpy.action import ActionClient

sys.path.insert(0, "/home/jetmax/gripper-control")
from gripper_action import record, send


def main():
    rclpy.init()
    node = rclpy.create_node("gripper_single_45")
    client = ActionClient(node, SetGripperAngle, "/jetmax_hw/gripper/set_angle")
    try:
        if not client.wait_for_server(timeout_sec=5):
            record("stopped", reason="gripper Action server unavailable")
            return 1
        return 0 if send(node, client, 45) else 1
    except (TimeoutError, RuntimeError) as error:
        record("stopped", reason=str(error))
        return 2
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
