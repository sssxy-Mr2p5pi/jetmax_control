"""Humble depth-only publisher with SDK device rediscovery after loss of frames."""

import argparse
import json
import time
from contextlib import closing
from pathlib import Path

import rclpy
from messages import Publishers, products
from source import capture, frames
from std_msgs.msg import String


def run(args):
    from pyorbbecsdk import OBError

    rclpy.init()
    node = rclpy.create_node("gemini305_depth")
    pub = Publishers(node)
    pending = args.sample
    serial = args.serial
    last_publish = 0.0
    try:
        while rclpy.ok():
            try:
                with closing(frames(serial)) as stream:
                    for frame in stream:
                        raw, m, z, valid, xyz, _ = frame
                        if not rclpy.ok():
                            return
                        serial = m["serial"]
                        if time.monotonic() - last_publish < 1 / args.publish_hz:
                            continue
                        last_publish = time.monotonic()
                        if pending is not None:
                            capture(pending, frame)
                            pending = None
                        if z is not None:
                            pub.send(products(m["stamp_ns"], z, m["intrinsics"], xyz))
                        state = dict(
                            state=m["geometry_reason"] or "live",
                            stamp_ns=m["stamp_ns"],
                            source_epoch=m["source_epoch"],
                            frame_number=m["frame_number"],
                            mm_per_count=m["mm_per_count"],
                            nonzero_fraction=float((raw != 0).mean()),
                            working_fraction=None
                            if valid is None
                            else float(valid.mean()),
                        )
                        pub.status.publish(String(data=json.dumps(state)))
                        rclpy.spin_once(node, timeout_sec=0)
            except (RuntimeError, OSError, OBError) as exc:
                if not rclpy.ok():
                    break
                node.get_logger().warning(str(exc))
                pub.status.publish(
                    String(data=json.dumps({"state": "stale", "reason": str(exc)}))
                )
                time.sleep(1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--serial")
    p.add_argument("--sample", type=Path)
    p.add_argument(
        "--publish-hz", type=float, default=3, help="maximum Humble publication rate"
    )
    a = p.parse_args()
    if not 0 < a.publish_hz <= 10:
        p.error("--publish-hz must be in (0, 10]")
    if a.sample and a.sample.exists():
        p.error("sample directory already exists")
    run(a)
