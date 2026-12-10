"""Check image/cloud correspondence for distinct ROS stamps, including RViz subscriptions."""

import argparse
import json
import time
from collections import OrderedDict
from pathlib import Path

import numpy as np
import rclpy
from geometry import project_unit
from messages import FRAME, PREFIX, TYPES


def verify(output, count, timeout, require_rviz):
    node = rclpy.create_node("gemini_depth_acceptance")
    groups = OrderedDict()
    rows = []

    def receive(key, msg):
        ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if msg.header.frame_id != FRAME:
            raise ValueError("unexpected optical frame")
        group = groups.setdefault(ns, {})
        group[key] = msg
        while len(groups) > 12:
            groups.popitem(last=False)
        if len(group) != 3 or (rows and rows[-1]["stamp_ns"] >= ns):
            return
        image, info, cloud = (group[k] for k in ("image_m", "camera_info", "points"))
        if (
            image.encoding != "32FC1"
            or [(f.name, f.offset, f.datatype, f.count) for f in cloud.fields]
            != [(v, i * 4, 7, 1) for i, v in enumerate("xyz")]
            or cloud.is_bigendian
            or image.is_bigendian
            or cloud.point_step != 12
            or cloud.is_dense
            or image.step != 4 * image.width
            or cloud.row_step != 12 * image.width
            or (image.height, image.width) != (cloud.height, cloud.width)
            or (image.height, image.width) != (info.height, info.width)
        ):
            raise ValueError("invalid image/cloud layout")
        z = np.frombuffer(image.data, "<f4").reshape(image.height, image.width)
        xyz = np.frombuffer(cloud.data, "<f4").reshape(image.height, image.width, 3)
        valid = np.isfinite(z) & (z >= 0.04) & (z <= 1.0)
        if (
            not np.any(valid)
            or not np.array_equal(z[valid], xyz[:, :, 2][valid])
            or not np.isnan(xyz[~valid]).all()
        ):
            raise ValueError("depth/cloud mismatch")
        v, u = np.nonzero(valid)
        ids = np.linspace(0, len(v) - 1, 20, dtype=int)
        pts = xyz[v[ids], u[ids]]
        x, y = project_unit(
            pts[:, 0] / pts[:, 2],
            pts[:, 1] / pts[:, 2],
            list(info.d) + [0.0] * (8 - len(info.d)),
        )
        error = float(
            np.max(
                np.hypot(
                    info.k[0] * x + info.k[2] - u[ids],
                    info.k[4] * y + info.k[5] - v[ids],
                )
            )
        )
        if not np.isfinite(error) or error > 0.1:
            raise ValueError("pixel roundtrip mismatch")
        rows.append(
            dict(
                stamp_ns=ns,
                working_points=int(valid.sum()),
                max_pixel_error=error,
                width=image.width,
                height=image.height,
                wall_received_ns=time.time_ns(),
            )
        )

    subs = [
        node.create_subscription(t, PREFIX + k, lambda m, k=k: receive(k, m), 2)
        for k, t in TYPES.items()
    ]
    deadline = time.monotonic() + timeout
    rviz = {}
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(rows) >= count:
                rviz = {
                    k: [
                        s.node_name
                        for s in node.get_subscriptions_info_by_topic(PREFIX + k)
                        if s.node_name.startswith("rviz")
                    ]
                    for k in ("image_m", "points")
                }
                if not require_rviz or all(rviz.values()):
                    break
        passed = len(rows) >= count and (not require_rviz or all(rviz.values()))
        result = dict(
            passed=passed,
            distinct_frames=len(rows),
            rviz_subscriptions=rviz,
            frames=rows,
        )
        output.write_text(json.dumps(result, indent=2))
        print(
            json.dumps({k: v for k, v in result.items() if k != "frames"}), flush=True
        )
        return passed
    finally:
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("output", type=Path)
    p.add_argument("--count", type=int, default=10)
    p.add_argument("--timeout", type=float, default=70)
    p.add_argument("--require-rviz", action="store_true")
    a = p.parse_args()
    rclpy.init()
    try:
        ok = verify(a.output, a.count, a.timeout, a.require_rviz)
    finally:
        rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
