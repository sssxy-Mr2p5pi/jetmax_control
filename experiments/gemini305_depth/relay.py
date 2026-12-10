"""Request the latest synchronized ROS measurements over a subscriber-only SSH subprocess."""

import argparse
import hashlib
import json
import lzma
import queue
import select
import shlex
import struct
import subprocess
import sys
import threading
import time
from collections import OrderedDict

import numpy as np
import rclpy
from geometry import FRAME, geometry, metric
from messages import PREFIX, TYPES, Publishers, byte_array, products
from rclpy.serialization import deserialize_message, serialize_message
from std_msgs.msg import String
from visualization_msgs.msg import Marker

LIMIT = 32 * 1024 * 1024


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def rebuild(image, info):
    z = np.frombuffer(image.data, "<f4").reshape(image.height, image.width)
    coeff = list(info.d) + [0.0] * (8 - len(info.d))
    cal = dict(
        width=info.width,
        height=info.height,
        fx=info.k[0],
        fy=info.k[4],
        cx=info.k[2],
        cy=info.k[5],
        model="BROWN_CONRADY_K6"
        if info.distortion_model == "rational_polynomial"
        else "BROWN_CONRADY",
        coeff=coeff,
    )
    _, xyz, _ = geometry(z, cal)
    return products(stamp(image), z, cal, xyz)["points"]


def pack_depth(image, scale):
    """Lossless integer transport when the source pixels can be exactly reconstructed."""
    if (
        scale is None
        or not np.isfinite(scale)
        or scale <= 0
        or image.encoding != "32FC1"
        or image.is_bigendian
    ):
        return None
    z = np.frombuffer(image.data, "<f4").reshape(image.height, image.width)
    counts = np.rint(np.where(np.isfinite(z), z, 0).astype(np.float64) * (1000 / scale))
    if counts.min() < 0 or counts.max() > 65535:
        return None
    raw = counts.astype("<u2")
    recovered = metric(raw, scale)
    if recovered.tobytes() != image.data.tobytes():
        return None
    return raw


def encode(msgs, scale=None):
    # Send a compact representation only when it reproduces the entire original cloud.
    # The fallback passes the native PointCloud2 serialization, including all fields.
    meta = {}
    parts = []
    for key, msg in msgs.items():
        if key == "points" and "camera_info" in msgs:
            predicted = rebuild(msgs["image_m"], msgs["camera_info"])
            if msg == predicted:
                meta["points_sha256"] = hashlib.sha256(msg.data).hexdigest()
                continue
        if key == "image_m":
            raw = pack_depth(msg, scale)
            if raw is not None:
                shell = TYPES["image_m"](
                    header=msg.header,
                    height=msg.height,
                    width=msg.width,
                    encoding=msg.encoding,
                    is_bigendian=msg.is_bigendian,
                    step=msg.step,
                )
                data = serialize_message(shell)
                meta["depth_codes"] = [
                    scale,
                    len(data),
                    hashlib.sha256(msg.data).hexdigest(),
                ]
                data += raw.tobytes()
            else:
                data = serialize_message(msg)
        else:
            data = serialize_message(msg)
        meta[key] = len(data)
        parts.append(data)
    header = json.dumps(meta, separators=(",", ":")).encode() + b"\n"
    return lzma.compress(header + b"".join(parts), preset=1)


def decode(packet):
    header, rest = lzma.decompress(packet).split(b"\n", 1)
    specs = json.loads(header)
    msgs = {}
    for k, n in specs.items():
        if k in ("depth_codes", "points_sha256"):
            continue
        if k == "image_m" and "depth_codes" in specs:
            scale, length, digest = specs["depth_codes"]
            image = deserialize_message(rest[:length], TYPES[k])
            raw = np.frombuffer(rest[length:n], "<u2").reshape(
                image.height, image.width
            )
            data = metric(raw, scale).tobytes()
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError("depth image checksum mismatch")
            image.data = byte_array(data)
            msgs[k] = image
        else:
            msgs[k] = deserialize_message(rest[:n], TYPES[k])
        rest = rest[n:]
    if rest or "image_m" not in msgs:
        raise ValueError("invalid depth packet")
    if "points_sha256" in specs:
        cloud = rebuild(msgs["image_m"], msgs["camera_info"])
        if hashlib.sha256(cloud.data).hexdigest() != specs["points_sha256"]:
            raise ValueError("pointcloud checksum mismatch")
        msgs["points"] = cloud
    return msgs


def stream():
    rclpy.init()
    node = rclpy.create_node("gemini305_ssh_subscriber")
    frames = OrderedDict()

    def receive(k, m):
        if m.header.frame_id != FRAME:
            return
        key = stamp(m)
        if key not in frames:
            frames[key] = (time.monotonic(), {})
        frames[key][1][k] = m
        while len(frames) > 10:
            frames.popitem(last=False)

    subs = [
        node.create_subscription(t, PREFIX + k, lambda m, k=k: receive(k, m), 2)
        for k, t in TYPES.items()
    ]
    source_status = {}

    def on_status(message):
        source_status.update(json.loads(message.data))

    status_sub = node.create_subscription(String, PREFIX + "status", on_status, 2)
    pending = False
    last = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.04)
            if not pending and select.select([sys.stdin.buffer], [], [], 0)[0]:
                if sys.stdin.buffer.read(1) != b"N":
                    break
                pending = True
            if not pending:
                continue
            # Wait for the matching cloud; if only depth is available, still mirror the image.
            now = time.monotonic()
            for key, (first, msgs) in reversed(frames.items()):
                if (
                    (last is not None and key <= last)
                    or "image_m" not in msgs
                    or now - first > 2
                ):
                    continue
                if len(msgs) != 3 and (
                    source_status.get("state") in (None, "live", "stale")
                    or now - first < 0.2
                ):
                    continue
                packet = encode(msgs, source_status.get("mm_per_count"))
                sys.stdout.buffer.write(struct.pack("!I", len(packet)) + packet)
                sys.stdout.buffer.flush()
                pending = False
                last = key
                break
    finally:
        node.destroy_subscription(status_sub)
        for sub in subs:
            node.destroy_subscription(sub)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def read_exact(f, n):
    result = bytearray()
    while len(result) < n:
        chunk = f.read(n - len(result))
        if not chunk:
            raise EOFError("camera relay ended")
        result.extend(chunk)
    return bytes(result)


def mirror(args):
    rclpy.init()
    node = rclpy.create_node("gemini305_workstation")
    pub = Publishers(node)
    indicator = node.create_publisher(Marker, PREFIX + "connection_marker", 1)
    received = queue.Queue(maxsize=1)
    stopping = threading.Event()
    processes = []

    def reader():
        while not stopping.is_set():
            try:
                with subprocess.Popen(
                    [
                        "ssh",
                        "-T",
                        "-o",
                        "BatchMode=yes",
                        "-o",
                        "ConnectTimeout=12",
                        "-o",
                        "ServerAliveInterval=15",
                        "-o",
                        "ServerAliveCountMax=3",
                        "--",
                        args.host,
                        "bash " + shlex.quote(args.remote_script) + " stream",
                    ],
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                ) as proc:
                    processes.append(proc)
                    try:
                        while not stopping.is_set():
                            proc.stdin.write(b"N")
                            proc.stdin.flush()
                            size = struct.unpack("!I", read_exact(proc.stdout, 4))[0]
                            if not 0 < size <= LIMIT:
                                raise ValueError("invalid relay length")
                            msgs = decode(read_exact(proc.stdout, size))
                            if not received.full():
                                received.put_nowait(msgs)
                    finally:
                        proc.terminate()
                        proc.wait()
                        processes.remove(proc)
            except (OSError, EOFError, ValueError, lzma.LZMAError) as exc:
                print(str(exc), file=sys.stderr, flush=True)
                stopping.wait(1)

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    last = None
    state = None
    last_stamp = None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                msgs = received.get_nowait()
            except queue.Empty:
                msgs = None
            if msgs:
                last = time.monotonic()
                last_stamp = stamp(msgs["image_m"])
                pub.send(msgs)
                complete = len(msgs) == 3
            new = (
                "stale"
                if last is None or time.monotonic() - last > args.stale_seconds
                else "live"
                if complete
                else "depth_only"
            )
            age = None if last_stamp is None else (time.time_ns() - last_stamp) / 1e9
            if new == "live" and age is not None and age > args.stale_seconds:
                new = "delayed"
            if new != state:
                print(json.dumps(dict(state=new, stamp_ns=last_stamp)), flush=True)
                state = new
            status = String(
                data=json.dumps(dict(state=state, stamp_ns=last_stamp, age_seconds=age))
            )
            pub.status.publish(status)
            mark = Marker()
            mark.header.frame_id = FRAME
            mark.ns = "connection"
            mark.id = 0
            mark.action = Marker.DELETE if state == "live" else Marker.ADD
            mark.type = Marker.TEXT_VIEW_FACING
            mark.pose.orientation.w = 1.0
            mark.pose.position.z = 0.30
            mark.scale.z = 0.035
            mark.color.r = 1.0
            mark.color.g = 0.35
            mark.color.a = 1.0
            mark.text = (
                state.upper() if age is None else f"{state.upper()} {max(0, age):.1f}s"
            )
            indicator.publish(mark)
    finally:
        stopping.set()
        for proc in processes.copy():
            proc.terminate()
        th.join(timeout=8)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    cmds = p.add_subparsers(dest="mode", required=True)
    cmds.add_parser("stream")
    view = cmds.add_parser("mirror")
    view.add_argument("host")
    view.add_argument("remote_script")
    view.add_argument("--stale-seconds", type=float, default=4)
    args = p.parse_args()
    if args.mode == "stream":
        stream()
    else:
        mirror(args)
