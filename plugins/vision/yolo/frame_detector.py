"""Frame-bound segmentation worker for the fixed-wrist station.

Receive newline-delimited requests over stdin (local pipe or SSH); stdout is replies only.
"""

import base64
import contextlib
import hashlib
import json
import sys
import time
import uuid
from collections import OrderedDict
from pathlib import Path

import cv2
import numpy as np
if __package__:
    from .packet_builder import normalized_detection
    from .color_features import dominant_color
else:  # isolated worker from a standalone plugin archive
    from packet_builder import normalized_detection
    from color_features import dominant_color


def overlap(a, b):
    lo, hi = np.maximum(a[:2], b[:2]), np.minimum(a[2:], b[2:])
    area = float(np.prod(np.maximum(0, hi - lo)))
    return area / max(1, (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - area)


class HeadDetector:
    """One local model with a bounded, exposure-keyed result cache."""
    def __init__(self, config, name):
        self.cache = OrderedDict()
        self.previous = {}
        self.max_track_gap_ns = config.get("max_frame_age_ms", 1000) * 1_000_000
        self.device = config["device"]
        spec = config[name]
        path = Path(config["weights_dir"]) / spec["file"]
        version = hashlib.sha256(path.read_bytes()).hexdigest()
        if version != spec["sha256"]:
            raise ValueError("weight_hash_mismatch:" + name)
        with contextlib.redirect_stdout(sys.stderr):
            from ultralytics import YOLO
            self.head = (name, YOLO(str(path)), version, spec)

    def associate_target(self, identity, objects, captured_ns):
        # Short-term continuity only. Reuse a track only on a mutual unique match.
        stream = (identity["camera_id"], identity["source_epoch"], identity["stream_id"])
        stamp, previous = self.previous.get(stream, (0, {}))
        if not 0 < captured_ns - stamp <= self.max_track_gap_ns:
            previous = {}
        rows = [o for o in objects if o["role"] == "target"]
        matches = [[key for key, box in previous.items() if overlap(box, row["bbox_xyxy"]) >= .35]
                   for row in rows]
        current = {}
        for index, (row, keys) in enumerate(zip(rows, matches), 1):
            key = (keys[0] if len(keys) == 1 and sum(keys[0] in m for m in matches) == 1
                   else uuid.uuid4().hex)
            row.update(number=index, track_id=key)
            row["target_ref"]["object_id"] = key
            current[key] = row["bbox_xyxy"]
        self.previous = {k: v for k, v in self.previous.items() if k[0] != stream[0]}
        self.previous[stream] = captured_ns, current

    def detect(self, request):
        identity = request["identity"]
        camera = identity["camera_id"]
        if camera not in ("camera1", "camera2") or not all(
            identity.get(k) for k in ("source_epoch", "stream_id", "frame_id")
        ):
            raise ValueError("missing_capture_identity")
        jpeg = base64.b64decode(request["jpeg"], validate=True)
        image_hash = hashlib.sha256(jpeg).hexdigest()
        if image_hash != request["sha256"]:
            raise ValueError("frame_hash_mismatch")
        key = (
            camera,
            identity["source_epoch"],
            identity["stream_id"],
            identity["frame_id"],
        )
        if key in self.cache:
            cached = self.cache[key]
            if cached["sha256"] != image_hash:
                raise ValueError("frame_identity_reused")
            return cached
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise ValueError("invalid_jpeg")
        h, w = frame.shape[:2]
        objects, versions = [], {}
        start = time.monotonic_ns()
        head, model, version, spec = self.head
        versions[head] = version
        result = model.predict(
            frame,
            device=self.device,
            conf=spec["conf"],
            iou=spec["iou"],
            imgsz=spec["imgsz"],
            rect=True,
            retina_masks=True,
            verbose=False,
        )[0]
        for index, (box, mask) in enumerate(
            zip(result.boxes, result.masks.data.cpu().numpy()) if result.masks is not None else ()
        ):
            label = result.names[int(box.cls.item())]
            if head == "pads" and label not in spec["classes"]:
                continue
            if mask.shape != (h, w):
                raise ValueError("mask_resolution_mismatch")
            pixels = np.asarray(mask > 0.5, np.uint8)
            ok, png = cv2.imencode(".png", pixels)
            if not ok:
                raise ValueError("mask_encode_failed")
            row = normalized_detection(
                frame_id=0,
                class_name=label,
                confidence=box.conf.item(),
                bbox_xyxy=box.xyxy[0].int().tolist(),
                image_width=w,
            )
            obj = f"{head}-{index}"
            row.update(
                track_id=obj,
                target_ref=dict(identity, object_id=obj),
                mask_png=base64.b64encode(png).decode("ascii"),
            )
            row.update(role="pad" if head == "pads" else "target", model=head,
                       color=dominant_color(frame, pixels))
            objects.append(row)
        self.associate_target(identity, objects, request.get("captured_ns", time.monotonic_ns()))
        reply = dict(
            identity=identity,
            sha256=image_hash,
            width=w,
            height=h,
            models=versions,
            elapsed_ms=(time.monotonic_ns() - start) / 1e6,
            objects=objects,
        )
        self.cache[key] = reply
        if len(self.cache) > 8:
            self.cache.popitem(last=False)
        return reply


def serve(config, name):
    detector = HeadDetector(config, name)
    for line in sys.stdin.buffer:
        try:
            reply = {"result": detector.detect(json.loads(line))}
        except (ValueError, KeyError, TypeError, RuntimeError, cv2.error) as exc:
            reply = {"error": str(exc)}
        print(json.dumps(reply, separators=(",", ":"), allow_nan=False), flush=True)
    return 0
