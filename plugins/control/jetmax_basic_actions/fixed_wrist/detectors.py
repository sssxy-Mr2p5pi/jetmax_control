"""Fan one immutable capture out to the enabled plugin workers, once per exposure."""
import base64
from collections import OrderedDict
import hashlib
from importlib import import_module
import time

import cv2
import numpy as np

PLUGINS = {"general": "yolo", "pads": "jetmax_gripper_yolo"}


class StationDetector:
    def __init__(self, config):
        self.detectors = {}
        self.cache = OrderedDict()
        self.unavailable = {}
        for head, plugin in PLUGINS.items():
            if config.get("enabled", {}).get(head, True) is not True or head not in config:
                self.unavailable[head] = "disabled"
                continue
            try:
                module = import_module("plugins.vision." + plugin + ".detector")
                self.detectors[head] = module.create_detector(config)
            except (ImportError, FileNotFoundError, RuntimeError) as exc:
                self.unavailable[head] = type(exc).__name__
            # A configured but wrong digest is an integrity error, never a fallback.

    def detect(self, frame):
        identity = frame["identity"]
        key = tuple(identity.get(k) for k in ("camera_id", "source_epoch", "stream_id", "frame_id"))
        if key[0] not in ("camera1", "camera2") or not all(key):
            raise ValueError("missing_capture_identity")
        data = base64.b64decode(frame["jpeg"], validate=True)
        sha = hashlib.sha256(data).hexdigest()
        if sha != frame["sha256"]:
            raise ValueError("frame_hash_mismatch")
        if key in self.cache:
            result = self.cache[key]
            if sha != result["sha256"]:
                raise ValueError("frame_identity_reused")
            return result
        started = time.monotonic_ns()
        result = dict(identity=dict(identity), sha256=sha, models={}, objects=[],
                      unavailable=self.unavailable.copy())
        shape = None
        for name, detector in self.detectors.items():
            try:
                packet = detector.detect(frame)
            except (RuntimeError, OSError, cv2.error) as exc:
                result["unavailable"][name] = type(exc).__name__
                continue
            if (packet["identity"] != identity or packet["sha256"] != sha
                    or set(packet["models"]) != {name}):
                raise ValueError("unpaired_result")
            if shape and shape != (packet["width"], packet["height"]):
                raise ValueError("mask_resolution_mismatch")
            shape = packet["width"], packet["height"]
            for row in packet["objects"]:
                ref = row["target_ref"]
                if any(ref.get(k) != v for k, v in identity.items()):
                    raise ValueError("unpaired_result")
                if name == "pads":
                    if row["role"] != "pad" or row["class_name"] not in ("gripper_left", "gripper_right"):
                        raise ValueError("invalid_finger_result")
                elif row["role"] != "target":
                    raise ValueError("invalid_target_result")
                result["objects"].append(row)
            result["models"].update(packet["models"])
        if shape is None:
            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError("invalid_jpeg")
            shape = image.shape[1], image.shape[0]
        result.update(width=shape[0], height=shape[1], elapsed_ms=(time.monotonic_ns()-started)/1e6)
        self.cache[key] = result
        if len(self.cache) > 8:
            self.cache.popitem(last=False)
        return result
