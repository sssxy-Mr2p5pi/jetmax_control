"""Gemini RGB from an EX-managed compressed-image subscription."""
import json
import time
import uuid
import numpy as np

from astrbot_ex.core.models import Entity, VisionResult
from .client import InferenceClient


class Plugin:
    worker_interval_s = 0.02

    id = "jetmax_perception"

    def __init__(self, context):
        self.context = context
        self.client = self.latest = None
        self.counter = 0

    def on_load(self):
        self.image = None if self.context.config.get("source_mode") == "onboard" else self.context.ros.subscribe("image")

    def merge_capture(self, directory, profile, observation):
        """Read the output of the isolated RGB-D process with the original exposure metadata."""
        from .bridge import ReadingSource
        return ReadingSource(directory, profile).merge(observation)

    def _current_camera(self):
        """Read the same captured bytes as the local RGB-D pipeline, without touching ROS."""
        from .geometry_contract import digest, valid_models
        if self.context.config.get("source_mode") != "onboard":
            return None, None
        try:
            root = self.context.plugin_root.parents[2]
            profile = json.loads((root / "profiles/default/jetmax_real.json").read_bytes())["fixed_wrist"]
            cut = dict(snapshot=dict(sources={}, cameras={}), images={}, received_monotonic_ns={})
            result = self.merge_capture(root / "fixed_wrist", profile, cut)
            row = result["snapshot"]["fixed_wrist"]["camera1"]
            if row.get("profile_hash") != digest(profile) or not valid_models(profile, row.get("models")):
                return None, None
            return row, result["images"]["camera1"]
        except (OSError, LookupError, TypeError, ValueError, AttributeError):
            return None, None

    def read_view_source(self, output):
        """Publish separate target/pad views. These outputs never authorize movement."""
        if output not in ("targets", "fingers"):
            return None
        row, _ = self._current_camera()
        if not row or (output == "fingers" and "pads" not in row["models"]):
            return None
        ident = row["identity"]
        objects = row.get("fingers", []) if output == "fingers" else [
            obj for obj in row["objects"] if obj.get("role") != "pad"]
        data = dict(identity=ident, sha256=row["sha256"], models=row["models"],
                    unavailable=row.get("unavailable", {}), objects=objects)
        return dict(data=data, received_ns=row["captured_ns"], source_epoch=ident["source_epoch"],
                    frame=ident["frame_id"])

    def primitive_camera(self):
        """Optional image evidence for a joint command. No image grants authority."""
        row, jpeg = self._current_camera()
        if not row or row.get("validated_exposure") is not True:
            return None
        ident = row["identity"]
        frame_id = ident.get("frame_id")
        if (type(frame_id) not in (str, int) or not str(frame_id).isdecimal()
                or len(str(frame_id)) > 20 or not ident.get("source_epoch")):
            return None
        stamp = int(frame_id)
        if not (0 <= time.time_ns() - stamp <= 600_000_000
                and 0 <= time.monotonic_ns() - row["captured_ns"] <= 600_000_000):
            return None
        image = dict(source="raw_camera", match="exact", available=True, sha256=row["sha256"],
                     source_stamp_ns=stamp, received_monotonic_ns=row["captured_ns"],
                     observation_id=f'{ident["source_epoch"]}:{frame_id}', **ident)
        evidence = dict(source_id="jetmax.camera.front", observation_id=image["observation_id"],
                        source_epoch=ident["source_epoch"], health={"status": "ok"}, data=dict(image=image))
        return evidence, image, jpeg

    def on_runtime_start(self):
        if self.image is None:
            return
        cfg = self.context.config
        self.client = InferenceClient(cfg.get("python", "python3"), cfg.get("device", "cpu"))
        self.client.start()
        self.stream = uuid.uuid4().hex
        self.source = self.last_stamp = None
        self.started = time.monotonic_ns()

    def on_worker_step(self):
        if not self.client:
            return
        result = self.client.poll()
        if result:
            row, _ = result
            if row["stream_id"] == self.stream and 0 <= time.monotonic_ns() - row["captured_ns"] <= 1_000_000_000:
                self.latest = row
                pub = self.context.config.get("pubsub", {})
                topic = self.id + ".detections"
                if pub.get("publish_enabled") and topic in pub.get("enabled_topics", []):
                    self.context.topic_bus.publish_payload(topic, timestamp=row["timestamp"], source=self.id,
                        payload=row, seq=row["frame_id"], ttl_ms=1000)
        if not self.client.ready:
            return
        item = self.image.take_latest()
        if not item or item.received_monotonic_ns < self.started:
            return
        msg = item.message
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = time.time_ns() - stamp
        if (not 0 <= age <= 1_000_000_000 or not 0 < len(msg.data) <= 8 * 1024 * 1024
                or item.source_id in (None, "", "ambiguous_publisher", "publisher_unknown")):
            return
        source = (item.generation, item.binding_generation, item.source_id)
        if self.source != source:
            self.source = source
            self.stream = uuid.uuid4().hex
            self.last_stamp = self.latest = None
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        self.counter += 1
        identity = dict(camera_id="camera1", source_epoch=self.stream, stream_id=self.stream, frame_id=str(stamp))
        meta = dict(identity=identity, source_epoch=self.stream, stream_id=self.stream, frame_id=self.counter,
                    timestamp=stamp / 1e9, captured_ns=min(item.received_monotonic_ns, time.monotonic_ns() - age))
        self.client.submit(np.frombuffer(msg.data, dtype=np.uint8), meta)

    def get_result(self):
        row = self.latest
        if not row or time.monotonic_ns() - row["captured_ns"] > 1_000_000_000:
            return None
        entities = [Entity(id=o["track_id"], type=o["class_name"], confidence=o["confidence"],
                           bbox_px=tuple(o["bbox_xyxy"])) for o in row["objects"]]
        return VisionResult(frame_id=row["frame_id"], timestamp=row["timestamp"], entities=entities, metadata=row)

    def on_runtime_stop(self, reason="stopped"):
        if self.client:
            self.client.stop()
        self.client = self.latest = None

    def on_unload(self):
        self.on_runtime_stop()
        if self.image is not None:
            self.image.close()
