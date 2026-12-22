"""Gemini RGB from an EX-managed compressed-image subscription."""
import time
import uuid
import numpy as np

from astrbot_ex.core.models import Entity, VisionResult
from .client import InferenceClient


class Plugin:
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

    def on_runtime_start(self):
        if self.image is None:
            return
        cfg = self.context.config
        self.client = InferenceClient(cfg["python"], cfg["device"])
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
