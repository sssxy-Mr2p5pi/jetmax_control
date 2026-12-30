"""Pin a fresh validated exposure once, within a single running EX parent."""

from collections import deque
from copy import deepcopy
from threading import RLock
import time

import numpy as np

from . import active_cameras, digest, segment_age_ms


class SegmentObservations:
    def __init__(self, observations, initial, record, profile=None):
        p = profile or {}
        self.cameras = active_cameras(p)
        self.max_age_ms = segment_age_ms(p)
        self.dynamic = p.get("target_geometry") == "rgbd"
        self.max_skew_ns = p.get("max_camera_skew_ms", 200) * 1_000_000 if len(self.cameras) > 1 else 0
        self.source = observations
        self.initial = deepcopy(initial.snapshot["fixed_wrist"])
        self.session = (initial.session, initial.generation)
        self.record = record
        self.lock = RLock()
        self.seen = deque(maxlen=64)
        self.floor = 0
        self.pose = None
        self.identities = {}

    def check_source(self, *args, **kwargs):
        return self.source.check_source(*args, **kwargs)

    def read(self):
        with self.lock:
            try:
                current = self.source.read(include_images=False)
                if not self._remember(current):
                    self.seen.clear()
                return current
            except Exception:
                self.seen.clear()
                raise

    def _remember(self, current):
        if self.session != (current.session, current.generation):
            return False
        rows = current.snapshot.get("fixed_wrist", {})
        now = time.monotonic_ns()
        frames, stamps, pose, identities = [], [], [], {}
        for camera in self.cameras:
            row = rows.get(camera)
            first = self.initial[camera]
            if not row or row.get("validated_exposure") is not True or not row.get("driver"):
                return False
            if row.get("observation_only") or row.get("preview_evidence") or row.get("reasons"):
                return False
            if any(row.get(k) != first.get(k) for k in ("driver", "profile_hash", "models")):
                return False
            ident = row["identity"]
            if (ident.get("camera_id") != camera or not ident.get("frame_id")
                    or any(not ident.get(k) or ident[k] != first["identity"][k]
                           for k in ("camera_id", "source_epoch", "stream_id"))):
                return False
            stamp = row.get("captured_ns")
            if (type(stamp) is not int or stamp <= self.floor
                    or not 0 <= now - stamp <= self.max_age_ms * 1_000_000):
                return False
            # Digest the returned frame, including its timestamp and geometry.
            # Keeping references to mutable world state would permit a changed pin.
            signature = digest(row)
            previous = self.identities.get(camera)
            if previous:
                last_id, last_stamp, last_digest = previous
                if (stamp < last_stamp or (stamp == last_stamp or ident["frame_id"] == last_id)
                        and signature != last_digest):
                    return False
            identities[camera] = (ident["frame_id"], stamp, signature)
            frames.append(signature)
            stamps.append(stamp)
            pose.append((row.get("raw"), row.get("exposure_pwm_deg"), row.get("exposure_pwm_unwritten")))
        if max(stamps) - min(stamps) > self.max_skew_ns:
            return False
        if not self.dynamic:
            anchor = np.asarray(self.initial["camera1"].get("surface_m"), dtype=float)
            point = np.asarray(rows["camera1"].get("surface_m"), dtype=float)
            if not (anchor.shape == point.shape == (3,) and np.linalg.norm(point[:2] - anchor[:2]) <= 0.035):
                return False
        # Port creation may overlap another read. Only keep earlier samples
        # taken at the same pose and PWM, by the same sources, in this parent.
        pose = digest(pose)
        if pose != self.pose:
            self.seen.clear()
        self.pose = pose
        self.identities = identities
        entry = (tuple(frames), min(stamps), max(stamps))
        if not self.seen or entry != self.seen[-1]:
            self.seen.append(entry)
        return True

    def pin(self, port, rows):
        with self.lock:
            frames = tuple(digest(row) for row in rows)
            entry = next((e for e in reversed(self.seen) if e[0] == frames), None)
            if entry is None:
                raise ValueError("segment_frame_changed")
            _, stamp, latest = entry
            now = time.monotonic_ns()
            if latest > now or not 0 <= now - stamp <= self.max_age_ms * 1_000_000:
                raise ValueError("stale_frame")
            # Consume the entire pre-command window even if recording fails.
            self.floor = self.seen[-1][2]
            self.seen.clear()
            self.record(port, stamp)
