"""Replay and detector checks using synthetic JPEGs, local fake heads and no device."""
import base64
import hashlib
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from plugins.vision.jetmax_perception.fixed_wrist import PAD_LABELS, TASK_LABELS, StationDetector
from plugins.vision.jetmax_perception.station import observe
from scripts.calibration.review_video import export
from scripts.calibration.workstation import replay


def frame():
    raw = cv2.imencode(".jpg", np.full((80, 120, 3), (180, 0, 145), np.uint8))[1].tobytes()
    identity = dict(camera_id="camera1", source_epoch="a", stream_id="live", frame_id="1")
    return dict(identity=identity, jpeg=base64.b64encode(raw).decode(),
                sha256=hashlib.sha256(raw).hexdigest(), captured_ns=1)


@pytest.fixture
def heads(tmp_path, monkeypatch):
    calls = dict(general=0, task=0)

    class Synthetic:
        def __init__(self, path):
            self.name = Path(path).stem
            self.names = dict(enumerate(sorted(PAD_LABELS | TASK_LABELS)))

        def predict(self, *args, **kwargs):
            calls[self.name] += 1
            rows = [("gripper_left", 94)] if self.name == "task" else [("vase", 10), ("cup", 42), ("other", 72)]
            masks, boxes, names = [], [], []
            for idx, (label, x) in enumerate(rows):
                names.append(label)
                mask = np.zeros((80, 120), np.float32)
                mask[12:60, x:x+20] = 1
                masks.append(mask)
                coords = [x, 12, x+20, 60]
                boxes.append(NS(cls=np.array(idx), conf=np.array(.87),
                                xyxy=[NS(int=lambda xy=coords: np.asarray(xy))]))
            return [NS(masks=NS(data=NS(cpu=lambda: NS(numpy=lambda: np.array(masks)))),
                       boxes=boxes, names=names)]

    monkeypatch.setitem(sys.modules, "ultralytics", NS(YOLO=Synthetic))
    cfg = dict(weights_dir=tmp_path, device="cpu")
    for name in calls:
        path = tmp_path / (name + ".pt")
        path.write_bytes(name.encode())
        cfg[name] = dict(file=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                         imgsz=416, conf=.25, iou=.45)
    return cfg, calls


@pytest.mark.parametrize("general,task", [(True, True), (False, True), (True, False), (False, False)])
def test_shared_exposure_cache_and_explicit_switches(heads, general, task):
    cfg, calls = heads
    switches = dict(general=general, task=task)
    detector = StationDetector(dict(cfg, enabled=switches))
    image = frame()
    result = detector.detect(image)
    assert detector.detect(image) is result and calls == switches
    assert ("general" in result["models"]) == general
    assert ("task" in result["models"]) == ("pads" in result["models"]) == task
    if not all(switches.values()):
        assert result["unavailable"]
        assert observe(image, result, {"fixed_wrist": {}})["observation_only"]
    with pytest.raises(ValueError, match="frame_identity_reused"):
        detector.detect(dict(image, jpeg="YQ==", sha256=hashlib.sha256(b"a").hexdigest()))
    with pytest.raises(ValueError, match="frame_hash_mismatch"):
        detector.detect(dict(image, sha256="0" * 64))
    assert calls == switches


def test_multiple_targets_fingers_and_change_of_source(heads):
    detector = StationDetector(heads[0])
    image = frame()
    first, second, other, pad = detector.detect(image)["objects"]
    assert [o["number"] for o in (first, second, other)] == [1, 2, 3]
    assert other["class_name"] == "other"
    assert pad["role"] == "pad" and "number" not in pad
    next_frame = dict(image, identity=dict(image["identity"], frame_id="2"), captured_ns=2)
    assert detector.detect(next_frame)["objects"][0]["track_id"] == first["track_id"]
    switched = dict(image, identity=dict(image["identity"], source_epoch="b"), captured_ns=3)
    assert detector.detect(switched)["objects"][0]["track_id"] != first["track_id"]


def test_no_model_download_or_fallback(tmp_path, heads, monkeypatch):
    cfg, _ = heads
    monkeypatch.setitem(sys.modules, "ultralytics", None)
    with pytest.raises(ValueError, match="invalid_detector_switch"):
        StationDetector(dict(cfg, enabled={"task": 1}))
    path = tmp_path / cfg["general"]["file"]
    path.unlink()
    with pytest.raises(FileNotFoundError):
        StationDetector(cfg)
    path.write_bytes(b"corrupt")
    with pytest.raises(ValueError, match="weight_hash_mismatch"):
        StationDetector(cfg)


def test_replay_never_restores_a_live_authorization(tmp_path, heads):
    image = dict(frame(), origin="nano", validated_exposure=True, planner_socket="/not/used")
    output = tmp_path / "run"
    stream = io.StringIO(json.dumps(image))
    assert replay(stream, output, StationDetector(heads[0]), {"fixed_wrist": {}}) == 1
    record = json.loads((output / "000000-camera1.input.json").read_text())
    assert record["origin"] == "replay" and record["validated_exposure"] is False
    assert "planner_socket" not in record
    result = json.loads((output / "measurements.jsonl").read_text())["result"]
    assert result["motion_ready"] is False and result["observation_only"] is True
    assert result["identity"] == image["identity"] and result["sha256"] == image["sha256"]
    with pytest.raises(FileExistsError):
        replay(stream, output, StationDetector(heads[0]), {"fixed_wrist": {}})
    record["sha256"] = "0" * 64
    (output / "000000-camera1.input.json").write_text(json.dumps(record))
    with pytest.raises(ValueError, match="source_frame_hash_mismatch"):
        export(output, 2, "disabled")
