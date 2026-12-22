"""Exercise fusion and frame identities with deterministic model outputs."""
import base64
import hashlib
from pathlib import Path
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
GEMINI = ROOT / "plugins/vision/jetmax_gripper_yolo"


@pytest.fixture
def worker(monkeypatch):
    from plugins.vision.yolo import frame_detector as module
    return module


def model(rows):
    masks, boxes, names = [], [], []
    for idx, (label, x) in enumerate(rows):
        names.append(label)
        mask = np.zeros((80,120), np.float32)
        mask[12:60,x:x+20] = 1
        masks.append(mask)
        coords = [x,12,x+20,60]
        boxes.append(NS(cls=np.array(idx), conf=np.array(.87),
                        xyxy=[NS(int=lambda xy=coords: np.asarray(xy))]))
    result = NS(masks=NS(data=NS(cpu=lambda:NS(numpy=lambda:np.array(masks)))),
                boxes=boxes, names=names)
    return NS(predict=lambda *args, **kw: [result])


def test_unknown_objects_multiple_targets_and_fingers(worker):
    from collections import OrderedDict
    from plugins.control.jetmax_basic_actions.fixed_wrist.detectors import StationDetector
    d = StationDetector.__new__(StationDetector)
    d.unavailable = {}
    d.detectors = {}
    d.cache = OrderedDict()
    opts = dict(classes=["gripper_left", "gripper_right"], conf=.25, iou=.45, imgsz=416)
    for head, rows in (("general", [("vase",10),("cup",42),("other",72)]),
                       ("pads", [("gripper_left",94),("other",10)])):
        detector = worker.HeadDetector.__new__(worker.HeadDetector)
        detector.cache, detector.previous = OrderedDict(), {}
        detector.max_track_gap_ns, detector.device = 10**9, "cpu"
        detector.head = (head, model(rows), head, opts)
        d.detectors[head] = detector
    rgb = np.full((80,120,3), (180,0,145), np.uint8)
    data = cv2.imencode(".jpg",rgb)[1].tobytes()
    identity = dict(camera_id="camera1", source_epoch="a", stream_id="live", frame_id="1")
    frame = dict(identity=identity, jpeg=base64.b64encode(data).decode(),
                 sha256=hashlib.sha256(data).hexdigest(), captured_ns=1)
    reply = d.detect(frame)
    assert d.detect(frame) is reply
    a, b, c, pad = reply["objects"]
    assert [o["number"] for o in (a,b,c)] == [1,2,3]
    assert a["color"] == "purple" and c["class_name"] == "other"
    assert pad["role"] == "pad" and "number" not in pad
    second = d.detect(dict(frame, identity=dict(identity, frame_id="2"), captured_ns=2))
    assert second["objects"][0]["track_id"] == a["track_id"]
    changed = d.detect(dict(frame, identity=dict(identity, source_epoch="b"), captured_ns=3))
    assert changed["objects"][0]["track_id"] != a["track_id"]
    with pytest.raises(ValueError, match="frame_identity_reused"):
        d.detect(dict(frame, jpeg="YQ==", sha256=hashlib.sha256(b"a").hexdigest()))


def test_same_color_extraction_and_no_silent_weight_download(tmp_path):
    from scripts.package_vision import package_vision
    assert (GEMINI/"color_features.py").read_bytes() == (GEMINI.parent/"yolo/color_features.py").read_bytes()
    with pytest.raises(ValueError, match="missing or mismatched"):
        list(package_vision(tmp_path/"out", tmp_path))


@pytest.mark.parametrize("disabled", [None, "general", "pads", "both"])
def test_detector_switches_and_exposure_cache(disabled, monkeypatch):
    from plugins.control.jetmax_basic_actions.fixed_wrist import detectors
    counts = {"general": 0, "pads": 0}
    def fake(name):
        head = "general" if name.endswith(".yolo.detector") else "pads"
        def detect(frame):
            counts[head] += 1
            return dict(identity=frame["identity"], sha256=frame["sha256"], models={head:head},
                        width=20, height=12, objects=[])
        return NS(create_detector=lambda config: NS(detect=detect))
    monkeypatch.setattr(detectors, "import_module", fake)
    enabled = {h: disabled not in (h, "both") for h in counts}
    pair = detectors.StationDetector(dict(general={}, pads={}, enabled=enabled))
    jpeg = cv2.imencode(".jpg", np.zeros((12,20,3), np.uint8))[1].tobytes()
    frame = dict(identity=dict(camera_id="camera1", source_epoch="a", stream_id="rgb", frame_id="3"),
                 jpeg=base64.b64encode(jpeg).decode(), sha256=hashlib.sha256(jpeg).hexdigest())
    result = pair.detect(frame)
    assert pair.detect(frame) is result
    assert counts == enabled
    assert set(result["models"]) == {h for h in enabled if enabled[h]}
    assert set(result["unavailable"]) == {h for h in enabled if not enabled[h]}


@pytest.mark.parametrize("mismatch", ["sha256", "identity"])
def test_cross_camera_or_cross_jpeg_packet_is_rejected(mismatch):
    from plugins.control.jetmax_basic_actions.fixed_wrist.detectors import StationDetector
    d = StationDetector({})
    jpeg = b"immutable capture"
    frame = dict(identity=dict(camera_id="camera1", source_epoch="a", stream_id="rgb", frame_id="3"),
                 jpeg=base64.b64encode(jpeg).decode(), sha256=hashlib.sha256(jpeg).hexdigest())
    packet = dict(frame, objects=[], models={"pads":"abc"}, width=20, height=12)
    packet[mismatch] = "different" if mismatch == "sha256" else dict(frame["identity"], camera_id="camera2")
    d.detectors["pads"] = NS(detect=lambda _: packet)
    with pytest.raises(ValueError, match="unpaired_result"):
        d.detect(frame)


def test_missing_optional_weights_and_corrupt_digest(tmp_path):
    from plugins.control.jetmax_basic_actions.fixed_wrist.detectors import StationDetector
    cfg = dict(device="cpu", weights_dir=tmp_path, pads=dict(file="best.pt", sha256="invalid"))
    assert StationDetector(cfg).unavailable["pads"] == "FileNotFoundError"
    (tmp_path/"best.pt").write_bytes(b"corrupt")
    with pytest.raises(ValueError, match="weight_hash_mismatch"):
        StationDetector(cfg)
