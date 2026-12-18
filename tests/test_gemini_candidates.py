"""Exercise fusion and frame identities with deterministic model outputs."""
import base64
import hashlib
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
GEMINI = ROOT / "plugins/vision/jetmax_gemini_yolo"


@pytest.fixture
def worker(monkeypatch):
    monkeypatch.syspath_prepend(str(GEMINI))
    monkeypatch.setitem(sys.modules, "ultralytics", NS(YOLO=None))
    spec = importlib.util.spec_from_file_location("fixture_worker", GEMINI / "fixed_wrist.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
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


def test_unknown_objects_multiple_targets_and_duplicate_hypotheses(worker):
    from collections import OrderedDict
    d = worker.StationDetector.__new__(worker.StationDetector)
    d.cache, d.previous, d.max_track_gap_ns, d.device = OrderedDict(), {}, 10**9, "cpu"
    opts = dict(classes=["gripper_left", "gripper_right"], conf=.25, iou=.45, imgsz=416)
    d.heads = [("general", model([("vase",10),("cup",42)]), "a", opts),
               ("task", model([("strange_shape",10),("other",72)]), "b", opts),
               ("pads", model([("gripper_left",94),("other",10)]), "c", opts)]
    rgb = np.full((80,120,3), (180,0,145), np.uint8)
    data = cv2.imencode(".jpg",rgb)[1].tobytes()
    identity = dict(camera_id="camera1", source_epoch="a", stream_id="live", frame_id="1")
    frame = dict(identity=identity, jpeg=base64.b64encode(data).decode(),
                 sha256=hashlib.sha256(data).hexdigest(), captured_ns=1)
    reply = d.detect(frame)
    assert d.detect(frame) is reply
    a, b, c, pad = reply["objects"]
    assert a["alternatives"][0]["class_name"] == "strange_shape"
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
