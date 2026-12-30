"""Purely synthetic RGB-D and detector outputs. No device, ROS, weights or network."""
import base64
import copy
import hashlib
import importlib.util
import json
import sys
from collections import OrderedDict
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from plugins.vision.jetmax_perception import color_features, rgbd_health, scene
from plugins.vision.jetmax_perception.measure import decode_mask

ROOT = Path(__file__).resolve().parents[1]
PLUGIN = ROOT / "plugins/vision/jetmax_perception"
IDENTITY = dict(camera_id="camera1", source_epoch="sensor-epoch", stream_id="rgb", frame_id="130")
SHAPE = (112, 120)


@pytest.mark.parametrize("h,s,v,label", [
    (160, 40, 150, "pink"), (160, 32, 150, "gray"),
    (115, 48, 188, "white"), (115, 55, 188, "blue"),
    (20, 30, 60, "black"), (6, 213, 220, "red"),
])
def test_masked_hsv(h, s, v, label):
    hsv = np.full((30, 30, 3), (h, s, v), np.uint8)
    hsv[:10] = (80, 252, 248)
    mask = np.ones(hsv.shape[:2], np.uint8)
    mask[:10] = 0
    image = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    assert color_features.dominant_color(image, mask) == label
    assert color_features.dominant_color(image, mask*0) == "unknown"


def mask(box):
    x0, y0, x1, y1 = box
    bits = np.zeros(SHAPE, np.uint8)
    bits[y0:y1, x0:x1] = 1
    return bits


def target(box, key="clock"):
    return dict(class_name=key, bbox_xyxy=list(box), role="target", model="general",
                target_ref=dict(IDENTITY, object_id=key), target_x=(box[0]+box[2])/SHAPE[1]-1,
                mask_png=base64.b64encode(cv2.imencode(".png", mask(box))[1]).decode())


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def detector(monkeypatch):
    monkeypatch.syspath_prepend(str(PLUGIN))
    monkeypatch.setitem(sys.modules, "ultralytics", NS(YOLO=None))
    for module in ("packet_builder", "color_features"):
        monkeypatch.setitem(sys.modules, module, load(PLUGIN / (module + ".py"), module))
    worker = load(PLUGIN / "fixed_wrist.py", "test_worker")
    spec = json.loads((PLUGIN / "detector.json").read_bytes())
    image = np.full((*SHAPE, 3), (20, 100, 200), np.uint8)
    jpeg = cv2.imencode(".jpg", image)[1].tobytes()
    frame = dict(identity=IDENTITY.copy(), jpeg=base64.b64encode(jpeg).decode(),
                 sha256=hashlib.sha256(jpeg).hexdigest(), captured_ns=1)

    def head(rows):
        boxes = [NS(cls=np.array(i), conf=np.array(score),
                    xyxy=[NS(int=lambda b=box: np.array(b))])
                 for i, (label, score, box) in enumerate(rows)]
        masks = np.array([mask(box) for _, _, box in rows])
        result = NS(names=[label for label, _, _ in rows], boxes=boxes,
                    masks=NS(data=NS(cpu=lambda: NS(numpy=lambda: masks))))
        return NS(predict=lambda *_args, **_kwargs: [result])

    def detect(general, task=()):
        d = worker.StationDetector.__new__(worker.StationDetector)
        d.previous, d.cache, d.device, d.max_track_gap_ns = {}, OrderedDict(), "cpu", 10**9
        d.heads = [(name, head(rows), name, spec[name])
                   for name, rows in (("general", general), ("task", task)) if rows]
        return d.detect(frame)["objects"]

    return detect


def test_detection_thresholds_are_separate():
    config = json.loads((PLUGIN / "detector.json").read_bytes())
    assert config["general"]["conf"] == .15
    assert config["task"]["conf"] == .25


@pytest.mark.parametrize("reverse", [False, True])
def test_general_containment_prefers_complete_mask_keeps_alternatives(detector, reverse):
    rows = [("clock", .5, [15, 8, 70, 92]), ("vase", .9, [24, 60, 57, 88])]
    if reverse:
        rows.reverse()
    objects = detector(rows + [("bottle", .85, [81, 21, 94, 69])],
                       [("gripper_left", .7, [20, 40, 35, 72])])
    first, second, pad = objects
    assert first["class_name"] == "clock" and first["number"] == 1
    assert first["alternatives"] == [dict(model="general", class_name="vase", confidence=.9)]
    assert second["class_name"] == "bottle" and second["number"] == 2
    assert pad["role"] == "pad" and "number" not in pad


@pytest.mark.parametrize("other_head", ["general", "task"])
def test_person_never_becomes_a_numbered_target(detector, other_head):
    box = [15, 13, 80, 90]
    person, cup = ("person", .5, box), ("office_cup", .9, box)
    objects = detector([person, cup]) if other_head == "general" else detector([person], [cup])
    assert objects and all(o["target_valid"] is False and "number" not in o for o in objects)


def tabletop():
    # A front-facing camera. World z increases toward the top of the image.
    intr = dict(height=SHAPE[0], width=SHAPE[1], fx=300, fy=300, cx=60, cy=40,
                model="NONE", coeff=[0.]*5)
    transform = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, .07], [0, 0, 0, 1.]])
    profile = dict(table_plane=[0, 0, 1, 0], tcp_box_m=[[-.5, .5], [0, .5], [0, .5]],
                   pad_axis_tcp=[0, 1, 0], surface_error_m=.003, depth_bias_m=0, mask_erode_px=1)
    depth = np.zeros(SHAPE)
    body, neck = target((24, 50, 90, 100)), target((30, 16, 50, 50), "unknown")
    for obj in (body, neck):
        y, x = np.nonzero(decode_mask(obj, SHAPE))
        depth[y, x] = .296 + .008*(x % 4 >= 2)
    return body, neck, depth, intr, transform, profile


def test_partial_detection_gets_its_neck_and_slices_without_contaminating_cache():
    body, _, depth, intr, transform, profile = tabletop()
    original = copy.deepcopy(body)
    frame, detections = dict(identity=IDENTITY, intrinsics=intr), dict(objects=[body])
    result, = scene.measure_scene(frame, detections, depth, transform, profile)
    assert body == original
    assert result["target_ref"] == body["target_ref"] and result["number"] == 1
    assert result["bbox_xyxy"] == [24, 16, 90, 100] and "mask_png" not in result
    assert result["role"] == "target" and result["support"] > 3000
    assert result["slices"] and all(row["support"] >= 12 for row in result["slices"])
    top = max(result["slices"], key=lambda s: s["z_m"])
    assert top["center_m"][2] == top["z_m"]
    assert top["center_m"][0] < result["center_m"][0] - .008
    assert top["spans_m"][0] < result["sides_m"][0] / 2
    assert json.loads(json.dumps(result, allow_nan=False)) == result
    assert [result] == scene.measure_scene(frame, detections, depth, transform, profile)


@pytest.mark.parametrize("case", ["ambiguous", "other_depth", "no_depth", "detached"])
def test_unconfirmed_fragment_remains_separate(case):
    body, neck, depth, intr, transform, profile = tabletop()
    labels = [body]
    if case == "ambiguous":
        labels.append(target((24, 50, 86, 100), "other"))
    elif case == "other_depth":
        depth[decode_mask(neck, SHAPE)] += .035
    elif case == "no_depth":
        depth[decode_mask(neck, SHAPE)] = np.nan
    else:
        neck = target((30, 16, 50, 42), "unknown")
    initial = copy.deepcopy(labels)
    assert scene.attach_foreground(labels, [neck], depth, intr, transform, profile) == [neck]
    assert labels == initial


def test_person_and_pad_cannot_reenter_tabletop_as_depth_blob():
    person, pad, depth, intr, transform, profile = tabletop()
    person["class_name"] = "person"
    pad.update(class_name="gripper_right", role="pad")
    assert scene.measure_scene(dict(identity=IDENTITY, intrinsics=intr), dict(objects=[person, pad]),
                               depth, transform, profile) == []


def pair(skew, *, second=(500, 410, 320), session="arm", pwm=(33., False)):
    t = 2_000_000_000
    frame = dict(rgb_wall_ns=t, depth_wall_ns=t+skew, driver="arm")
    capture = NS(pose=lambda stamp: ((500, 410, 320), "arm") if stamp == t else (second, session),
                 exposure_pwm=lambda stamp, _: (33., False) if stamp == t else pwm)
    return rgbd_health.feedback_pair(capture, frame, dict(settle_raw=2))


@pytest.mark.parametrize("skew", [-90_000_001, -90_000_000, -42_000_000, 0, 41_000_000, 90_000_000, 90_000_001])
def test_pairing_window_preserves_both_sensor_timestamps(skew):
    assert pair(skew) == (abs(skew) <= 90_000_000)


@pytest.mark.parametrize("change", [
    dict(session="other"), dict(second=None), dict(second=(500, 413, 320)),
    dict(second=(500, np.nan, 320)), dict(pwm=(None, False)), dict(pwm=(30., False)),
])
def test_wider_pair_window_does_not_excuse_motion_or_missing_feedback(change):
    assert not pair(60_000_000, **change)


@pytest.fixture
def observer(monkeypatch):
    names = ("arm_base", "arm_shoulder", "arm_elbow")
    for name, attrs in {
        "rclpy": dict(ok=lambda: True), "sensor_msgs.msg": dict(Image=object),
        "rclpy.qos": dict(qos_profile_sensor_data=None),
        "gemini.nano_bridge": dict(NanoCapture=object, stamp=None),
        "gemini.gemini_registration": dict(FactoryRegistration=None),
        "plugins.control.jetmax_basic_actions.motion.kinematics": dict(JOINT_NAMES=names),
        "plugins.control.jetmax_basic_actions.motion.planner": dict(Planner=None),
        "plugins.control.jetmax_basic_actions.motion": dict(active_cameras=None),
    }.items():
        monkeypatch.setitem(sys.modules, name, NS(**attrs))
    monkeypatch.chdir(ROOT)
    observer = load(ROOT / "vision/jetmax-dual/observe.py", "test_observer")
    cap = observer.Cameras.__new__(observer.Cameras)
    clock = [0.]
    cap.lock = nullcontext()
    cap.lock.wait = lambda _delay: clock.__setitem__(0, clock[0]+2.5)
    observer.time = NS(monotonic=lambda: clock[0], monotonic_ns=lambda: 3_000_000_000)
    cap.latest_joint_state = {name:NS(session_id="arm", phase="idle", write_finished_ns=0, error="")
                              for name in (*names, "gripper")}
    cap.boot = "boot"
    cap.colors = {"camera1": [(4_000_000_000, 3_000_000_000, b"rgb",
                               "gemini305_color_optical_frame", "epoch")]}
    cap.native = [(3_910_000_000, b"depth")]
    return cap


def test_observation_expires_with_older_sensor_and_is_initially_unverified(observer):
    frame, d, _ = observer.synchronized(0, dict(serial="camera", color={}))
    assert frame["rgb_wall_ns"] == 4_000_000_000 and frame["depth_wall_ns"] == 3_910_000_000
    assert frame["captured_ns"] <= 2_910_000_000 and frame["validated_exposure"] is False
    assert d == b"depth"


@pytest.mark.parametrize("case", ["no_depth_frame", "joint_not_ready", "no_fresh_color_pair"])
def test_camera_wait_reason_without_motion_or_subscriptions(observer, capsys, case):
    if case == "no_depth_frame":
        observer.native.clear()
    elif case == "joint_not_ready":
        observer.latest_joint_state["arm_base"].phase = "moving"
    else:
        observer.native = [(3_909_999_999, b"depth")]
    with pytest.raises(TimeoutError):
        observer.synchronized(0, dict(serial="camera", color={}))
    messages = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert messages and all(msg["event"] == "waiting" and msg["reason"] == case for msg in messages)
    assert all(b["waited_s"] - a["waited_s"] >= 5 for a,b in zip(messages,messages[1:]))


@pytest.mark.parametrize("person_first", [False, True])
def test_person_pixels_do_not_reappear_as_unknown_foreground(detector, person_first):
    _, _, depth, intr, transform, profile = tabletop()
    body, whole = [24, 50, 90, 100], [24, 16, 90, 100]
    rows = [("cup", .8, body), ("person", .61, whole)]
    if person_first:
        rows.reverse()
    objects = detector(rows)
    assert scene.measure_scene(dict(identity=IDENTITY, intrinsics=intr), dict(objects=objects),
                               depth, transform, profile) == []


def test_task_duplicate_must_not_expose_part_of_a_person_to_depth_scan(detector):
    _, _, depth, intr, transform, profile = tabletop()
    objects = detector([("person", .5, [24, 16, 90, 100])],
                       [("office_cup", .85, [24, 39, 90, 100])])
    assert scene.measure_scene(dict(identity=IDENTITY, intrinsics=intr), dict(objects=objects),
                               depth, transform, profile) == []


def test_equal_area_duplicates_preserve_older_confidence_rule(detector):
    item, = detector([("vase", .6, [12, 10, 75, 79]), ("bottle", .8, [12, 10, 75, 79])])
    assert item["class_name"] == "bottle"
    assert item["alternatives"][0]["class_name"] == "vase"


def test_unmeasurable_detector_results_stay_unnumbered():
    body, _, depth, intr, transform, profile = tabletop()
    depth[:] = np.nan
    row, = scene.measure_scene(dict(identity=IDENTITY, intrinsics=intr), dict(objects=[body]),
                               depth, transform, profile)
    assert row["role"] == "unmeasured" and row["target_valid"] is False and "number" not in row


def test_motion_during_a_pair_is_not_accepted_even_if_gripper_value_is_repeated():
    # The last-written degree is unchanged, but there was a new write between exposures.
    frame = dict(rgb_wall_ns=10_000_000, depth_wall_ns=80_000_000, driver="arm")
    capture = NS(pose=lambda _t: ([500, 401, 380], "arm"),
                 exposure_pwm=lambda _t, _sess: (33., False),
                 gripper=[(9_000_000, "arm", 33., 5), (20_000_000, "arm", 33., 5),
                          (60_000_000, "arm", 33., 6), (90_000_000, "arm", 33., 6)])
    assert not rgbd_health.feedback_pair(capture, frame, dict(settle_raw=2))


def test_stationary_pair_after_previous_write_remains_usable():
    frame = dict(rgb_wall_ns=10_000_000, depth_wall_ns=80_000_000, driver="arm")
    capture = NS(pose=lambda _t: ([500, 401, 380], "arm"), exposure_pwm=lambda _t, _sess: (33., False),
                 gripper=[(1_000_000, "arm", 32., 1), (9_000_000, "arm", 33., 5),
                          (60_000_000, "arm", 33., 5), (90_000_000, "arm", 33., 5)])
    assert rgbd_health.feedback_pair(capture, frame, dict(settle_raw=2))


def test_two_equal_depth_candidates_cannot_supply_a_unique_pair(observer):
    observer.native = [(3_980_000_000, b"before"), (4_020_000_000, b"after")]
    with pytest.raises(TimeoutError):
        observer.synchronized(0, dict(serial="camera", color={}))


def test_nearest_depth_wins_without_moving_rgb_identity(observer):
    observer.native = [(3_970_000_000, b"before"), (4_020_000_000, b"after")]
    frame, image, _ = observer.synchronized(0, dict(serial="camera", color={}))
    assert image == b"after" and frame["identity"]["frame_id"] == "4000000000"
    assert frame["depth_wall_ns"] == 4_020_000_000
    assert frame["captured_ns"] == 2_980_000_000


@pytest.mark.parametrize("change", ["source", "session", "write", "fault", "moving"])
def test_inference_cannot_outlive_its_joint_and_camera_context(observer, change):
    observer.epochs = {"camera1": "epoch"}
    frame, _, states = observer.synchronized(0, dict(serial="camera", color={}))
    assert observer.current(frame, states)
    arm = observer.latest_joint_state["arm_elbow"]
    if change == "source":
        observer.epochs["camera1"] = "changed"
    elif change == "session":
        arm.session_id = "other"
    elif change == "write":
        arm.write_finished_ns += 1
    elif change == "fault":
        arm.error = "stalled"
    else:
        arm.phase = "moving"
    assert not observer.current(frame, states)


@pytest.mark.parametrize("ms", [100, 10_000, 30_000, 60_000])
def test_reading_retention_is_not_an_execution_grant(monkeypatch, tmp_path, ms):
    from plugins.vision.jetmax_perception import bridge
    profile = dict(vision_mode="gemini_only", max_frame_age_ms=ms)
    reader = bridge.ReadingSource(tmp_path, profile)
    jpeg = b"pair"
    frame = dict(identity=IDENTITY, sha256=hashlib.sha256(jpeg).hexdigest(),
                 jpeg=base64.b64encode(jpeg).decode(), captured_ns=2_000_000_000,
                 boot=reader.boot, origin="nano", validated_exposure=False, driver="arm")
    reply = dict(identity=IDENTITY, sha256=frame["sha256"], objects=[], observation_only=True)
    clock = [frame["captured_ns"] + 1]
    monkeypatch.setattr(bridge, "time", NS(monotonic_ns=lambda: clock[0]))
    bridge.accept(tmp_path, frame, reply)
    world = dict(images={}, received_monotonic_ns={}, snapshot=dict(sources={}, cameras={}))
    clock[0] = frame["captured_ns"] + ms*10**6
    current = reader.merge(world)
    row = current["snapshot"]["fixed_wrist"]["camera1"]
    assert current["images"]["camera1"] == jpeg
    assert row["validated_exposure"] is False and row["motion_ready"] is False
    assert not current["snapshot"]["conditions"]
    clock[0] += 1
    stale = reader.merge(current)
    assert not stale["images"] and not stale["snapshot"]["fixed_wrist"]


@pytest.mark.parametrize("bad", [True, 99, 60_001, 3e4, "30000", None])
def test_invalid_reading_retention_rejected(bad):
    from plugins.vision.jetmax_perception.geometry_contract import frame_age_ms
    assert frame_age_ms({}) == 200
    with pytest.raises(ValueError, match="invalid_max_frame_age_ms"):
        frame_age_ms({"max_frame_age_ms": bad})
