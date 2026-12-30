"""Offline RGB-D projection and ONNX configuration with synthetic data only."""
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest


ROOT = Path(__file__).resolve().parents[1]
DUAL = ROOT / "vision/jetmax-dual"
PLUGIN = ROOT / "plugins/vision/jetmax_perception"


@pytest.fixture
def registration(monkeypatch):
    # Reproduce the import path of observe.py without an SDK, ROS or a camera.
    monkeypatch.syspath_prepend(str(DUAL))
    for name in ("pyorbbecsdk", "rclpy", "geometry", "capture_rgbd", "source"):
        monkeypatch.setitem(sys.modules, name, None)
    spec = importlib.util.spec_from_file_location(
        "jetmax_gemini_registration", DUAL / "gemini/gemini_registration.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def camera(model="BROWN_CONRADY"):
    return dict(width=4, height=3, fx=4., fy=3., cx=1.5, cy=1., model=model, coeff=[0.] * 8)


def image():
    return np.array([[0, 40, 130, 65535], [600, 450, 750, 400], [1, 13, 987, 236]], np.uint16)


@pytest.mark.parametrize("model", ["NONE", "BROWN_CONRADY", "BROWN_CONRADY_K6"])
def test_identity_registration_and_depth_units(registration, model):
    lens = camera(model)
    register = registration.FactoryRegistration()
    for scale in (1., .25):
        raw = image()
        expected = (raw.astype(float) * scale / 1000).astype(np.float32)
        expected[0, [0, 3]] = np.nan
        result = register(raw, scale, lens, lens, np.eye(3), [0]*3)
        assert result.dtype == np.float32
        np.testing.assert_array_equal(result, expected)
        assert register.cached == (model != "NONE")
        np.testing.assert_array_equal(raw, image())


def test_z_buffer_retains_only_front_surface(registration):
    lens = camera()
    target = dict(lens, width=1, height=1, cx=0., cy=0., fx=.1, fy=.1)
    register = registration.FactoryRegistration()
    for raw in (image(), image() + np.uint16(3)):
        result = register(raw, 1., lens, target, np.eye(3).ravel(), [0]*3)
        valid = raw[(raw != 0) & (raw != 65535)]
        np.testing.assert_array_equal(result, np.array([[valid.min()/1000]], np.float32))


def test_translation_in_mm_does_not_reuse_unit_ray_map(registration):
    lens = camera()
    register = registration.FactoryRegistration()
    raw = np.zeros((3, 4), np.uint16)
    raw[1, 1] = 400
    for offset, index in ((100, 2), (-100, 0)):
        out = register(raw, 1., lens, lens, np.eye(3), [offset, 0, 0])
        assert not register.cached and np.isfinite(out).sum() == 1
        assert out[1, index] == pytest.approx(.4)
    out = register(raw, 1., lens, lens, np.eye(3), [0, 0, -500])
    assert np.isnan(out).all()


def test_changed_intrinsics_invalidate_cached_mapping(registration):
    lens, target = camera(), camera()
    register = registration.FactoryRegistration()
    register(image(), 1., lens, target, np.eye(3), [0]*3)
    assert register.cached
    target["cx"] += 1.
    out = register(image(), 1., lens, target, np.eye(3), [0]*3)
    assert np.isnan(out[:, 0]).all()
    assert out[1, 1] == pytest.approx(.6)


@pytest.mark.parametrize("scale", [None, 0., -1., np.nan, np.inf])
def test_invalid_depth_scale_rejected_even_when_cached(registration, scale):
    lens = camera()
    register = registration.FactoryRegistration()
    register(image(), 1., lens, lens, np.eye(3), [0]*3)
    with pytest.raises(ValueError, match="missing depth scale"):
        register(image(), scale, lens, lens, np.eye(3), [0]*3)


@pytest.mark.parametrize("bad", ["rotation", "translation", "model", "fx", "coeff", "dimensions", "dtype"])
def test_invalid_projection_inputs_are_rejected(registration, bad):
    source, target = camera(), camera()
    raw, rotation, offset = image(), np.eye(3), [0., 0., 0.]
    if bad == "rotation":
        rotation[0, 0] = -1.
    elif bad == "translation":
        offset[2] = np.nan
    elif bad == "model":
        target["model"] = "UNKNOWN"
    elif bad == "fx":
        source["fx"] = 0
    elif bad == "coeff":
        target["coeff"][-1] = np.inf
    elif bad == "dimensions":
        raw = raw[:, :-1]
    else:
        raw = raw.astype(np.float32)
    with pytest.raises(ValueError):
        registration.FactoryRegistration()(raw, 1., source, target, rotation, offset)


def test_nonzero_distortion_and_boundary_rounding_match_reference(registration):
    lens = camera("BROWN_CONRADY_K6")
    lens["coeff"] = [.04, -.01, .001, -.002, 0., .003, 0., .001]
    target = dict(lens, cx=lens["cx"]+.5)
    register = registration.FactoryRegistration()
    for raw in (image(), image()[:, ::-1]):
        args = (raw, 1., lens, target, np.eye(3), [0]*3)
        np.testing.assert_array_equal(register(*args), registration.factory_align(*args))


def test_cpu_heads_use_their_own_config_and_validate_model_digests(monkeypatch, tmp_path):
    config = json.loads((DUAL / "deploy/fixed_wrist/workstation.json").read_text())
    plugin = json.loads((PLUGIN / "detector.json").read_text())
    for name, threshold in (("general", .18), ("task", .25)):
        assert config[name] == dict(plugin[name], conf=threshold)
        assert config[name]["iou"] == .45 and config[name]["imgsz"] == 416

    from plugins.vision.jetmax_perception import fixed_wrist

    labels = sorted(fixed_wrist.TASK_LABELS | fixed_wrist.PAD_LABELS)
    monkeypatch.setitem(sys.modules, "onnxruntime", SimpleNamespace())
    monkeypatch.setitem(sys.modules, "ultralytics", None)
    monkeypatch.setattr(sys, "path", list(sys.path))
    spec = importlib.util.spec_from_file_location("test_cpu_heads", DUAL / "fast_heads.py")
    heads = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(heads)
    (tmp_path / "onnx").mkdir()
    (tmp_path / "deploy/fixed_wrist").mkdir(parents=True)
    (tmp_path / "deploy/fixed_wrist/workstation.json").write_text(json.dumps(config))
    manifest = {k: dict(names=labels, source=config[k]["sha256"]) for k in ("general", "task")}
    (tmp_path / "onnx/models.json").write_text(json.dumps(manifest))
    expected = {config[k]["file"]: entry["source"] for k, entry in manifest.items()}
    monkeypatch.setattr(heads, "here", tmp_path)
    def source_digest(path):
        assert path.parent == PLUGIN / "models"
        return expected[path.name]

    monkeypatch.setattr(heads, "sha", source_digest)
    monkeypatch.setattr(heads, "Head", lambda *args: None)
    profile = dict(max_frame_age_ms=1000, model_hashes={k: v["source"] for k, v in manifest.items()})
    detector = heads.FastDetector(profile, 192, 1)
    assert [spec["conf"] for _, _, _, spec in detector.heads] == [.18, .25]
    profile["model_hashes"]["task"] = "0" * 64
    with pytest.raises(RuntimeError, match="task source digest"):
        heads.FastDetector(profile, 192, 1)
    manifest["task"]["names"] = labels[:-1] + ["other"]
    (tmp_path / "onnx/models.json").write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="task labels"):
        heads.FastDetector(profile, 192, 1)
