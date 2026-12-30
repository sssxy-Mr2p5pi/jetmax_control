"""Exercise the EX plugin loader, packaged contracts and read-only bindings offline."""
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace
from zipfile import ZipFile

import pytest

from astrbot_ex.core.event_bus import EventBus
from astrbot_ex.core.local_plugins import LocalPluginManager
from astrbot_ex.core.plugin_registry import PluginRegistry
from astrbot_ex.core.topic_bus import TopicBus
from plugins.control.jetmax_basic_actions.language.registry import Registry
from scripts.package_plugins import PLUGINS, package_plugins, runtime_files

ROOT = Path(__file__).resolve().parents[1]


def test_install_disabled_packages_and_verify_deployed_action_catalog(tmp_path):
    manager = LocalPluginManager(plugins_root=tmp_path / "plugins", state_path=tmp_path / "state.json",
                                 registry=PluginRegistry(), event_bus=EventBus(), topic_bus=TopicBus())
    archives = list(package_plugins(tmp_path / "packages"))
    assert len(archives) == 6
    for folder, archive in zip(PLUGINS, archives, strict=True):
        with ZipFile(archive) as z:
            assert {"plugin.json", "main.py"} <= set(z.namelist())
            assert all(not name.startswith(("tests/", "models/", "commissioning/", "test_"))
                       and Path(name).name != "config.json" for name in z.namelist())
        manager.install_zip(archive, category=folder.split("/")[0])
        record = manager.records[archive.stem]
        assert not record.enabled and record.plugin is None
        assert record.root == tmp_path / "plugins" / folder
    for resource in ("vision/jetmax_perception/detector.json",
                     "vision/jetmax_perception/ULTRALYTICS_LICENSE.txt",
                     "control/jetmax_joint/controlled.py",
                     "control/jetmax_basic_actions/language/live.py",
                     "control/jetmax_basic_actions/motion/planner.py"):
        assert (tmp_path / "plugins" / resource).is_file()
    control = tmp_path / "plugins/control"
    resources = control / "jetmax_basic_actions/resources"
    declared = [control / ref.stem / "plugin.json" for ref in sorted((resources / "manifests").glob("*.json"))]
    catalog = Registry.load(resources, manifests=declared).freeze()
    for action in ("grasp", "place"):
        assert catalog.actions[f"jetmax_basic_actions.{action}.v1"]["manifest_verified"]
    unresolved = {name: row["manifest_reason"] for name, row in catalog.actions.items()
                  if not row["manifest_verified"]}
    assert unresolved == {"jetmax_navigation.dock_station.v1": "b07_docking_interface_unresolved"}


def test_legacy_path_produces_identical_archives_and_protects_existing_files(tmp_path):
    legacy = run_path(str(ROOT / "vision/jetmax-dual/scripts/package_plugins.py"))
    old = {p.name: p.read_bytes() for p in legacy["package_plugins"](tmp_path / "old")}
    new = {p.name: p.read_bytes() for p in package_plugins(tmp_path / "new")}
    assert new == old
    with pytest.raises(FileExistsError):
        list(package_plugins(tmp_path / "new"))


def test_legacy_binding_and_symlinks_are_never_packaged(tmp_path):
    (tmp_path / "structured.py").write_text("# retired")
    (tmp_path / "main.py").write_text("# entry")
    assert list(runtime_files(tmp_path)) == [tmp_path / "main.py"]
    (tmp_path / "alias.py").symlink_to("main.py")
    with pytest.raises(ValueError, match="symlink"):
        list(runtime_files(tmp_path))


def test_preflight_does_not_write_a_partial_build_for_a_late_conflict(tmp_path):
    last = tmp_path / (Path(PLUGINS[-1]).name + ".zip")
    last.write_bytes(b"prior package")
    with pytest.raises(FileExistsError):
        list(package_plugins(tmp_path))
    assert list(tmp_path.iterdir()) == [last]
    assert last.read_bytes() == b"prior package"


def test_joint_provider_offline_and_relative_motion_requires_fresh_observation():
    from plugins.control.jetmax_joint.primitive_provider import JointPrimitiveProvider
    provider = JointPrimitiveProvider(SimpleNamespace(snapshot=lambda names: []), {})
    assert len(provider.catalog["actions"]) == 4
    assert provider.context()[2] is None
    explicit = provider.bind_structured(dict(action_id="jetmax_joint.arm_base.move_raw.v1",
        joint="arm_base", params=dict(mode="absolute", target_raw=550, duration_ms=400)))
    assert provider.execution_params(explicit) == {"target_raw": 550, "duration_ms": 400}
    with pytest.raises(ValueError, match="current_joint_position_unavailable"):
        provider.execution_params(dict(joint="arm_base", params=dict(mode="relative", delta_raw=5, duration_ms=400)))


def test_real_driver_template_has_no_authorized_range():
    import yaml
    config = ROOT / "ros2_ws/src/jetmax_joint_nodes/config"
    template = yaml.safe_load((config / "real.yaml").read_text())
    assert template["profile_kind"] == "real"
    assert all(axis["limits"] is None for axis in template["joints"].values())
    fixed = yaml.safe_load((config / "fixed_wrist.yaml").read_text())
    assert fixed["joints"]["gripper"]["limits"] == [10, 83]


def test_installed_packages_match_the_pinned_device_interfaces(tmp_path, monkeypatch):
    import json
    names = {"jetmax_joint", "jetmax_basic_actions", "jetmax_navigation", "jetmax_perception",
             "jetmax_verifier", "worldstate"}
    assert {Path(path).name for path in PLUGINS} == names
    from astrbot_ex.core.api_server import build_server

    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    with build_server("127.0.0.1", 0, 20) as server:
        manager = server.local_plugins
        archives = list(package_plugins(tmp_path / "packages"))
        for folder, archive in zip(PLUGINS, archives, strict=True):
            with ZipFile(archive) as bundle:
                assert json.loads(bundle.read("plugin.json"))["enabled_default"] is False
                assert not any(Path(file).name.endswith((".pt", ".onnx", ".engine", ".pem", ".key", ".db"))
                               for file in bundle.namelist())
            manager.install_zip(archive, category=folder.split("/")[0])
        control = manager.plugins_root / "control"
        for owner in ("jetmax_basic_actions", "jetmax_joint", "jetmax_navigation"):
            manifest = control / "jetmax_basic_actions/resources/manifests" / (owner + ".json")
            assert json.loads(manifest.read_bytes()) == json.loads((control / owner / "plugin.json").read_bytes())
        for archive in archives:
            manager.set_enabled(archive.stem, True)
            assert manager.records[archive.stem].enabled
        for archive in reversed(archives):
            manager.set_enabled(archive.stem, False)
            manager.uninstall(archive.stem)
        assert not manager.records


def test_vision_example_is_opt_in_and_bare_config_is_local(monkeypatch):
    import json
    from plugins.vision.jetmax_perception import main
    cfg = json.loads((ROOT / "plugins/vision/jetmax_perception/config.example.json").read_text())
    assert cfg["pubsub"]["publish_enabled"] is False
    assert cfg["ros2"]["bindings"]["image"]["enabled"] is False
    calls = []
    client = SimpleNamespace(start=lambda: calls.append("start"), stop=lambda: calls.append("stop"))
    monkeypatch.setattr(main, "InferenceClient", lambda *args: calls.append(args) or client)
    ctx = SimpleNamespace(config={}, ros=SimpleNamespace(subscribe=lambda _: SimpleNamespace(close=lambda: None)))
    plugin = main.Plugin(ctx)
    plugin.on_load()
    plugin.on_runtime_start()
    plugin.on_unload()
    assert calls == [("python3", "cpu"), "start", "stop"]
    ctx.config["source_mode"] = "onboard"
    plugin.on_load()
    plugin.on_runtime_start()
    assert plugin.client is None and plugin.image is None
