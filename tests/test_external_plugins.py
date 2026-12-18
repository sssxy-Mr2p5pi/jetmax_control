from astrbot_ex.core.api_server import build_server
from scripts.package_plugins import package_plugins


def test_optional_primitive_provider(tmp_path, monkeypatch):
    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    server = build_server("127.0.0.1", 0, 20)
    try:
        service = server.decision_service
        manager = server.local_plugins
        assert service.primitives is None
        for archive in package_plugins(tmp_path / "packages"):
            manager.install_zip(archive)
        assert service.primitives is None
        manager.set_enabled("worldstate", True)
        manager.set_enabled("jetmax_joint", True)
        pipeline = service.primitives
        assert len(pipeline.catalog["actions"]) == 4
        assert pipeline.catalog["profile"]["status"] == "pending"
        assert pipeline.provider.context()[2] is None
        manager.set_enabled("jetmax_joint", False)
        assert service.primitives is None
        manager.set_enabled("jetmax_joint", True)
        assert service.primitives is not pipeline
    finally:
        server.server_close()


def test_main_structured_binding_with_installed_provider(tmp_path, monkeypatch):
    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    server = build_server("127.0.0.1", 0, 20)
    try:
        for archive in package_plugins(tmp_path / "packages"):
            server.local_plugins.install_zip(archive)
        server.local_plugins.set_enabled("jetmax_joint", True)
        provider = server.decision_service.primitives.provider
        bound = provider.bind_structured(dict(action_id="jetmax_joint.arm_base.move_raw.v1",
            joint="arm_base", params=dict(mode="absolute", target_raw=550, duration_ms=400)))
        assert bound["state"] == "ready"
        assert provider.execution_params(bound) == {"target_raw":550, "duration_ms":400}
    finally:
        server.server_close()


def test_worldstate_zip_uses_the_host_clock_and_exposes_read_only_outputs(tmp_path, monkeypatch):
    import time

    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    server = build_server("127.0.0.1", 0, 20)
    manager = server.local_plugins
    registry = manager.registry
    try:
        assert "worldstate" not in manager.records
        engine = server.worldstate
        assert engine.config()["views"] == []
        package = next(p for p in package_plugins(tmp_path / "packages") if p.name == "worldstate.zip")
        manager.install_zip(package)
        assert registry.get("worldstate") is None
        manager.set_enabled("worldstate", True)
        slot = registry.get("worldstate")
        assert set(slot.metadata["worldstate"]["outputs"]) == {
            "camera1", "camera2", "camera1_annotated", "camera2_annotated"}
        slot.plugin.context.config["pubsub"] = {
            "publish_enabled": True, "enabled_topics": ["worldstate.health"]}
        registry.start_runtime()
        try:
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                msg = engine.bus.get_latest("worldstate.health")
                if msg and msg.seq >= 2:
                    break
                time.sleep(.01)
            assert msg and msg.seq >= 2
            assert 0 < msg.payload["heartbeat_monotonic_ns"] <= engine.bus.worldstate_heartbeat_ns
            assert server.worldstate is engine
            assert engine.config()["views"] == []
            assert not msg.payload["sources"]["camera"]["received_monotonic_ns"]
            # No new EX tick means no synthetic health publication.
            engine.stop.set()
            engine.worker.join(1)
            time.sleep(.06)
            seq = engine.bus.get_latest("worldstate.health").seq
            time.sleep(.22)
            assert engine.bus.get_latest("worldstate.health").seq == seq
        finally:
            registry.stop_runtime("offline test")
    finally:
        server.server_close()
