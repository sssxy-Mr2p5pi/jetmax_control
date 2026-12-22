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
        assert "worldstate" not in manager.records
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


def test_runtime_never_reads_worldstate_when_control_plugin_is_unavailable():
    from types import SimpleNamespace as NS
    from astrbot_ex.jetmax_language.runtime import Runtime
    from plugins.control.jetmax_joint.primitive_provider import JointPrimitiveProvider
    class Registry:
        def get(self, key):
            assert key in {"jetmax_joint", "jetmax_basic_actions"}, key
            return None
    registry = Registry()
    assert Runtime.read_control_observation(NS(registry=registry)) is None
    provider = JointPrimitiveProvider(NS(snapshot=lambda _: []), registry)
    assert provider.context()[2] is None
