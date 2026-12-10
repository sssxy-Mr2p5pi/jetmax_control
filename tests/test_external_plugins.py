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
        assert pipeline.provider.requires_physical_model_route is True
        assert len(pipeline.catalog["actions"]) == 4
        assert pipeline.catalog["profile"]["status"] == "pending"
        assert pipeline.provider.structured_context(require_image=True)[2] is None
        manager.set_enabled("jetmax_joint", False)
        assert service.primitives is None
        manager.set_enabled("jetmax_joint", True)
        assert service.primitives is not pipeline
    finally:
        server.server_close()


def test_joint_owner_rejects_legacy_backend_before_network(tmp_path, monkeypatch):
    from unittest.mock import Mock
    from astrbot_ex.core.decision.backends.jev import JevBackend, JevConfig

    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    server = build_server("127.0.0.1", 0, 20)
    transport = Mock(side_effect=AssertionError("unexpected JEV request"))
    backend = JevBackend(JevConfig(mode="shadow"), transport=transport)
    try:
        for archive in package_plugins(tmp_path / "packages"):
            server.local_plugins.install_zip(archive)
        server.local_plugins.set_enabled("jetmax_joint", True)
        service = server.decision_service
        assert service.primitives.provider.requires_model_binding
        monkeypatch.setattr(service, "backend", backend)
        assert service.instruction_ready() == (False, "primitive_model_required")
        assert not hasattr(backend, "bind_primitive")
        transport.assert_not_called()
    finally:
        backend.close()
        server.server_close()
