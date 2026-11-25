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


def test_jev_binds_with_installed_provider(tmp_path, monkeypatch):
    import json
    from astrbot_ex.core.decision.backends.jev import HTTPReply, JevBackend, JevConfig

    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    server = build_server("127.0.0.1", 0, 20)

    def transport(body, headers, deadline, cancel, limit):
        assert "multipart/form-data" in headers["Content-Type"]
        assert b"fixture-image-bytes" in body
        choices = dict(shape="single", action="arm_base", mode="absolute",
                       amount="n0", duration="n1", direction="unspecified")
        reply = {"model": "jev-1.13.0",
                 "answers": {key: {"type": "choice", "choice": value} for key, value in choices.items()},
                 "usage": {"input_tokens": 1, "output_tokens": 1}}
        return HTTPReply(200, json.dumps(reply).encode())

    backend = JevBackend(JevConfig(mode="shadow"), transport=transport, secret_provider=lambda: "fixture")
    try:
        for archive in package_plugins(tmp_path / "packages"):
            server.local_plugins.install_zip(archive)
        server.local_plugins.set_enabled("jetmax_joint", True)
        provider = server.decision_service.primitives.provider
        result = backend.bind_primitive("底座到550刻度，耗时400毫秒", [], {"available": True},
                                        b"fixture-image-bytes", provider=provider)
        assert result["image_sent"] and result["state"] == "ready"
        assert provider.execution_params(result) == {"target_raw": 550, "duration_ms": 400}
    finally:
        backend.close()
        server.server_close()
