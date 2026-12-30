"""Authenticated loopback checks for the Control extension. No ROS runtime or device."""
import json
from http.client import HTTPConnection
from threading import Thread
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from astrbot_ex.core.api_server import build_server
from plugins.control.jetmax_basic_actions.permissions import PATH, RESOURCES
from scripts.package_plugins import package_plugins

OWNER = "jetmax_basic_actions"
OLD_PATH = "/api/v1/ex/jetmax/joints"


@pytest.fixture
def management(tmp_path, monkeypatch):
    monkeypatch.setenv("ASTRBOTEX_DATA_DIR", str(tmp_path / "instance"))
    with build_server("127.0.0.1", 0, 20) as server:
        thread = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        thread.start()
        cookie = None

        def request(path=PATH, data=None, *, auth=True, status=200):
            nonlocal cookie
            headers = {"Content-Type": "application/json"}
            if auth and cookie:
                headers["Cookie"] = cookie
            client = HTTPConnection("127.0.0.1", server.server_port, timeout=5)
            try:
                body = None if data is None else json.dumps(data)
                client.request("GET" if data is None else "POST", path, body, headers)
                response = client.getresponse()
                raw = response.read().decode()
                assert response.status == status, (path, response.status, raw)
                if path == "/api/auth/setup":
                    cookie = response.getheader("Set-Cookie").split(";", 1)[0]
                return json.loads(raw) if response.headers.get_content_type() == "application/json" else raw
            finally:
                client.close()

        try:
            request("/api/auth/setup", dict(username="local-test", password="OfflineTest42",
                                            confirm_password="OfflineTest42"))
            archives = {item.stem: item for item in package_plugins(tmp_path / "packages")}
            server.local_plugins.install_zip(archives[OWNER], category="control")
            request(status=404)
            # Only the management owner loads. Instance config and the ROS runtime stay off.
            server.local_plugins.set_enabled(OWNER, True)
            yield server, request, archives["jetmax_joint"]
        finally:
            server.shutdown()
            thread.join(3)
            registry = server.controller.runtime.registry
            if registry.get(OWNER):
                registry.unregister(OWNER)


def test_management_requires_authentication_and_rejects_the_old_route(management):
    _, request, _ = management
    assert PATH == "/api/v1/ex/extensions/jetmax/joints"
    page = request(f"/api/v1/ex/plugins/{OWNER}/dashboard")
    assert PATH in page and OLD_PATH not in page
    state = request()
    assert state["ok"] and not state["installed"]
    assert set(state["joints"]) == {"arm_base", "arm_shoulder", "arm_elbow", "gripper"}
    assert all(row["allowed"] is False for row in state["joints"].values())
    revoke = dict(joint="gripper", allowed=False, revision=state["revision"])
    for body in (None, revoke):
        request(data=body, auth=False, status=401)
        request(OLD_PATH, body, status=404)
    assert request() == state
    assert request(data=dict(revoke, allowed=True), status=409)["error"] == "plugin_inactive"
    assert request(data=dict(revoke, allowed=1), status=409)["error"] == "invalid_joint_setting"
    assert request(data=revoke)["revision"] != state["revision"]
    assert request(data=revoke, status=409)["error"] == "joint_revision_conflict"


@pytest.fixture
def joints(management, monkeypatch):
    server, request, archive = management
    server.local_plugins.install_zip(archive, category="control")
    # Leave the hardware plugin disabled; expose only simulated health to permissions.
    health = {"gripper": {"reason": ""}, "arm_elbow": {"reason": ""}, "arm_base": {"reason": "stale"}}
    slot = SimpleNamespace(enabled=True, runtime_started=True,
                           plugin=SimpleNamespace(joint_availability=lambda: health))
    registry = server.controller.runtime.registry
    lookup = registry.get
    monkeypatch.setattr(registry, "get", lambda name: slot if name == "jetmax_joint" else lookup(name))
    dispatcher = server.action_dispatcher
    lock = dispatcher.lock_resource
    affected = {}

    def lock_resource(resource):
        live = lock(resource)
        assert not live  # This fixture never starts a real action.
        return affected.get(resource, [])

    monkeypatch.setattr(dispatcher, "lock_resource", lock_resource)
    monkeypatch.setattr(dispatcher, "cancel", Mock())
    return server, request, slot, affected


def test_only_the_selected_axis_changes_and_revocation_survives_driver_loss(joints):
    server, request, slot, affected = joints
    dispatcher = server.action_dispatcher
    state = request()
    assert state["installed"] and RESOURCES <= dispatcher.locked_resources
    grant = dict(joint="gripper", allowed=True, revision=state["revision"])
    assert request(data=dict(grant, joint="arm_base"), status=409)["error"] == "stale"
    state = request(data=grant)
    assert {name for name, row in state["joints"].items() if row["allowed"]} == {"gripper"}
    assert dispatcher.locked_resources & RESOURCES == RESOURCES - {"jetmax.gripper"}
    dispatcher.cancel.assert_not_called()
    affected["jetmax.gripper"] = [("grip", "binding")]
    affected["jetmax.arm_elbow"] = [("other", "binding")]
    slot.runtime_started = False
    state = request(data=dict(grant, allowed=False, revision=state["revision"]))
    assert not state["joints"]["gripper"]["allowed"]
    assert RESOURCES <= dispatcher.locked_resources
    dispatcher.cancel.assert_called_once_with("grip", "binding", "joint_permission_revoked")
    affected.clear()


def test_disable_cancels_once_and_new_session_starts_locked(joints):
    server, request, _, affected = joints
    dispatcher = server.action_dispatcher
    adapter = server.control_extensions.require("jetmax")
    for name in ("gripper", "arm_elbow"):
        state = request(data=dict(joint=name, allowed=True, revision=request()["revision"]))
        affected["jetmax." + name] = [("shared", "binding")]
    stale = dict(joint="gripper", allowed=True, revision=state["revision"])
    server.local_plugins.set_enabled(OWNER, False)
    assert adapter.closed and adapter.permissions.closed
    dispatcher.cancel.assert_called_once_with("shared", "binding", "control_plugin_disabled")
    affected.clear()
    request(status=404)
    request(data=stale, status=404)
    with pytest.raises(ValueError, match="plugin_disabled"):
        adapter.permissions.change(server, stale)
    server.local_plugins.set_enabled(OWNER, True)
    fresh = request()
    assert fresh["revision"] != state["revision"]
    assert all(not row["allowed"] for row in fresh["joints"].values())
    assert request(data=stale, status=409)["error"] == "joint_revision_conflict"
    replacement = server.control_extensions.require("jetmax")
    assert replacement is not adapter
    server.control_extensions.close()
    assert replacement.closed and replacement.permissions.closed
    request(status=404)
    request(data=stale, status=404)
    dispatcher.cancel.assert_called_once()
