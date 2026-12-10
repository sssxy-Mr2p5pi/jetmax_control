"""Read the two control directories over loopback using the checked-out EX and A.E.B."""
import argparse
import asyncio
import json
import os
import socket
import subprocess
import tempfile
from pathlib import Path

from astrbot_ex.core import api_server
from astrbot_plugin_astrbotex_interaction import control_channel
from astrbot_plugin_astrbotex_interaction.action_catalog import RegisteredActionCatalog
from astrbot_plugin_astrbotex_interaction.jetmax_client import JetMaxClient, JetMaxError, RequestJournal, validate_request
from tests.test_text_actions import install_legacy_plugin


def head(module):
    return subprocess.check_output(
        ["git", "-C", str(Path(module.__file__).parent), "rev-parse", "HEAD"], text=True
    ).strip()


async def capture(root):
    ex_data = root / "ex"
    os.environ["ASTRBOTEX_DATA_DIR"] = str(ex_data)
    server = api_server.build_server("127.0.0.1", 0, 20)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    channel = control_channel.ControlChannel(peer_id="audit-ex", robot_id="audit-robot", port=port)
    journal = RequestJournal(root / "requests.sqlite3")
    client = JetMaxClient(channel, peer_id=channel.peer_id, robot_id=channel.robot_id,
                          route_ref="audit-route", journal=journal, enabled=True)
    try:
        await channel.start()
        server.connections.create({
            "id": "audit-control", "name": "Read-only main audit", "type": "zmq_client",
            "enabled": True, "config": {"endpoint": channel.endpoint, "identity": channel.peer_id,
            "protocol_profile": "astrbotex", "channel": "control", "upper_robot_id": channel.robot_id,
            "upper_route_refs": ["audit-route"]},
        })
        async with asyncio.timeout(5):
            while channel.peer not in channel.online_peers():
                await asyncio.sleep(.02)
        ordinary = await channel.capabilities(channel.peer)
        before = await channel.capabilities(channel.peer, include_registered_actions=True)
        # The versioned EX suite's fixture registers a Topic action. This probe only reads it.
        install_legacy_plugin(server, ex_data)
        after = await channel.capabilities(channel.peer, include_registered_actions=True)
        directory = RegisteredActionCatalog(root / "aeb")
        change = directory.reconcile(after["registered_actions"], directory.revision())
        errors = {}
        try:
            await client.refresh()
        except JetMaxError as exc:
            errors["jetmax.catalog.get"] = exc.code
        for method, body in [
            ("jetmax.skill.get", {"skill_ref": "search", "catalog_version": "audit-catalog"}),
            ("jetmax.execution.get", {"execution_ref": "audit-execution"}),
        ]:
            try:
                await client._wire(method, body, caller_ref="audit", request_id="read-" + method)
            except JetMaxError as exc:
                errors[method] = exc.code
        try:
            validate_request("jetmax.execution.get", {"execution_ref": "audit-execution", "search_step_ref": "s1"})
            field_status = "accepted"
        except JetMaxError as exc:
            field_status = exc.code
        return {
            "ex_main": head(api_server), "aeb_main": head(control_channel),
            "transport": "TCP loopback, ZeroMQ ROUTER/DEALER",
            "methods_sent": ["upper.capabilities.get", "jetmax.catalog.get", "jetmax.skill.get", "jetmax.execution.get"],
            "hardware_commands_sent": 0,
            "registered_actions_in_default_reply": "registered_actions" in ordinary,
            "registered_before_fixture": before["registered_actions"],
            "registered_after_fixture": after["registered_actions"],
            "aeb_reconcile": change, "aeb_stored_action_ids": [row.action_id for row in directory.records()],
            "jetmax_read_errors": errors, "jetmax_client_ready": client.status()["ready"],
            "aeb_validation_of_search_step_ref": field_status,
        }
    finally:
        await client.close()
        journal.close()
        await channel.close()
        server.server_close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as root:
        result = asyncio.run(capture(Path(root)))
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False))
