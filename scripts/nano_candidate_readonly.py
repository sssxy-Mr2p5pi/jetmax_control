"""Run an isolated EX with only the worldstate subscriber in a fresh directory."""
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import urllib.error
import urllib.request


def active_endpoints():
    from urllib.request import ProxyHandler, build_opener
    url = "http://127.0.0.1:8765/api/v1/ex/plugins/worldstate/ros2"
    try:
        with build_opener(ProxyHandler({})).open(url, timeout=2) as response:
            return select_counts(json.load(response)["ros2"]["endpoints"])
    except (OSError, KeyError, ValueError) as exc:
        return {"error": str(exc)}


def select_counts(endpoints):
    keys = ("id", "port_id", "state", "rx_received", "rx_consumed", "tx_published", "error_count", "reason")
    return [{k:row[k] for k in keys if k in row} | {k:v for k,v in row.get("stats",{}).items() if k in keys}
            for row in endpoints]


def run(root):
    from astrbot_ex.core.api_server import build_server
    import shutil
    data = Path(tempfile.mkdtemp(prefix="candidate-", dir=root))
    os.environ["ASTRBOTEX_DATA_DIR"] = str(data)
    plugin = data / "plugins/perception/worldstate"
    shutil.copytree(root / "worldstate", plugin)
    manifest = json.loads((plugin / "plugin.json").read_text())
    ports = manifest["ros2"]["ports"]
    if any(p["direction"] != "subscribe" for p in ports):
        raise ValueError("unexpected_output_port")
    bindings = json.loads((plugin / "bindings.example.json").read_text())
    config = dict(sensor_origin="real", ros2={"bindings": bindings},
                  pubsub={"publish_enabled": True, "enabled_topics": ["worldstate.snapshot","worldstate.health"]})
    (plugin / "config.json").write_text(json.dumps(config))
    result = dict(existing_before=active_endpoints(), declared_outputs=[], candidate_data=data.name,
                  ros_domain=os.getenv("ROS_DOMAIN_ID","0"), ros_distro=os.getenv("ROS_DISTRO"),
                  subscription_ports=[p["id"] for p in ports], sampled_unix_ns=time.time_ns())
    server = build_server("127.0.0.1", 0, 20)
    try:
        manager = server.environment_manager
        manager.configure_ros2({"node_name": "jetmax_b04_readonly_" + str(os.getpid())})
        manager.select("ros2")
        for _ in range(40):
            if manager.snapshot().get("active_mode") == "ros2":
                break
            time.sleep(.25)
        server.local_plugins.set_enabled("worldstate", True)
        server.controller.start()
        slot = server.controller.runtime.registry.get("worldstate")
        def sample():
            reading = slot.call("capture_observation")
            snap = reading["snapshot"] or {}
            return dict(sampled_monotonic_ns=time.monotonic_ns(),endpoints=select_counts(server.local_plugins.get_ros2("worldstate")["endpoints"]),
                        sources=snap.get("sources",{}), joints=snap.get("joints",{}),
                        cameras={k:{n:v.get(n) for n in ("status","frame_id","source_epoch","raw")}
                                 for k,v in snap.get("cameras",{}).items()},
                        stale_sources=snap.get("stale_sources"), eligible_receipts=reading["received_monotonic_ns"])
        time.sleep(2)
        result["candidate_before"] = sample()
        time.sleep(5)
        result["candidate_after"] = sample()
        result["existing_after"] = active_endpoints()
        result["candidate_port"] = server.server_port
        result["candidate_commands"] = len(server.action_ledger.list_commands().result())
        result["candidate_typesupport"] = sorted({s.split()[-1] for s in Path("/proc/self/maps").read_text().splitlines()
                                                 if "jetmax_joint_interfaces" in s and ".so" in s})
    finally:
        server.server_close()
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    if not os.getenv("JETMAX_CANDIDATE_ROOT"):
        from nano_graph_readonly import driver_environment
        env = {**os.environ, **driver_environment(), "JETMAX_CANDIDATE_ROOT": str(root),
               "ROS_LOG_DIR": str(root / "ros_logs")}
        env["PYTHONPATH"] = str(root / "ex") + os.pathsep + env.get("PYTHONPATH","")
        os.execve("/usr/bin/python3", ["/usr/bin/python3", __file__], env)
    run(root)
