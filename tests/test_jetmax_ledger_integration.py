"""Real action ledger/dispatcher/Actor with fake JetMax transport and clock."""
from __future__ import annotations

import copy
import json
import tempfile
import time
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from astrbot_ex.core.actions.dispatcher import ActionDispatcher
from astrbot_ex.core.actions.ledger import ActionLedger, OwnerBinding
from astrbot_ex.core.actions.plugin_api import PluginActionAPI
from plugins.control.jetmax_joint.jetmax_joint import ACTION_IDS, JOINTS, JetMaxJointPlugin
from astrbot_ex.core.plugin_actor import PluginActor


class Inbox:
    def __init__(self):
        self.items = deque()

    def get_nowait(self):
        return self.items.popleft() if self.items else None


class Operation:
    def __init__(self, goal_id):
        self.data = {"goal_id": goal_id, "state": "accepted", "accepted": True,
                     "submitted": True, "result_status": None}
        self.body = None
        self.cancels = 0

    def snapshot(self):
        return dict(self.data, durable_outcome="succeeded" if self.data.get("result_status")==4 else None)

    def result(self):
        return self.body

    def cancel(self):
        self.cancels += 1
        if self.data["state"] == "queued":
            self.data.update(state="canceled", accepted=False, reason="canceled_before_submission")


class Client:
    def __init__(self, joint):
        self.joint, self.calls = joint, []
        self.op = None
        self.queued = False

    def new_goal(self):
        return SimpleNamespace()

    def send_controlled_goal(self, request):
        assert request.parent_authorization.port_id == self.joint + "_move"
        goal = request.goal
        self.calls.append(copy.deepcopy(vars(goal)))
        self.op = Operation(self.joint + "-" + str(len(self.calls)))
        if self.queued:
            self.op.data.update(state="queued", accepted=None, submitted=False)
        return self.op


class StopClient:
    def __init__(self, action):
        self.action, self.calls = action, 0

    def new_request(self):
        return SimpleNamespace()

    def call(self, request):
        self.calls += 1
        reply = SimpleNamespace(goal_id=self.action.op.data["goal_id"])
        return SimpleNamespace(result=lambda: reply)


class Transport:
    def __init__(self):
        self.actions = {joint: Client(joint) for joint in JOINTS}
        self.stops = {joint: StopClient(self.actions[joint]) for joint in JOINTS}
        self.inboxes = {joint: Inbox() for joint in JOINTS}

    def action_client(self, name):
        return self.actions[name.removesuffix("_move")]

    def service_client(self, name):
        return self.stops[name.removesuffix("_stop")]

    def subscribe(self, name):
        return self.inboxes[name.removesuffix("_state")]


def manifest():
    path = Path(__file__).resolve().parents[1] / "plugins/control/jetmax_joint/plugin.json"
    data = json.loads(path.read_text())
    # Use the shipping actions, projected like LocalPluginManager for dispatch.
    return {key: data[key] for key in ("id", "action_api_version", "actions",
                                      "observation_sources", "observation_guide", "provides") if key in data}


class JetMaxLedgerIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.clock = SimpleNamespace(monotonic_ns=lambda: self.now)
        self.now = time.monotonic_ns()
        self.clock_patch = patch("plugins.control.jetmax_joint.jetmax_joint.time", self.clock)
        self.clock_patch.start()
        self.binding = OwnerBinding("jetmax_joint", 1)
        self.ledger = ActionLedger(Path(self.tmp.name) / "actions.sqlite")
        self.dispatcher = ActionDispatcher(self.ledger)
        self.transport = Transport()
        api = PluginActionAPI()
        api._bind(self.binding, self.dispatcher.report)
        self.plugin = JetMaxJointPlugin(SimpleNamespace(
            config={"joint_control": {"enabled": True, "backend": "fake", "load": "unloaded",
                                      "limits": {joint: ([0, 89] if joint == "gripper" else [0, 1000])
                                                 for joint in JOINTS}}},
            ros=self.transport, actions=SimpleNamespace(report=api.report,
                request_parent_authorization=lambda cid, port: SimpleNamespace(
                    port_id=port, session_id="session", expires_monotonic_ns=self.now+10_000_000_000))))
        self.actor = PluginActor(self.plugin)
        self.actor.start()
        self.addCleanup(self.close)
        self.dispatcher.register_owner(self.binding, self.actor, manifest())
        self.params = {ACTION_IDS[j]: ({"mode": "absolute", "target_deg": 75} if j == "gripper"
                                      else {"target_raw": 510, "duration_ms": 100}) for j in JOINTS}
        self.dispatcher.set_gate(True)
        self.dispatcher.update_context(ex_session="session", goal_id="goal", goal_revision=1,
                                       task_id="task", allowed_actions=list(ACTION_IDS.values()),
                                       bound_params=self.params, runtime_state="ready", catalog_revision=1,
                                       config_revision=1, environment_revision=1, ttl_ms=30000, observations={})
        for joint in JOINTS:
            self.feed(joint)
        self.tick()

    def close(self):
        try:
            self.dispatcher.close()
        finally:
            try:
                self.actor.stop(3)
            finally:
                self.ledger.close()
                self.clock_patch.stop()
                self.tmp.cleanup()

    def raw(self, joint, **changes):
        op = self.transport.actions[joint].op
        result = {"joint": joint, "session_id": "a" * 32, "backend": "fake", "phase": "idle", "goal_id": op.data["goal_id"] if op else "",
                  "control_enabled": True, "motion_configured": True, "feedback_valid": joint != "gripper",
                  "position_raw": 510, "receipt_age_ms": 0.0, "query_duration_ms": 8.0,
                  "sensor_timestamp_available": False, "command_written": op is not None,
                  "target_raw": 510, "target_deg": 75, "last_written_deg": 75,
                  "measured_angle_valid": False, "measured_angle_deg": float("nan"),
                  "stop_state": "idle", "physical_stop_confirmed": False, "error": "",
                  "received_at": {"sec": self.now // 1_000_000_000, "nanosec": self.now % 1_000_000_000}}
        result.update(changes)
        return result

    def feed(self, joint, **changes):
        self.transport.inboxes[joint].items.append(SimpleNamespace(
            message=self.raw(joint, **changes), received_monotonic_ns=self.now,
            generation=1, binding_generation=1, source_id="publisher-" + joint))

    def tick(self):
        self.actor.call("on_worker_step", timeout=3)

    def wait_status(self, cid, status):
        limit = time.monotonic() + 3
        while time.monotonic() < limit:
            row = self.ledger.get(cid).result(3)
            if row and row.status == status:
                return row
            time.sleep(.002)
        self.fail(f"{cid}: expected {status}, got {row}; {self.plugin.status()}")

    def start(self, joint, cid, *, wait_running=True):
        raw = {"schema_version": 1, "command_id": cid, "ex_session": "session", "goal_id": "goal",
               "goal_revision": 1, "decision_id": "decision", "owner": "jetmax_joint", "plugin_generation": 1,
               "action_id": ACTION_IDS[joint], "operation": "start", "params": self.params[ACTION_IDS[joint]],
               "lease_ms": 10000}
        self.dispatcher.start(raw).result(3)
        self.wait_status(cid, "accepted")
        self.tick()
        if wait_running:
            self.wait_status(cid, "running")
        return self.transport.actions[joint].op

    def test_arm_success_is_committed_before_entry_removed_and_not_replayed(self):
        op = self.start("arm_base", "base")
        op.data.update(state="finished", result_status=4)
        op.body = SimpleNamespace(outcome="target_observed", final_state=self.raw("arm_base"))
        self.feed("arm_base")
        self.tick()
        row = self.wait_status("base", "succeeded")
        self.assertEqual(row.held_resources, ())
        # The SQLite commit can be visible before the dispatcher Future settles.
        # The plugin must retain ownership until that Future has completed.
        entry = self.plugin.active.get("arm_base")
        if entry is not None:
            entry.report_future.result(timeout=2)
        self.tick()
        self.assertNotIn("arm_base", self.plugin.active)
        self.assertEqual(self.plugin.history[-1]["status"], "succeeded")
        self.tick()
        self.assertEqual(len(self.transport.actions["arm_base"].calls), 1)

    def test_transport_unknown_retains_resource_and_blocks_all_new_actions(self):
        op = self.start("arm_base", "base")
        op.data["state"] = "unknown"
        self.tick()
        row = self.wait_status("base", "unknown")
        self.plugin.active["arm_base"].report_future.result(3)
        self.assertEqual(row.held_resources, ("jetmax.arm_base",))
        self.assertTrue(self.dispatcher.blocked)
        with self.assertRaises(RuntimeError):
            self.start("arm_elbow", "blocked-elbow")
        self.assertIsNone(self.ledger.get("blocked-elbow").result(3))
        self.tick()
        self.assertIn("arm_base", self.plugin.active)
        self.assertEqual(len(self.transport.actions["arm_base"].calls), 1)

    def test_cancel_before_native_submission_has_zero_write_proof(self):
        self.transport.actions["arm_base"].queued = True
        op = self.start("arm_base", "base", wait_running=False)
        self.dispatcher.cancel("base", self.binding).result(3)
        self.actor.call("status")
        self.assertEqual(op.data["state"], "canceled")
        self.tick()
        row = self.wait_status("base", "canceled")
        self.assertEqual(row.held_resources, ())
        self.assertIsNotNone(self.ledger.stop_proof("base", self.binding).result(3))
        self.assertEqual(self.transport.stops["arm_base"].calls, 0)

    def test_pwm_success_is_command_evidence_and_unknown_is_never_replayed(self):
        op = self.start("gripper", "gripper")
        op.data.update(state="succeeded", result_status=4)
        op.body = SimpleNamespace(outcome="command_written", final_state=self.raw("gripper"))
        self.feed("gripper")
        self.tick()
        result = self.wait_status("gripper", "succeeded")
        observed = result.details["observation"]
        self.assertEqual(observed["last_written_deg"]["state"], "command")
        self.assertEqual(observed["actual_opening_mm"]["state"], "unsupported")
        if "gripper" in self.plugin.active:
            self.plugin.active["gripper"].report_future.result(2)
        self.tick()
        self.assertNotIn("gripper", self.plugin.active)
        uncertain = self.start("gripper", "gripper-unknown")
        uncertain.data["state"] = "unknown"
        self.tick()
        result = self.wait_status("gripper-unknown", "unknown")
        self.assertEqual(result.held_resources, ("jetmax.gripper",))
        uncertain.data.update(state="succeeded", result_status=4)
        uncertain.body = SimpleNamespace(outcome="command_written", final_state=self.raw("gripper"))
        self.feed("gripper")
        self.tick()
        self.assertEqual(self.ledger.get("gripper-unknown").result(3).status, "unknown")
        self.assertEqual(len(self.transport.actions["gripper"].calls), 2)
        self.assertIn("gripper", self.plugin.active)

    def test_cancel_of_one_joint_leaves_parallel_joint_and_scope_intact(self):
        self.start("arm_base", "base")
        shoulder = self.start("arm_shoulder", "shoulder")
        self.dispatcher.cancel("base", self.binding).result(3)
        self.actor.call("status")  # wait for the high-priority cancel callback
        self.feed("arm_base", stop_state="stop_written_unconfirmed")
        self.feed("arm_shoulder")
        self.tick()
        for _ in range(30):
            self.now += 100_000_000
            self.feed("arm_base", stop_state="stop_written_unconfirmed")
            self.feed("arm_shoulder")
            self.tick()
        row = self.wait_status("base", "canceled")
        self.assertEqual(row.held_resources, ())
        self.assertEqual(row.details["stop_evidence"]["scope"],
                         {"load": "unloaded", "window_ms": 3000, "range_raw": 5})
        if "arm_base" in self.plugin.active:
            self.plugin.active["arm_base"].report_future.result(2)
        self.tick()
        self.assertNotIn("arm_base", self.plugin.active)
        self.assertIn("arm_shoulder", self.plugin.active)
        self.assertEqual(shoulder.cancels, 0)
        self.assertEqual(self.ledger.get("shoulder").result(3).held_resources, ("jetmax.arm_shoulder",))
        self.assertEqual(self.transport.stops["arm_shoulder"].calls, 0)

    def test_late_scoped_cancel_cannot_rename_timeout_or_remove_review_fence(self):
        self.start("arm_base", "base")
        self.dispatcher.cancel("base", self.binding).result(3)
        self.actor.call("status")
        # The real dispatcher persists a timeout while transport stop is still pending.
        self.dispatcher._enqueue(lambda: self.dispatcher._persist("base", "timed_out", "test_timeout"),
                                 priority=True).result(3)
        self.feed("arm_base", stop_state="stop_written_unconfirmed")
        self.tick()
        for _ in range(30):
            self.now += 100_000_000
            self.feed("arm_base", stop_state="stop_written_unconfirmed")
            self.tick()
        entry = self.plugin.active["arm_base"]
        self.assertIsNotNone(entry.report_future)
        entry.report_future.result(3)
        self.tick()
        self.assertEqual(self.ledger.get("base").result(3).status, "timed_out")
        self.assertEqual(self.plugin.active["arm_base"].terminal, "timed_out")
        self.assertFalse(self.plugin.history)
        self.assertTrue(self.dispatcher.blocked)
        self.assertIsNotNone(self.plugin.pending_stop_proof("base"))


if __name__ == "__main__":
    unittest.main()
