"""B07 owners consume scoped B03 ports. Registration does not grant motion."""
import asyncio
import logging
import threading
import time

from .navigation import execute_navigation
from .models import ObservationUnavailable
from .search import SearchFrame, run_search


_RECEIPT_TIMEOUT_S = 10
_POLL_S = .025
_LOG = logging.getLogger(__name__)


def port_facts(context, entry, enabled, handles=None):
    adapter = entry["ros_adapter"]
    ports = adapter.get("child_ports",[adapter])
    handles = handles or {}
    states = [handles[p["port_id"]].status() if p.get("port_id") in handles else {} for p in ports]
    matches = all(p and p.get("message_type") == spec.get(spec.get("kind", "") + "_type")
                  and p.get("topic") == spec.get("default_endpoint") for p,spec in zip(states,ports))
    scoped = callable(getattr(context.actions, "request_parent_authorization", None)) and all(
        spec.get("kind") == "action" and spec.get("port_id")
        and callable(getattr((handles or {}).get(spec["port_id"]), "send_controlled_goal", None))
        for spec in ports)
    return dict(contract_matches=matches, configured=all(p.get("enabled",p.get("desired_enabled")) is True for p in states),
                type_available=all(p.get("resource_created") is True for p in states),
                endpoint_created=all(p.get("resource_created") is True for p in states),
                server_visible=all(p.get("server_ready") is True for p in states),
                permitted=matches and scoped and enabled is True, scoped_sdk_ready=scoped)


def send_segment(context, client, command_id, port, segment_id, goal, deadline_ns, *, before_send):
    from astrbot_ex.core.environments.command_contract import ControlledGoalRequest, Deadline
    auth = context.actions.request_parent_authorization(command_id, port)
    deadline = Deadline(min(deadline_ns, auth.expires_monotonic_ns), auth.session_id)
    # Authorization can block. Check the live job and exposure after it returns.
    before_send(auth.expires_monotonic_ns)
    return client.send_controlled_goal(ControlledGoalRequest(auth, segment_id, goal, deadline))


class Job:
    def __init__(self, context, command, access):
        self.context, self.command, self.access = context, command, access
        self.profile, self.observations = access["catalog"].profile, access["observations"]
        self.deadline = time.monotonic_ns()+min(command["lease_ms"],command["params"].get("timeout_ms",command["lease_ms"]))*1_000_000
        self.canceled = threading.Event()
        self.lock = threading.RLock()
        self.inflight = None
        self.next_segment = 0
        self.may_have_moved = False

    def read(self):
        return self.observations.read()

    def check(self):
        if self.canceled.is_set() or time.monotonic_ns() >= self.deadline:
            raise ValueError("canceled" if self.canceled.is_set() else "deadline_exceeded")

    def client(self, port):
        return self.context.ros.action_client(port)

    def segment(self, port, goal, monitor=None, feedback=None, *,
                client=None, preflight=None, deadline_ns=None):
        self.check()
        if client is None:
            client = self.client(port)
        end = min(self.deadline, deadline_ns) if deadline_ns is not None else self.deadline

        def before_send(auth_end):
            self.check()
            if preflight is not None:
                preflight()
            if time.monotonic_ns() >= auth_end:
                raise ValueError("authorization_expired")
            if time.monotonic_ns() >= end:
                raise ValueError("deadline_exceeded")
            self.check()
            self.may_have_moved = True

        with self.lock:
            self.check()
            self.next_segment += 1
            ref = send_segment(self.context, client, self.command["command_id"], port,
                               "segment-" + str(self.next_segment), goal, end, before_send=before_send)
            self.inflight = ref
        receipt_deadline = None
        try:
            while True:
                self.check()
                if monitor:
                    monitor()
                if feedback:
                    update = ref.take_stamped_feedback()
                    if update is not None:
                        feedback(update)
                state = ref.snapshot()
                if state["state"] in ("aborted", "canceled", "expired", "rejected", "unavailable", "unknown"):
                    # Never resubmit: a queue expiry is terminal for this command.
                    raise ValueError("segment_failed")
                until = self.deadline
                if state["state"] == "succeeded":
                    # The EX ledger may commit after the ROS callback. Require
                    # both records; joint positions cannot replace a result.
                    if receipt_deadline is None:
                        receipt_deadline = time.monotonic_ns() + _RECEIPT_TIMEOUT_S * 1_000_000_000
                    until = min(until, receipt_deadline)
                    goal_id = getattr(ref, "goal_id", None)
                    outcome = state.get("durable_outcome")
                    if (not goal_id or state.get("goal_id") != goal_id or state.get("accepted") is not True
                            or state.get("submitted") is not True or state.get("result_status") != 4
                            or outcome not in (None, "", "succeeded")):
                        raise ValueError("segment_receipt_conflict")
                    result = ref.result() if outcome == "succeeded" else None
                    self.check()
                    if time.monotonic_ns() >= receipt_deadline:
                        raise ValueError("segment_receipt_timeout")
                    if result is not None:
                        self.last_segment_goal_id = goal_id
                        return result
                elif receipt_deadline is not None:
                    raise ValueError("segment_receipt_conflict")
                self.canceled.wait(min(_POLL_S, max(0, until - time.monotonic_ns()) / 1e9))
        except BaseException:
            self.cancel()
            raise
        finally:
            with self.lock:
                self.inflight = None

    def velocity(self, twist, *, stop=False):
        raise ValueError("controlled_velocity_unavailable")

    def record_stop(self, stamp):
        self.access["record_stop"](stamp)

    def cancel(self):
        self.canceled.set()
        with self.lock:
            if self.inflight is not None:
                ref = self.inflight
                self.inflight = None
                ref.cancel()

    def execute(self):
        name = self.command["action_id"].split(".")[1]
        params = self.command["params"]
        if self.command["owner"] == "jetmax_navigation":
            return execute_navigation(self,name,params)
        vision = self.access.get("vision")
        if self.profile.get("vision_annotations_ready") is not True or vision is None:
            raise ValueError("vision_annotations_pending")
        self.access["check_handoff"]()
        if hasattr(vision, "execute_fixed_wrist"):
            return vision.execute_fixed_wrist(self, name, params)
        if name == "search":
            parent = self
            class Views:
                async def settle(self, view, *, move):
                    parent.check()
                    # The annotation adapter returns approved raw-joint segments and measured settle time.
                    for port,goal in vision.view_segments(view,params["scan_viewpoints_ref"]) if move else ():
                        parent.segment(port,goal)
                    return vision.measured_settle(parent.deadline,parent.canceled)

                async def capture(self,view,camera,query,stopped):
                    while True:
                        parent.check()
                        try:
                            reading = parent.read()
                            frame = SearchFrame.from_reading(reading,parent.access["execution"],parent.access["step"],
                                      camera_id=camera, match=lambda obj:vision.match(query,obj))
                            if min(frame.received_ns, frame.detection_ns, frame.measured_ns) >= stopped:
                                return frame
                        except ObservationUnavailable as exc:
                            if str(exc) not in {"unpaired_or_missing_rgb", "incomplete_detection_set",
                                                "missing_measured_base_pose"}:
                                raise
                        await asyncio.sleep(.025)

            result=asyncio.run(run_search(self.access["archive"],self.access["scope"],self.access["execution"],
                         self.access["step"],catalog=self.access["catalog"],params=params,group=self.access["group"],
                         owner=Views(),authorize_move=lambda:not self.canceled.is_set()))
            if result["search_outcome"]=="incomplete":
                raise ValueError(result["reason"] or "search_incomplete")
            return dict(search_outcome=result["search_outcome"],verification_sources=["camera","yolo_json","joint_base"])
        if name=="place" and not (params.get("destination_pose") or params.get("destination_region_ref")):
            raise ValueError("missing_destination")
        target = params.get("target_ref")
        segments = vision.approved_segments(name,params,self.read(),self.profile)
        if not segments:
            raise ValueError("no_approved_path")
        for port,goal in segments:
            self.check()
            vision.check_preconditions(name,target,self.read())
            self.segment(port,goal)
        return vision.measured_result(name,params,self.read())


class ActionOwner:
    def __init__(self, context):
        self.context = context
        self.id = context.plugin_id
        self.handles = {}
        if context.config.get("enabled") is True:
            from .registry import Registry
            for entry in Registry.load().freeze().actions.values():
                if entry["owner_plugin"] != self.id:
                    continue
                adapter = entry["ros_adapter"]
                for spec in adapter.get("child_ports", [adapter]):
                    port = spec.get("port_id")
                    if port and spec.get("kind") == "action" and port not in self.handles:
                        self.handles[port] = context.ros.action_client(port)
        self.job = None
        self.thread = None
        self.report = None
        self.lock = threading.RLock()

    def jetmax_port_facts(self, action_id):
        from .registry import Registry
        return self.jetmax_port_facts_for_entry(Registry.load().freeze().actions[action_id])

    def jetmax_port_facts_for_entry(self, entry):
        return port_facts(self.context,entry,self.context.config.get("enabled"),self.handles)

    def evaluate_step(self, binding, reading, physical):
        details = physical.get("details",{})
        checks = {}
        if self.id == "jetmax_navigation":
            checks["chassis_odom_fresh"] = reading.snapshot["chassis"]["chassis_odom_fresh"]
            stamp = details.get("stopped_monotonic_ns")
            checks["observation_after_stop"] = type(stamp) is int and reading.receipts.get("odom",-1) >= stamp
            for name in ("stop_observed","nav_goal_reached","measured_motion_matches"):
                if type(details.get(name)) is bool:
                    checks[name] = details[name]
        return dict(terminal_event_id=physical["event_id"],checks=checks)

    def on_action_command(self, raw):
        from astrbot_ex.core.actions.models import ActionCommand
        cmd=ActionCommand.parse(raw.to_dict() if hasattr(raw,"to_dict") else raw).to_dict()
        if cmd["owner"]!=self.id or cmd["operation"]!="start" or self.context.config.get("enabled") is not True:
            return {"status":"rejected","reason":"owner_disabled_or_mismatch"}
        with self.lock:
            if self.job:
                return {"status":"rejected","reason":"owner_busy"}
            if cmd["action_id"] in {"jetmax_navigation.mecanum_move_relative.v1", "jetmax_navigation.mecanum_move_velocity.v1"}:
                return {"status":"rejected","reason":"controlled_velocity_unavailable"}
            access=self.context.execution_context("jetmax", cmd)
            if self.id=="jetmax_basic_actions" and access.get("vision") is None:
                return {"status":"rejected","reason":"vision_annotations_pending"}
            self.job=Job(self.context,cmd,access)
        return "accepted"

    def on_worker_step(self):
        # Dispatch acknowledges accepted before the owner reports running.
        with self.lock:
            if not self.job or self.thread:
                return
            self.thread=threading.Thread(target=self.run,args=(self.job,),daemon=True)
            self.thread.start()

    def _report(self, job, status, **kwargs):
        cid = job.command["command_id"]
        future = self.context.actions.report(cid, status, **kwargs)
        if status == "running":
            # A pending admission must not outlive cancellation or the lease.
            until = min(job.deadline, time.monotonic_ns() + _RECEIPT_TIMEOUT_S * 1_000_000_000)
            while not future.done():
                job.check()
                remaining = until - time.monotonic_ns()
                if remaining <= 0:
                    raise ValueError("running_receipt_timeout")
                job.canceled.wait(min(_POLL_S, remaining / 1e9))
            job.check()
            if time.monotonic_ns() >= until:
                raise ValueError("running_receipt_timeout")
        receipt = future.result(timeout=_RECEIPT_TIMEOUT_S)
        if getattr(receipt, "command_id", None) != cid or getattr(receipt, "status", None) != status:
            raise ValueError("owner_receipt_mismatch")

    def run(self, job):
        try:
            job.check()
            self._report(job, "running")
            job.check()
            details = job.execute()
            job.check()
            self._report(job, "succeeded", details=details)
        except Exception as exc:
            job.cancel()
            # Unproven physical stop keeps the parent's resources in the ledger.
            vision = job.access.get("vision")
            details = {"cause": str(exc)[:200]}
            if hasattr(vision, "events"):
                details["segments"] = vision.events
            try:
                self._report(job, "unknown", reason_code="owner_interrupted", details=details)
            except Exception as rejected:
                # EX may have already committed a terminal state. Never replay
                # the action or assert a stop when reconciliation is required.
                _LOG.warning("Owner interruption report failed (%s)", type(rejected).__name__)
        finally:
            with self.lock:
                self.job = self.thread = None

    def on_action_cancel(self, command_id, reason):
        with self.lock:
            if self.job and self.job.command["command_id"]==command_id:
                self.job.cancel()
                return True
        return False

    def on_runtime_stop(self, reason="runtime_stop"):
        with self.lock:
            if self.job:
                self.job.cancel()

    def on_unload(self):
        self.on_runtime_stop()
