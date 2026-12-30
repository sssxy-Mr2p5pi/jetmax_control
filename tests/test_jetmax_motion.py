"""No ROS, hardware, network or production calibration. Synthetic observations and receipts only."""
from copy import deepcopy
import math
from threading import Event, RLock
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from plugins.control.jetmax_basic_actions import adapter
from plugins.control.jetmax_basic_actions.language.owners import Job
from plugins.control.jetmax_basic_actions.language.models import ObservationUnavailable
from plugins.control.jetmax_basic_actions.motion import frame_age_ms, segment_age_ms, digest
from plugins.control.jetmax_basic_actions.motion import onboard
from plugins.control.jetmax_basic_actions.motion.control import FixedWrist
from plugins.control.jetmax_basic_actions.motion.planner import Planner
from plugins.control.jetmax_basic_actions.motion.segment import SegmentObservations
from plugins.vision.jetmax_perception.geometry_contract import frame_age_ms as perception_age


def wrist(**kwargs):
    p = dict(vision_mode="auto", target_geometry="rgbd", max_frame_age_ms=30_000,
             settle_raw=5, model_hashes={"general": "synthetic"}, duration_ms=1300,
             axis_tolerance_raw=[4, 4, 4], pad_overlap_margin_m=.012,
             driver_limits=dict(arm_base=[50, 950], arm_shoulder=[100, 900], arm_elbow=[100, 900]))
    p.update(kwargs)
    return p


def frame(p, index=1, camera="camera1", age_ms=2):
    return dict(identity=dict(camera_id=camera, stream_id="rgb", source_epoch="stream", frame_id=str(index)),
                driver="test", validated_exposure=True, models=deepcopy(p["model_hashes"]),
                profile_hash=digest(p), captured_ns=time.monotonic_ns() - age_ms * 1_000_000,
                raw=[510, 550, 490], exposure_pwm_deg=10, objects=[])


def world(*frames):
    return NS(session="s", generation=1, snapshot=dict(fixed_wrist={r["identity"]["camera_id"]: r for r in frames}))


@pytest.mark.parametrize("budget", [100, 200, 30_000, 60_000])
def test_long_candidate_age_preserves_short_send_bound(budget):
    p = wrist(max_frame_age_ms=budget)
    owner = FixedWrist(dict(fixed_wrist=p), None, {})
    assert frame_age_ms(p) == perception_age(p) == budget
    assert segment_age_ms(p) == min(budget, 5000)
    assert owner.max_age_ns == segment_age_ms(p) * 1_000_000
    assert 0 < owner.frame_age_ns < owner.max_age_ns


@pytest.mark.parametrize("budget", [True, 1, 99, 60_001, 200., "30000", None])
def test_bad_budget_rejected_by_both_layers(budget):
    for parse in (frame_age_ms, perception_age):
        with pytest.raises(ValueError):
            parse(wrist(max_frame_age_ms=budget))


@pytest.mark.parametrize("segment", [0, 5001, True, "5000"])
def test_invalid_pin_limit_never_defaults_up(segment):
    with pytest.raises(ValueError):
        segment_age_ms(wrist(segment_frame_max_age_ms=segment))


def observations(p, readings):
    return SegmentObservations(NS(read=Mock(side_effect=readings)), readings[0], Mock(), p)


def test_previous_frame_can_be_consumed_once_during_port_load():
    p = wrist()
    a, b = frame(p, 1, age_ms=100), frame(p, 2)
    obs = observations(p, [world(a), world(b), world(b)])
    obs.read()
    obs.read()
    obs.pin("arm_base_move", [a])
    obs.record.assert_called_once_with("arm_base_move", a["captured_ns"])
    obs.read()
    for used in (a, b):
        with pytest.raises(ValueError, match="segment_frame_changed"):
            obs.pin("arm_base_move", [used])


@pytest.mark.parametrize("mutate", [
    lambda x: x.update(raw=[510, 550, 491]),
    lambda x: x.update(exposure_pwm_deg=11),
    lambda x: x.update(driver="other"),
    lambda x: x.update(validated_exposure=1),
    lambda x: x.update(preview_evidence=True),
    lambda x: x.update(observation_only=True),
    lambda x: x.update(profile_hash="edited"),
    lambda x: x.update(models={}),
    lambda x: x.update(captured_ns=time.monotonic_ns() + 10**9),
    lambda x: x.update(captured_ns=time.monotonic_ns() - 6 * 10**9),
    lambda x: x["identity"].update(stream_id="changed"),
    lambda x: x["identity"].update(source_epoch="changed"),
    lambda x: x["identity"].update(frame_id="1"),
])
def test_invalid_or_changed_sample_revokes_previous_pin(mutate):
    p = wrist()
    a, b = frame(p, 1, age_ms=100), frame(p, 2)
    mutate(b)
    obs = observations(p, [world(a), world(b)])
    obs.read()
    obs.read()
    with pytest.raises(ValueError, match="segment_frame_changed"):
        obs.pin("arm_base_move", [a])
    obs.record.assert_not_called()


def test_source_error_or_mutated_frame_cannot_retain_evidence():
    p = wrist()
    row = frame(p)
    old = deepcopy(row)
    obs = observations(p, [world(row), ObservationUnavailable("source_stale:camera")])
    obs.read()
    row["captured_ns"] += 1
    with pytest.raises(ValueError, match="segment_frame_changed"):
        obs.pin("arm_base_move", [row])
    with pytest.raises(ObservationUnavailable):
        obs.read()
    with pytest.raises(ValueError, match="segment_frame_changed"):
        obs.pin("arm_base_move", [old])
    obs.record.assert_not_called()


def test_both_camera_stamps_and_skew_are_enforced():
    p = wrist(vision_mode="dual_camera", max_camera_skew_ms=50)
    frames = [frame(p, age_ms=300), frame(p, camera="camera2")]
    obs = observations(p, [world(*frames)])
    obs.read()
    with pytest.raises(ValueError):
        obs.pin("arm_base_move", frames)
    owner = FixedWrist(dict(fixed_wrist=p), world(*frames), {})
    job = Mock()
    frames[1]["captured_ns"] += 10**9
    with pytest.raises(ValueError, match="stale_frame"):
        owner.send(job, "descend", "arm_base_move", {}, frames)
    job.client.assert_not_called()


def test_port_creation_does_not_extend_pin_or_pressure_deadline(monkeypatch):
    p = wrist()
    f = frame(p)
    owner = FixedWrist(dict(fixed_wrist=p), world(f), {})
    now = [f["captured_ns"] + 1_000_000]
    monkeypatch.setattr(time, "monotonic_ns", lambda: now[0])
    job = Mock()

    def client(port):
        now[0] += 6_000_000_000
        return NS(new_goal=NS)

    job.client.side_effect = client
    for pressure, error in ((False, "stale_frame"), (True, "pressure_deadline")):
        row = frame(p)
        if pressure:
            owner.pressure_end = now[0] + 1_000_000
        with pytest.raises(ValueError, match=error):
            owner.send(job, "lift", "arm_elbow_move", dict(target_raw=500), [row])
        job.observations.pin.assert_not_called()
        job.segment.assert_not_called()


@pytest.mark.parametrize("patch,reason", [
    (dict(write_started_ns=None), "write_evidence_missing"),
    (dict(write_started_ns=True), "write_evidence_missing"),
    (dict(write_finished_ns=0), "write_evidence_missing"),
    (dict(command_written=1), "write_evidence_missing"),
    (dict(goal_id="unrelated"), "identity_changed"),
    (dict(session_id="different"), "identity_changed"),
    (dict(recovered_from_joint_feedback=True), "write_evidence_missing"),
    (dict(outcome="target_observed"), "driver_outcome_unconfirmed"),
    (dict(last_written_deg=31), "pwm_write_unconfirmed"),
    ({}, None),
])
def test_no_inferred_receipts_or_replay(patch, reason):
    p = wrist()
    row = frame(p)
    owner = FixedWrist(dict(fixed_wrist=p), world(row), {})
    owner.driver = "test"
    owner.sample = Mock(return_value="finished")
    final = dict(write_started_ns=1, write_finished_ns=2, command_written=True, goal_id="one",
                 session_id="test", last_written_deg=32)
    final.update(patch)
    result = dict(outcome=final.pop("outcome", "command_written"), final_state=final,
                  recovered_from_joint_feedback=final.pop("recovered_from_joint_feedback", False))
    job = Mock(last_segment_goal_id="one")
    job.segment.return_value = result
    job.client.return_value.new_goal.side_effect = NS

    def close():
        return owner.send(job, "close", "gripper_move", {"target_deg": 32}, [row])

    if reason:
        with pytest.raises(ValueError, match=reason):
            close()
        owner.sample.assert_not_called()
    else:
        assert close() == "finished"
    job.segment.assert_called_once()
    job.observations.pin.assert_called_once()


@pytest.mark.parametrize("key,value", [
    ("ms_per_raw", {"gripper": 50}), ("ms_per_raw", {"arm_elbow": 1.5}),
    ("ms_per_raw_raise", {"arm_elbow": True}), ("ms_per_raw_raise", {"arm_elbow": 0}),
    ("duration_ms", 30001), ("retract_limit_margin_raw", -1), ("base_ms_per_raw", 0),
    ("grasp_depth_into_m", -.01), ("grasp_slice_reach_m", float("nan")),
    ("withdraw_after_place", 1), ("retract_m", float("inf")),
])
def test_profile_options_are_strict(key, value):
    with pytest.raises(ValueError, match=key if key != "withdraw_after_place" else "withdraw_policy"):
        Planner(wrist(mode="observe", **{key: value}))


def test_raising_elbow_is_slowed_without_extending_driver_bound():
    p = wrist(ms_per_raw={"arm_elbow": 50, "arm_shoulder": 30}, ms_per_raw_raise={"arm_elbow": 200})
    assert onboard.move_duration(p, "arm_elbow", 550, 500) == 10000
    assert onboard.move_duration(p, "arm_elbow", 500, 550) == 2500
    assert onboard.move_duration(p, "arm_base", 300, 400) == 2000
    assert onboard.move_duration(p, "arm_shoulder", 400, 500, 4000) == 4000
    with pytest.raises(ValueError, match="duration_ms"):
        onboard.move_duration(p, "arm_elbow", 650, 490)


def test_only_a_rejected_geometric_precheck_can_replan():
    p = wrist()
    point = np.array([.2, 0., .1])
    planner = Mock(p=p)
    planner.checked.return_value = point
    planner.check_segment.side_effect = [ValueError("tcp_outside_surveyed_workspace"), None]
    route = [("arm_shoulder_move", dict(target_raw=530))]
    planner.route.return_value = route
    owner = NS(p=p, planner=planner, send=Mock(return_value=({}, None, [500, 530, 500])))
    sample = ({}, None, [500, 500, 500])
    legs = [("pick", point, route)]
    onboard.travel(owner, None, sample, legs)
    planner.route.assert_called_once_with(sample[2], point)
    owner.send.assert_called_once()
    planner.reset_mock()
    owner.send.reset_mock()
    planner.check_segment.side_effect = None
    owner.send.side_effect = ValueError("segment_failed")
    with pytest.raises(ValueError, match="segment_failed"):
        onboard.travel(owner, None, sample, legs)
    owner.send.assert_called_once()
    planner.route.assert_not_called()
    planner.check_segment.side_effect = ValueError("link_clearance")
    with pytest.raises(ValueError, match="link_clearance"):
        onboard.travel(owner, None, sample, legs)
    planner.route.assert_called_once()
    assert owner.send.call_count == 1


def test_grasp_point_follows_local_slice_without_mutating_the_measurement():
    p = wrist(grasp_depth_into_m=.007, tool_above_tcp_m=.044, clearance_margin_m=.022)
    item = dict(center_m=np.array([.20, 0, .06]), height_m=.12, projected_width_m=.066,
                sides_m=[.064, .062], yaw_rad=-math.pi/2,
                slices=[dict(center_m=[.19, -.01, .06]), dict(center_m=[.205, .004, .098])])
    assert onboard.grasp_point(item, p) == pytest.approx([.212, .004, .098])
    assert item["center_m"] == pytest.approx([.2, 0, .06])
    item["slices"][-1]["center_m"][0] = .9
    with pytest.raises(ValueError, match="outside_footprint"):
        onboard.grasp_point(item, p)


def test_occlusion_never_hides_contact_failure_or_two_distinct_targets():
    expected = dict(projected_width_m=.066, height_m=.12, color="pink", target_ref={"object_id":"can"})
    point = np.array([.20, 0., .08])
    item = dict(center_m=[.2, .021, .04], role="target", height_m=.03, projected_width_m=.03,
                color="red", target_ref={"object_id":"near-view"})
    scene = dict(objects=[item])
    with pytest.raises(ValueError, match="empty_or_ambiguous"):
        onboard.below(scene, point, .012)
    assert onboard.below(scene, point, .012, expected, width_tolerance=.04) is item
    scene["objects"].append(dict(item, center_m=[.2, -.021, .04]))
    with pytest.raises(ValueError, match="empty_or_ambiguous"):
        onboard.below(scene, point, .012, expected, width_tolerance=.04)
    scene["objects"][-1] = dict(item, pad_contact=False)
    with pytest.raises(ValueError, match="visible_pad_gap"):
        onboard.below(scene, point, .012, expected, width_tolerance=.04)


def test_find_anchor_measures_again_after_losing_sight(monkeypatch):
    p = wrist(raw_at_zero=[520]*3, raw_per_rad=[250]*3)
    obj = dict(class_name="tv", color="white", role="target", center_m=[.3, .095, .02], target_valid=True)
    base = dict(objects=[obj])
    spec = dict(classes=["tv"], colors=["white"])
    start = base, None, [520, 500, 500]
    planner = Mock()
    turns = []
    hint = {}
    monkeypatch.setattr(onboard, "_anchor_hint", hint)
    monkeypatch.setattr(onboard, "_save_anchor_hints", Mock())

    def turn(job, phase, port, goal, rows):
        turns.append(phase)
        if phase == "survey_back":
            return base, None, [520, 500, 500]
        return dict(objects=[]), None, [goal["target_raw"], 500, 500]

    owner = NS(planner=planner, send=turn)
    _, result = onboard.find_anchor(owner, None, start, spec, p)
    assert turns == ["survey_center", "survey_back"]
    assert hint["tv;white"] == result["survey_base_raw"] == 520
    assert planner.check_segment.call_count == 2

    owner.send = Mock(side_effect=[(dict(objects=[]), None, [597, 500, 500]), ValueError("segment_failed")])
    with pytest.raises(ValueError, match="segment_failed"):
        onboard.find_anchor(owner, None, start, spec, p)
    assert owner.send.call_count == 2


def test_retract_near_limit_must_not_fall_back_to_an_unraised_turn():
    p = wrist()
    planner = Mock(p=p)
    planner.tcp.return_value = np.array([.2, 0, .05])
    planner.route.return_value = [("arm_shoulder_move", {"target_raw": 105})]
    tail = [("survey_fold", [.18, .01, .11])]
    assert onboard.with_retract(planner, [510, 160, 490], tail, .04) is None
    assert planner.route.call_count == 8
    planner.route.return_value = [("arm_shoulder_move", {"target_raw": 160})]
    route = onboard.with_retract(planner, [510, 180, 490], tail, .04)
    assert [leg[0] for leg in route] == ["retract", "survey_fold"]


def binding(monkeypatch, capture, on_wait=None):
    catalog = NS(profile={}, versions=1)
    decision = NS(mode="execute", backend=NS(epoch=1))
    readiness = {"permitted": True, "blocked_reasons": []}
    projection = {"execution_gate": True, "actions": [{"action_id": "grasp", "readiness": readiness}]}
    runtime = NS(decision=decision, catalog=Mock(return_value=catalog), observations=None,
                 project=Mock(return_value=projection), start=Mock(side_effect=lambda *args: args[-1]()))
    inst = adapter.ExecutionAdapter.__new__(adapter.ExecutionAdapter)
    inst.runtime = runtime
    inst.lock, inst.closed, inst.active = RLock(), False, {"exec": None}
    inst.shutdown, inst.update = Event(), Mock()

    def wait(duration):
        assert 0 < duration <= .25
        if on_wait:
            on_wait(inst)
        return False

    monkeypatch.setattr(inst.shutdown, "wait", wait)
    monkeypatch.setattr(adapter.JetMaxStep, "capture", capture)
    return inst, lambda: inst.bind("exec", catalog, {"ex_session": "mock"}, "抓取前方易拉罐", "step", "C")


def bound_step():
    return NS(epoch=1, bind=Mock(return_value=dict(state="bound", action_id="grasp")), binder_recheck=Mock())


def test_wait_for_input_before_single_submit(monkeypatch):
    wait = NS(bind=Mock(return_value=dict(state="wait_observation", reason="camera_frame_stale")))
    good = bound_step()
    get = Mock(side_effect=[ObservationUnavailable("source_stale:camera"), wait, good])
    inst, run = binding(monkeypatch, get)
    run()
    inst.runtime.start.assert_called_once()
    good.binder_recheck.assert_called_once()
    inst.update.assert_called_with("exec", "submitted")


@pytest.mark.parametrize("change", [
    lambda a: setattr(a.runtime.decision.backend, "epoch", 2),
    lambda a: setattr(a.runtime.decision, "mode", "observe"),
    lambda a: setattr(a.runtime.catalog, "return_value", NS(versions=2)),
    lambda a: a.runtime.project.return_value.update(execution_gate=False),
    lambda a: a.active.pop("exec"),
])
def test_wait_stops_on_cancel_mode_epoch_catalog_or_authorization_change(monkeypatch, change):
    capture = Mock(side_effect=[ObservationUnavailable("source_stale:camera"), bound_step()])
    inst, run = binding(monkeypatch, capture, on_wait=change)
    run()
    capture.assert_called_once()
    inst.runtime.start.assert_not_called()


def test_no_wait_or_submit_when_ambiguous_or_blocked(monkeypatch):
    wait = NS(bind=Mock(return_value=dict(state="wait_observation", reason="target_moved_or_ambiguous")))
    capture = Mock(return_value=wait)
    inst, run = binding(monkeypatch, capture)
    run()
    capture.assert_called_once()
    inst.runtime.start.assert_not_called()
    inst, run = binding(monkeypatch, Mock(return_value=bound_step()))
    inst.runtime.project.return_value["actions"][0]["readiness"]["blocked_reasons"] = ["resource_locked:arm"]
    run()
    inst.runtime.start.assert_not_called()


def test_timeout_is_bounded_and_an_uncertain_submission_is_never_repeated(monkeypatch):
    now = [0.]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    capture = Mock(side_effect=ObservationUnavailable("dual_observation_missing"))
    inst, run = binding(monkeypatch, capture, on_wait=lambda _: now.__setitem__(0, 25.01))
    run()
    capture.assert_called_once()
    inst.runtime.start.assert_not_called()
    inst.update.assert_called_with("exec", "wait_observation", reason="binding_observation_timeout")
    inst, run = binding(monkeypatch, Mock(return_value=bound_step()))
    inst.runtime.start.side_effect = TimeoutError("unknown_receipt")
    run()
    inst.runtime.start.assert_called_once()
    inst.update.assert_called_with("exec", "recovery_review", reason="unknown_receipt")


@pytest.mark.parametrize("visible", [False, True])
@pytest.mark.parametrize("disappears", [False, True])
def test_single_grasp_never_searches_for_an_unrequested_destination(monkeypatch, visible, disappears):
    p = wrist(release_deg=10, max_pwm_close_deg=83, preview_clearance_m=.01,
              pressure_timeout_s=4., lift_m=.016, hold_s=0.)
    p["driver_limits"]["gripper"] = [10, 83]
    obj = dict(target_ref={"object_id": "can"}, role="target", center_m=[.2, 0., .06],
               projected_width_m=.06, pad_contact=True)
    anchor = dict(role="target", target_ref={"object_id": "screen"}, center_m=[.31, .1, .025], class_name="tv", color="white")
    profile = dict(place={"regions": {"unrequested": {"anchor": {
        "kind": "object_front", "classes": ["tv"], "colors": ["white"]}}}})
    base = frame(p)
    base["objects"] = [obj, anchor] if visible else [obj]
    planner = Mock(p=p)
    planner.command_width.return_value = 100
    planner.close_angle.return_value = 40
    planner.checked.return_value = np.array(obj["center_m"])
    planner.route.return_value = []
    near = deepcopy(base)
    near["objects"][0]["pad_contact"] = False  # Still open before close.
    if disappears:
        near["objects"].pop(0)
    sample = (near, None, base["raw"])
    owner = NS(planner=planner, p=p, profile=profile, initial=world(base), cameras=["camera1"],
               handoffs={}, events=[], last_pwm=10, sample=Mock(return_value=sample),
               send=Mock(return_value=(base, None, base["raw"])))
    sweep = Mock(side_effect=AssertionError("unexpected movement for a future destination"))
    monkeypatch.setattr(onboard, "find_anchor", sweep)
    monkeypatch.setattr(onboard, "travel", lambda owner, job, sample, route: sample)
    job = Mock(access={"scope": ["test"]})
    if disappears:
        with pytest.raises(ValueError, match="pickup_empty_or_ambiguous"):
            onboard.execute(owner, job, "grasp", {"target_ref": obj["target_ref"]})
        owner.send.assert_not_called()
        sweep.assert_not_called()
        return
    result = onboard.execute(owner, job, "grasp", {"target_ref": obj["target_ref"]})
    sweep.assert_not_called()
    owner.send.assert_called_once()
    assert owner.send.call_args.args[1] == "close"
    assert result["grasp_verified"] is False
    ticket, = owner.handoffs.values()
    assert ticket["pressure_end"] == owner.pressure_end > time.monotonic_ns()
    assert set(result["anchor_regions"]) == ({"unrequested"} if visible else set())


def test_ambiguous_anchor_is_not_a_destination():
    target = dict(role="target", center_m=[.18, .04, .04], class_name="box", color="black")
    rows = [target, dict(target, center_m=[.19, -.04, .04], projected_width_m=.2)]
    assert onboard.anchor_row(dict(objects=rows), {"box"}, {"black"}) is None


def test_queued_segment_and_registry_use_the_same_declared_limits():
    from pathlib import Path
    import json
    root = Path(onboard.__file__).parents[1]
    deployed, fallback = (json.loads(path.read_bytes()) for path in
                          (root / "plugin.json", root / "resources/manifests/jetmax_basic_actions.json"))
    assert deployed["ros2"] == fallback["ros2"]
    assert deployed["observation_sources"] == fallback["observation_sources"]
    assert deployed["observation_sources"]["fixed_wrist_targets"]["max_age_ms"] == 90000
    assert {port["queue"]["max_age_ms"] for port in deployed["ros2"]["ports"]} == {2000}
    assert all(port["controlled"]["enabled"] for port in deployed["ros2"]["ports"])


@pytest.mark.parametrize("fault", ["cancel", "pressure", "observation", "lease", "authorization"])
def test_no_send_when_authorization_outlives_a_guard(monkeypatch, fault):
    now = [1_000_000_000]
    monkeypatch.setattr(time, "monotonic_ns", lambda: now[0])
    p = wrist()
    row = frame(p)
    owner = FixedWrist(dict(fixed_wrist=p), world(row), {})
    owner.pressure_end = now[0] + (10_000_000 if fault == "pressure" else 9_000_000_000)
    client = NS(new_goal=NS, send_controlled_goal=Mock(side_effect=AssertionError("late goal sent")))
    context = NS(ros=NS(action_client=Mock(return_value=client)), actions=NS())
    job = Job(context, dict(command_id="test", lease_ms=12_000, params={}),
              dict(catalog=NS(profile={}), observations=Mock()))
    def issue(*args):
        now[0] += {"lease": 13_000, "observation": 5500}.get(fault, 20) * 1_000_000
        if fault == "cancel":
            job.canceled.set()
        return NS(session_id="test", expires_monotonic_ns=now[0] + (0 if fault == "authorization" else 10**9))
    context.actions.request_parent_authorization = issue
    reason = dict(cancel="canceled", pressure="pressure_deadline", observation="stale_frame",
                  lease="deadline_exceeded", authorization="authorization_expired")[fault]
    with pytest.raises(ValueError, match=reason):
        owner.send(job, "lift", "arm_elbow_move", dict(target_raw=530), [row])
    client.send_controlled_goal.assert_not_called()
    assert job.inflight is None and not job.may_have_moved


def test_held_load_caps_deadline_and_uses_the_prepared_client():
    p = wrist()
    row = frame(p)
    owner = FixedWrist(dict(fixed_wrist=p), world(row), {})
    owner.pressure_end = time.monotonic_ns() + 2_000_000_000
    client = NS(new_goal=NS, send_controlled_goal=Mock(side_effect=ValueError("synthetic_disconnect")))
    context = NS(ros=NS(action_client=Mock(return_value=client)),
                 actions=NS(request_parent_authorization=lambda *_: NS(
                     expires_monotonic_ns=time.monotonic_ns()+10**10, session_id="s")))
    job = Job(context, dict(command_id="t", lease_ms=12_000, params={}),
              dict(catalog=NS(profile={}), observations=Mock()))
    with pytest.raises(ValueError, match="synthetic_disconnect"):
        owner.send(job, "lift", "arm_elbow_move", dict(target_raw=530), [row])
    context.ros.action_client.assert_called_once()
    client.send_controlled_goal.assert_called_once()
    assert client.send_controlled_goal.call_args.args[0].deadline.monotonic_ns == owner.pressure_end
    assert job.may_have_moved


@pytest.mark.parametrize("fault", ["two", "depth", "unmeasured", "unconfirmed_support",
                                    "expired", "missing", "changed", "occluded"])
def test_handoff_never_overrides_conflicting_live_anchor_or_renews_pressure(monkeypatch, fault):
    p = wrist(release_deg=40, pressure_timeout_s=30)
    spec = dict(kind="object_front", classes=["laptop"], colors=["black"])
    profile = dict(fixed_wrist=p, place=dict(regions={"desk":dict(offset_m=[0,0,0], anchor=spec)}))
    row = dict(role="target", target_valid=True, class_name="laptop", color="black", center_m=[.33, .08, .06])
    base = frame(p)
    base["objects"] = [row]
    if fault == "two":
        base["objects"].append(dict(row, center_m=[.33, -.17, .06]))
    elif fault == "depth":
        base["objects"] = [dict(row, geometry_error="unmeasured", target_valid=False)]
    elif fault in ("unmeasured", "unconfirmed_support"):
        base["objects"] = [dict(row, role=fault, target_valid=False)]
    elif fault == "occluded":
        base["objects"] = []
    ticket = dict(driver="test", epochs=["stream"], profile=digest(p), generation=1, stage="grasp",
                  pwm=80, pose=[.21, 0, .07], anchors={"desk":dict(row, center_m=[.32, 0., .06])})
    if fault != "missing":
        ticket["pressure_end"] = time.monotonic_ns() + (-1 if fault == "expired" else 5_000_000_000)
    sample = (base, None, [500, 550, 520])
    owner = FixedWrist(profile, world(base), {(("demo",), "s"):ticket})
    owner.sample = Mock(return_value=sample)
    owner.send = Mock(return_value=sample)
    owner.events, owner.last_pwm = [], 80
    owner.planner = NS(tcp=lambda raw: np.array([.205, 0, .10]))
    job = Mock(access={"scope":["demo"]})
    monkeypatch.setattr(onboard, "plan", Mock(return_value=[]))
    monkeypatch.setattr(onboard, "travel", Mock(return_value=sample))
    def run():
        return onboard.execute(owner, job, "place", dict(release_deg=40, destination_region_ref="desk"))
    if fault in ("changed", "occluded"):
        result = run()
        anchor = result["destination_anchor"]
        assert anchor["anchor_source"] == ("place_survey" if fault == "changed" else "handoff_survey")
        assert anchor["center_m"] == (row if fault == "changed" else ticket["anchors"]["desk"])["center_m"]
        owner.send.assert_called_once()
        assert not owner.handoffs
        return
    reason = {"two":"anchor_object_ambiguous", "depth":"anchor_measurement_invalid",
              "unmeasured":"anchor_measurement_invalid", "unconfirmed_support":"anchor_measurement_invalid",
              "expired":"pressure_deadline", "missing":"pressure_deadline"}[fault]
    with pytest.raises(ValueError, match=reason):
        run()
    owner.send.assert_not_called()
    onboard.travel.assert_not_called()
    if fault in ("expired", "missing"):
        job.client.assert_not_called()


@pytest.mark.parametrize("phase", ["withdraw_up", "withdraw", "withdraw_fold", "survey_fold", "survey_retract"])
def test_replanning_preserves_the_retract_margin(phase):
    p = wrist(retract_limit_margin_raw=14)
    point = np.array([.2, 0., .1])
    planner = Mock(p=p)
    planner.checked.return_value = point
    planner.check_segment.side_effect = [ValueError("envelope"), None]
    planner.route.return_value = [("arm_base_move", dict(target_raw=949))]
    owner = NS(p=p, planner=planner, send=Mock(return_value=({}, None, [949, 530, 500])))
    with pytest.raises(ValueError, match="retract_limit_margin"):
        onboard.travel(owner, None, ({}, None, [500, 530, 500]),
                       [(phase, point, [("arm_base_move", dict(target_raw=600))])])
    owner.send.assert_not_called()


@pytest.mark.parametrize("color,width", [("blue",.02), ("red",.02), ("blue",.062), ("red",None),
                                          ("red",False), ("red",float("nan")), ("unknown",.066)])
def test_occlusion_does_not_substitute_a_nearby_object(color, width):
    target = dict(projected_width_m=.066, height_m=.115, color="red", target_ref={"object_id":"can"})
    nearby = dict(role="target", center_m=[.227, 0, .07], projected_width_m=width, height_m=.04,
                  target_valid=True, color=color, target_ref={"object_id":"another"})
    with pytest.raises(ValueError, match="pickup_empty_or_ambiguous"):
        onboard.below(dict(objects=[nearby]), np.array([.20, 0, .07]), .012, target)
