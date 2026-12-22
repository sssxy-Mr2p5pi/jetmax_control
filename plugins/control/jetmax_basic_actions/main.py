"""Device-owned planning and execution using EX scoped segment authorization."""
import asyncio
import json
import time

from astrbot_ex.jetmax_language.models import ObservationUnavailable
from astrbot_ex.jetmax_language.owners import ActionOwner, Job
from astrbot_ex.jetmax_language.search import SearchFrame, run_search

from .fixed_wrist import optional_fields
from .fixed_wrist.bridge import ReadingSource
from .fixed_wrist.machine import settings


class BasicJob(Job):
    def execute(self):
        name = self.command["action_id"].split(".")[1]
        params = self.command["params"]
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


class Plugin(ActionOwner):
    machine_settings = staticmethod(settings)

    def __init__(self, context):
        super().__init__(context)
        self.handoffs = {}

    @staticmethod
    def attach_camera_observations(reading, root, profile):
        try:
            return ReadingSource(root / "fixed_wrist", profile).merge(reading)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            # Never lose the independent joint cut on corrupt camera evidence.
            reading["snapshot"]["camera_error"] = str(exc)[:120]
            return reading

    def _current_camera(self):
        root = self.context.plugin_root.parents[2]
        try:
            profile = json.loads((root / "profiles/default/jetmax_real.json").read_bytes())["fixed_wrist"]
            local = dict(snapshot=dict(sources={}, cameras={}), images={}, received_monotonic_ns={})
            result = self.attach_camera_observations(local, root, profile)
            row = result["snapshot"]["fixed_wrist"]["camera1"]
            return row, result["images"]["camera1"]
        except (OSError, KeyError, TypeError, ValueError):
            return None, None

    def read_view_source(self, output):
        if output not in ("targets", "fingers"):
            return None
        row, _ = self._current_camera()
        if not row or (output == "fingers" and "pads" not in row["models"]):
            return None
        ident = row["identity"]
        data = dict(identity=ident, sha256=row["sha256"], models=row["models"],
                    unavailable=row.get("unavailable", {}),
                    objects=row.get("fingers", []) if output == "fingers" else row["objects"])
        return dict(data=data, received_ns=row["captured_ns"], source_epoch=ident["source_epoch"],
                    frame=ident["frame_id"])

    def primitive_camera(self):
        """Return evidence and bytes from the same atomic capture, without an actor RPC."""
        row, jpeg = self._current_camera()
        if not row or not row.get("validated_exposure"):
            return None
        ident = row["identity"]
        stamp = int(ident["frame_id"])
        if not (0 <= time.time_ns()-stamp <= 600_000_000
                and 0 <= time.monotonic_ns()-row["captured_ns"] <= 600_000_000):
            return None
        image = dict(source="raw_camera", match="exact", available=True, sha256=row["sha256"],
                     source_stamp_ns=stamp, received_monotonic_ns=row["captured_ns"],
                     observation_id=ident["source_epoch"] + ":" + ident["frame_id"], **ident)
        observation = dict(source_id="jetmax.camera.front", observation_id=image["observation_id"],
                           source_epoch=ident["source_epoch"], health={"status": "ok"}, data=dict(image=image))
        return observation, image, jpeg

    @staticmethod
    def profile_blockers(profile):
        from .fixed_wrist.planner import Planner
        measured = profile["fixed_wrist"]
        try:
            optional = optional_fields(measured)
            errors = ["measurement_pending:" + key for key, value in measured.items()
                      if value is None and key not in optional]
            if measured.get("mode") == "commissioned":
                Planner(measured)
            return errors
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            return ["invalid_fixed_wrist:" + str(exc)]

    def build_job(self, cmd, access):
        profile = access["catalog"].profile
        if "fixed_wrist" in profile:
            from .fixed_wrist.control import FixedWrist
            from .fixed_wrist.segment import SegmentObservations
            def pin(port, stamp):
                access["record_frame"](port, stamp, observations.max_age_ms)
            observations = SegmentObservations(access["observations"], access["initial"], pin,
                                               profile["fixed_wrist"])
            access["observations"] = observations
            access["vision"] = FixedWrist(profile, access["initial"], self.handoffs)
        if access.get("vision") is None:
            raise ValueError("vision_annotations_pending")
        return BasicJob(self.context, cmd, access)
