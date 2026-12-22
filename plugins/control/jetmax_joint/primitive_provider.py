"""JetMax-specific binding inputs and translation to ROS action parameters."""
import copy

from .jetmax_primitives import bind, catalog, execution_params, prepare


class JointPrimitiveProvider:
    prepare = staticmethod(prepare)
    bind = staticmethod(bind)
    failure_prefix = 'joint_execution_'
    result_scope = 'joint_control'
    status_fields = {'profile_status': 'pending', 'vision_default': True,
                     'missing_image_behavior': 'continue'}

    def __init__(self, observations, registry):
        self.observations = observations
        self.registry = registry
        self.catalog = catalog()

    def bind_structured(self, action):
        if not isinstance(action,dict) or set(action)!={"joint","action_id","params"}:
            raise ValueError("invalid_structured_joint")
        entry = next((row for row in self.catalog["actions"] if row["joint"] == action["joint"]
                      and row["action_id"] == action["action_id"]),None)
        params = action["params"]
        if entry is None or not isinstance(params,dict):
            raise ValueError("invalid_structured_joint")
        mode = params.get("mode")
        fields = entry["required_by_mode"].get(mode) if isinstance(mode,str) else None
        if not fields or set(params) != {"mode", *fields} or any(type(params[k]) is not int for k in fields):
            raise ValueError("invalid_structured_joint_parameters")
        return dict(state="ready", **copy.deepcopy(action))

    def _observations(self):
        names = ['jetmax_joint.' + joint for joint in ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')]
        return self.observations.snapshot(names)

    def context(self):
        observations = self._observations()
        # Image evidence belongs to the basic action camera adapter. A direct
        # joint command never needs a perception round-trip.
        slot = self.registry.get("jetmax_basic_actions")
        if slot and slot.runtime_started and slot.has_method("primitive_camera"):
            try:
                result = slot.plugin.primitive_camera()
                if result:
                    evidence, image, jpeg = result
                    return [*observations, evidence], image, jpeg
            except (OSError, KeyError, ValueError, TypeError):
                pass
        return observations, dict(match="missing", available=False, reason="image_unavailable"), None

    def execution_params(self, binding):
        observation = next((item for item in self._observations()
                            if item['source_id'] == 'jetmax_joint.' + binding['joint']), None)
        return execution_params(binding, observation)
