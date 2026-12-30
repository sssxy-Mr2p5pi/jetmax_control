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
        image = {'match': 'missing', 'available': False, 'reason': 'worldstate_unavailable'}
        jpeg = None
        # A local camera may contribute a same-exposure JPEG. It is never a
        # prerequisite for direct axes. Do not fetch another camera after a miss.
        camera = self.registry.get("jetmax_perception")
        if (camera and camera.enabled and camera.runtime_started and camera.has_method("primitive_camera")
                and camera.plugin.context.config.get("source_mode") == "onboard"):
            result = camera.plugin.primitive_camera()
            if result:
                evidence, image, jpeg = result
                return [*observations, evidence], image, jpeg
            return observations, dict(match="missing", available=False, reason="image_unavailable"), None
        slot = self.registry.get('worldstate')
        if slot is None:
            return observations, image, jpeg
        try:
            world = slot.call('observations', timeout=1.0)
            observations.extend(world)
            vision = next((o for o in world if o.get('source_id') == 'jetmax.camera.front'), None)
            if vision is not None:
                image = copy.deepcopy(vision['data'].get('image', image))
                image['observation_id'] = vision['observation_id']
                image['source_epoch'] = vision['source_epoch']
                jpeg = slot.call('jpeg_for_observation', vision['observation_id'], timeout=1.0)
                if not isinstance(jpeg, bytes) or not jpeg:
                    jpeg = None
                    image.update(match='missing', available=False, reason='image_unavailable')
                else:
                    image.update(available=True, reason='')
        except Exception:
            image = {'match': 'missing', 'available': False, 'reason': 'worldstate_unavailable'}
            jpeg = None
        return observations, image, jpeg

    def execution_params(self, binding):
        observation = next((item for item in self._observations()
                            if item['source_id'] == 'jetmax_joint.' + binding['joint']), None)
        return execution_params(binding, observation)
