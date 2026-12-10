"""JetMax-specific binding inputs and translation to ROS action parameters."""
import copy

from . import structured
from .jetmax_primitives import catalog


class JointPrimitiveProvider:
    requires_model_binding = True
    requires_physical_model_route = True
    failure_prefix = 'joint_execution_'
    result_scope = 'joint_control'
    status_fields = {'profile_status': 'pending', 'vision_default': True,
                     'missing_image_behavior': 'continue'}

    def __init__(self, observations, registry, owner=None):
        self.owner = owner
        self.observations = observations
        self.registry = registry
        self.catalog = catalog()

    def _observations(self):
        names = ['jetmax_joint.' + joint for joint in ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')]
        return self.observations.snapshot(names)

    def binding_examples(self):
        """Examples from this catalog show the model which field carries a signed change."""
        actions = {a["joint"]: a["action_id"] for a in self.catalog["actions"]}
        cases = (
            ("夹爪向外减少六度。", "gripper", {"delta_deg": -6, "mode": "delta"}),
            ("小臂绝对移动到420刻度，耗时900毫秒。", "arm_elbow",
             {"duration_ms": 900, "mode": "absolute", "target_raw": 420}),
            ("大臂相对移动负27刻度，耗时850毫秒。", "arm_shoulder",
             {"delta_raw": -27, "duration_ms": 850, "mode": "delta"}),
        )
        return [(text, {"action": {"action_id": actions[joint], "joint": joint, "params": params}})
                for text, joint, params in cases]

    def structured_schema(self, *, require_vision=False):
        return {'anyOf': [
            structured.action_schema(action, require_vision, mode, wire=True)
            for action in self.catalog['actions'] for mode in action['modes']]}

    def tool_definitions(self):
        return structured.tool_definitions(self.catalog)

    @staticmethod
    def requests_image(text):
        words = text.split(maxsplit=1)
        return bool(words) and words[0] == '看图'

    def structured_context(self, *, require_image=False):
        observations = self._observations()
        image = {'available': False, 'reason': 'text_only' if not require_image else 'raw_camera_unavailable'}
        if require_image:
            slot = self.registry.get('worldstate')
            if slot is not None:
                frame = slot.call('raw_frame', timeout=1.0)
                if frame is not None:
                    observation, image, jpeg = frame
                    return [*observations, observation], image, jpeg
        return observations, image, None

    def bind_structured(self, action, *, require_vision=False):
        schema = structured.validate_action(self.catalog, action, require_vision)
        binding = {'state': 'ready', 'joint': schema['joint'], 'action_id': schema['action_id'],
                   'params': copy.deepcopy(action['params']), 'profile_status': 'pending',
                   'missing_fields': [], 'reason': '', 'structured': True}
        if 'vision_check' in action:
            binding['vision_check'] = copy.deepcopy(action['vision_check'])
        if self.owner is None:
            raise ValueError('joint_owner_unavailable')
        with self.owner.lock:
            self.owner.structured_params(binding)
            if action['params']['mode'] == 'delta':
                binding['source_epoch'] = self.owner.states[schema['joint']][2]
        return binding

    def execution_params(self, binding):
        with self.owner.lock:
            return self.owner.structured_params(binding)
