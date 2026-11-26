"""JetMax-specific binding inputs and translation to ROS action parameters."""
import copy

from . import structured
from .jetmax_primitives import bind, catalog, execution_params, prepare


class JointPrimitiveProvider:
    prepare = staticmethod(prepare)
    bind = staticmethod(bind)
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

    def context(self):
        observations = self._observations()
        image = {'match': 'missing', 'available': False, 'reason': 'worldstate_unavailable'}
        jpeg = None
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

    def structured_schema(self, *, require_vision=False):
        return {'anyOf': [
            structured.action_schema(action, require_vision, wire=True) for action in self.catalog['actions']]}

    def tool_definitions(self):
        return structured.tool_definitions(self.catalog)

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
        if binding.get('structured'):
            with self.owner.lock:
                return self.owner.structured_params(binding)
        observation = next((item for item in self._observations()
                            if item['source_id'] == 'jetmax_joint.' + binding['joint']), None)
        return execution_params(binding, observation)
