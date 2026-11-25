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

    def execution_params(self, binding):
        observation = next((item for item in self._observations()
                            if item['source_id'] == 'jetmax_joint.' + binding['joint']), None)
        return execution_params(binding, observation)
