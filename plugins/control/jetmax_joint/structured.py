"""Native tool schemas and local validation for structured JetMax commands."""
import copy

from astrbot_ex.core.actions.models import validate_params


def object_schema(properties, required=None):
    return {'type': 'object', 'properties': properties,
            'required': list(properties) if required is None else required,
            'additionalProperties': False}


def choice(*values):
    return {'type': 'string', 'enum': list(values)}


VISION = object_schema({
    'jaw_posture': choice('open', 'closed', 'unknown'),
    'gap_visible': choice('clear', 'cropped_or_occluded'),
    'object_between_jaws': {'enum': [True, False, 'unknown']},
})


def params_schema(action, mode, *, wire=False):
    unit = action['unit']
    fields = {'mode': choice(mode)}
    limit = 90 if unit == 'deg' else 1000
    name = ('target_' if mode == 'absolute' else 'delta_') + unit
    lower = 0 if mode == 'absolute' else -limit
    if wire and mode == 'delta':
        # The provider's signed-range decoder can truncate negative integers to -1.
        # These two clauses express the same inclusive bounds as local validation.
        fields[name] = {'type': 'integer', 'allOf': [{'minimum': lower}, {'maximum': limit}]}
    else:
        fields[name] = {'type': 'integer', 'minimum': lower, 'maximum': limit}
    if unit == 'raw':
        fields['duration_ms'] = {'type': 'integer', 'minimum': 10, 'maximum': 14000}
    return object_schema(fields)


def action_schema(action, require_vision, mode=None, *, wire=False):
    params = (params_schema(action, mode, wire=wire) if mode is not None else
              {'anyOf': [params_schema(action, m, wire=wire) for m in action['modes']]})
    properties = {'joint': choice(action['joint']), 'action_id': choice(action['action_id']),
                  'params': params}
    if require_vision or not wire:
        vision = copy.deepcopy(VISION)
        if wire:
            vision['properties']['object_between_jaws'] = {'anyOf': [
                {'type': 'boolean'}, choice('unknown')]}
        properties['vision_check'] = vision
    required = list(properties) if require_vision else ['joint', 'action_id', 'params']
    return object_schema(properties, required)


def tool_definitions(catalog):
    return [{'type': 'function', 'function': {
        'name': 'jetmax_' + action['joint'],
        'description': action['name'] + '。使用明确给定的原始刻度或 PWM 命令角度。缺少数值时先询问用户。',
        'parameters': action_schema(action, False)}}
        for action in catalog['actions']]


def validate_action(catalog, value, require_vision):
    if not isinstance(value, dict):
        raise ValueError('invalid_structured_action')
    action = next((a for a in catalog['actions'] if a['joint'] == value.get('joint')
                   and a['action_id'] == value.get('action_id')), None)
    if action is None:
        raise ValueError('joint_action_mismatch')
    params = value.get('params')
    mode = params.get('mode') if isinstance(params, dict) else None
    if mode not in action['modes']:
        raise ValueError('invalid_structured_parameters')
    if validate_params(action_schema(action, require_vision, mode), value):
        raise ValueError('invalid_structured_parameters')
    return action
