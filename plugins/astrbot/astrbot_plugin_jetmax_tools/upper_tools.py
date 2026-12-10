"""One AstrBot Tool Call, bound to the same EX session throughout the request."""
from dataclasses import dataclass
import base64
import hashlib
import json
import re
import time
import unicodedata

from jsonschema import Draft202012Validator


PROMPT = (
    '只处理一条明确的 JetMax 关节指令，按原文选一个工具。'
    '绝对值和增量要区分，臂体用 raw 并需要给定运动时长，夹爪用 PWM 命令角度。'
    '缺少数值、关节或必要的时长时请提问，不调用工具。不要推测目标，不把目标当作反馈。'
    '带图时仅根据图片填 vision_check：两指开合、指间是否看得清、是否看见独立物体分别判断。'
    '看不清指间时 object_between_jaws 填 unknown。没有图片时不要填写 vision_check。'
)
NAMES = frozenset(('jetmax_arm_base', 'jetmax_arm_shoulder', 'jetmax_arm_elbow', 'jetmax_gripper'))


def digest(value):
    raw = json.dumps(value, sort_keys=True, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()


@dataclass(frozen=True)
class WireBatch:
    payload: dict

    def to_dict(self):
        return self.payload


def advertised_tools(capabilities, *, with_image=True):
    if not capabilities.get('input_ready') or not capabilities.get('ex_session'):
        raise ValueError('EX is not ready')
    tools = {}
    for item in capabilities.get('primitive_tools', []):
        function = item.get('function', {})
        name = function.get('name')
        if name not in NAMES:
            continue
        if name in tools or item.get('type') != 'function':
            raise ValueError('conflicting tool catalog')
        Draft202012Validator.check_schema(function['parameters'])
        if not with_image:
            parameters = function['parameters']
            properties = {key: value for key, value in parameters['properties'].items() if key != 'vision_check'}
            required = [key for key in parameters.get('required', []) if key != 'vision_check']
            function = {**function, 'parameters': {**parameters, 'properties': properties, 'required': required}}
        tools[name] = function
    if set(tools) != NAMES:
        raise ValueError('EX has not advertised the four JetMax tools')
    return tools


def select_action(tools, names, arguments, require_image):
    if not names and not arguments:
        return None
    if len(names) != 1 or len(arguments) != 1 or names[0] not in tools:
        raise ValueError('expected one advertised tool')
    value = arguments[0]
    if not Draft202012Validator(tools[names[0]]['parameters']).is_valid(value):
        raise ValueError('invalid tool arguments')
    if names[0] != 'jetmax_' + value['joint']:
        raise ValueError('tool and joint disagree')
    if any(type(n) is not int for k, n in value['params'].items() if k != 'mode'):
        raise ValueError('expected integer motion parameters')
    if require_image and 'vision_check' not in value:
        raise ValueError('image observation omitted')
    if not require_image and 'vision_check' in value:
        raise ValueError('visual claim without a camera observation')
    return value


_NUMBER = re.compile(
    r'(?P<value>[0-9.]+(?:e[+-]?[0-9.]+)?|[零〇一二两三四五六七八九十百千万点]+)'
    r'\s*(?P<unit>原始刻度|原始值|刻度|毫秒|milliseconds?\b|msec\b|degrees?\b|deg(?![a-z])|raw(?![a-z])|ms(?![a-z])|度|°)?',
    re.IGNORECASE,
)
_UNITS = {'原始刻度':'raw', '原始值':'raw', '刻度':'raw', 'raw':'raw',
          '毫秒':'ms', 'ms':'ms', 'msec':'ms', 'millisecond':'ms', 'milliseconds':'ms',
          '度':'deg', '°':'deg', 'deg':'deg', 'degree':'deg', 'degrees':'deg'}


def _whole_number(token):
    if token.isdecimal():
        return int(token) if len(token) <= 12 else None
    if len(token) > 12 or any(c not in '零〇一二两三四五六七八九十百千万' for c in token):
        return None
    result = section = number = 0
    for character in token:
        value = int(unicodedata.numeric(character))
        if value == 10000:
            result += (section + number or 1) * value
            section = number = 0
        elif value >= 10:
            section += (number or 1) * value
            number = 0
        else:
            number = number * 10 + value
    return result + section + number


def explicit_parameters(text, action):
    """Check supplied magnitudes and units without selecting an action or filling a field."""
    statement = unicodedata.normalize('NFKC', text).casefold()
    if any(word in statement for word in ('一点','稍微','一些','稍许','适当','a little','slightly','a bit')):
        return False
    available = {}
    for token in _NUMBER.finditer(statement):
        if not token['unit']:
            continue
        before = statement[:token.start()].rstrip()
        if before.endswith(('负', '-', '−', 'negative', 'minus')):
            sign = -1
        elif before.endswith(('正', '+', 'positive', 'plus')):
            sign = 1
        else:
            sign = None
        value = _whole_number(token['value'])
        available.setdefault(_UNITS[token['unit']], []).append((value, sign))
    for name, value in action['params'].items():
        if name == 'mode':
            continue
        matches = available.get(name.rsplit('_', 1)[-1], [])
        if len(matches) != 1:
            return False
        amount, sign = matches[0]
        if amount != abs(value) or (sign is not None and sign * amount != value):
            return False
    return True


async def submit_instruction(control, route, event_id, text):
    """Forward the original text with a stable chat message identity."""
    if not isinstance(text, str) or not text.strip() or not route or not event_id:
        raise ValueError('incomplete instruction or routing')
    peer = control.peer
    caps = await control.capabilities(peer, refresh=True)
    if not (caps.get('input_ready') and caps.get('ex_session') and caps.get('catalog_version')):
        raise ValueError('EX is not ready')
    key = digest([control.robot_id, route, event_id])
    payload = {'schema':'aeb.upper_steps.v1', 'request_id':'req-'+key, 'plan_id':'plan-'+key,
               'plan_revision':1, 'batch_id':'batch-'+key, 'robot_id':control.robot_id,
               'route_ref':route, 'ex_session':caps['ex_session'], 'catalog_version':caps['catalog_version'],
               'prompt_version':'jetmax-ex-binding-v1', 'visibility':'decision_only',
               'segments':[{'segment_id':'s0', 'ordinal':0, 'text':text}]}
    receipt = await control.inject(peer, WireBatch(payload))
    return receipt.to_dict()


async def run_tool_call(control, route, event_id, text, generate, *, acquire_image=None):
    """generate(text, tools, image_url) returns the host model's names/arguments and model ID."""
    if not (isinstance(text, str) and text.strip() and route and event_id):
        raise ValueError('incomplete instruction or routing')
    caps = await control.capabilities(control.peer, refresh=True)
    tools = advertised_tools(caps, with_image=acquire_image is not None)
    frame = await acquire_image() if acquire_image else None
    image_url = None
    photo = None
    if frame is not None:
        raw, photo = frame
        if not raw.startswith(b'\xff\xd8') or not raw.endswith(b'\xff\xd9'):
            raise ValueError('invalid camera JPEG')
        if hashlib.sha256(raw).hexdigest() != photo['sha256'] or not 0 <= (time.time_ns() - photo['stamp_ns']) / 1e6 <= 600:
            raise ValueError('stale or changed camera image')
        image_url = 'data:image/jpeg;base64,' + base64.b64encode(raw).decode('ascii')
    elif acquire_image:
        raise ValueError('selected camera did not produce a frame')
    start = time.monotonic_ns()
    names, args, model = await generate(text, list(tools.values()), image_url)
    end = time.monotonic_ns()
    trace = {'group': 'A', 'upper_model': model, 'upper_generation_ms': (end-start)/1e6,
             'upper_start_ns': start, 'upper_end_ns': end, 'observation': photo}
    action = select_action(tools, names, args, frame is not None)
    if action is None:
        return {**trace, 'status':'needs_input', 'sent':False}
    # A host model can invent valid JSON even when a person gave no amount.
    # The tool arguments still supply all values; this check never chooses one.
    if not explicit_parameters(text, action):
        return {**trace, 'status':'needs_input', 'reason':'unspecified_amount', 'sent':False}
    # Build a stable identity for the user's source message. Duplicate deliveries go
    # through A.E.B's existing admission/deduplication and EX's durable receipt log.
    key = digest([control.robot_id, route, event_id])
    payload = {'schema':'aeb.upper_steps.v1', 'request_id': 'req-'+key, 'plan_id':'plan-'+key,
               'plan_revision':1, 'batch_id':'batch-'+key, 'robot_id':control.robot_id,
               'route_ref':route, 'ex_session':caps['ex_session'],
               'catalog_version':caps.get('catalog_version') or digest(tools),
               'prompt_version':digest(PROMPT), 'visibility':'decision_only',
               'segments':[{'segment_id':'s0','ordinal':0,'text':text,'structured_action':action}]}
    delivery = await control.inject(control.peer, WireBatch(payload))
    return {**trace, **delivery.to_dict(), 'structured_action':action}
