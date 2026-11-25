"""Bounded input parsing. No hardware access and no invented measurements."""
from __future__ import annotations

import json
import math
from collections.abc import Mapping
from types import MappingProxyType

JOINT_PORTS = {
    'joint_base': 'arm_base', 'joint_shoulder': 'arm_shoulder',
    'joint_elbow': 'arm_elbow', 'joint_gripper': 'gripper',
}
PORTS = ('camera', 'yolo_json', 'yolo_jpg', *JOINT_PORTS)
HEALTH_LIMITS_MS = {p: ((150, 300) if p in JOINT_PORTS else
                       (600, 1000) if p == 'camera' else (800, 1500)) for p in PORTS}
JSON_LIMIT = 65536
JPEG_LIMIT = 512 * 1024
OBJECT_LIMIT = 64


def freeze(value):
    if isinstance(value, Mapping):
        return MappingProxyType({k: freeze(v) for k, v in value.items()})
    if isinstance(value, (tuple, list)):
        return tuple(freeze(v) for v in value)
    return value


def plain(value):
    """Return a detached JSON-compatible view (image bytes are never in snapshots)."""
    if isinstance(value, Mapping):
        return {k: plain(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [plain(v) for v in value]
    return value


def get(obj, key, default=None):
    return obj.get(key, default) if isinstance(obj, Mapping) else getattr(obj, key, default)


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def text(value, name, limit=192, allow_empty=False):
    if not isinstance(value, str) or len(value) > limit or (not value and not allow_empty):
        raise ValueError('invalid_' + name)
    return value


def stamp_ns(value):
    sec, nano = get(value, 'sec'), get(value, 'nanosec')
    if type(sec) is int and type(nano) is int and sec >= 0 and 0 <= nano < 10**9:
        return sec * 10**9 + nano
    return None


def _unique(pairs):
    result = {}
    for k, v in pairs:
        if k in result:
            raise ValueError('duplicate_json_key')
        result[k] = v
    return result


def _bad_constant(_):
    raise ValueError('non_finite_json')


def parse_detection(message):
    raw = get(message, 'data')
    if not isinstance(raw, str) or len(raw) > JSON_LIMIT or len(raw.encode('utf-8')) > JSON_LIMIT:
        raise ValueError('invalid_or_oversized_json')
    value = json.loads(raw, object_pairs_hook=_unique, parse_constant=_bad_constant)
    if not isinstance(value, dict):
        raise ValueError('detection_not_object')
    stream = text(value.get('stream_id'), 'stream_id')
    frame = value.get('frame_id')
    if type(frame) is not int or not 0 <= frame <= 2**53 - 1:
        raise ValueError('invalid_frame_id')
    status = text(value.get('status'), 'status', 64)
    epoch = value.get('source_epoch')
    if epoch is not None:
        text(epoch, 'source_epoch')
    result = dict(stream_id=stream, frame_id=f'front-{frame}', source_frame_id=frame,
                  upstream_epoch=epoch, status=status, objects=[], truncated=False,
                  source_timestamp=value.get('timestamp') if finite(value.get('timestamp')) else None,
                  source_stamp=value.get('source_stamp') if finite(value.get('source_stamp')) else None,
                  sensor_timestamp_available=False)
    if status != 'ok':
        # Waiting/error packets need not contain dimensions or a complete frame.
        return result
    width, height = value.get('width'), value.get('height')
    if any(type(x) is not int or not 0 < x <= 65535 for x in (width, height)):
        raise ValueError('invalid_image_dimensions')
    result.update(image_width=width, image_height=height)
    objects = value.get('objects')
    if not isinstance(objects, dict):
        raise ValueError('objects_not_dictionary')
    result['truncated'] = len(objects) > OBJECT_LIMIT
    for index, key in enumerate(sorted(objects)[:OBJECT_LIMIT]):
        text(key, 'source_object_id')
        obj = objects[key]
        if not isinstance(obj, dict) or obj.get('id', key) != key:
            raise ValueError('object_id_mismatch')
        conf = obj.get('conf')
        if not finite(conf) or not 0 <= conf <= 1:
            raise ValueError('invalid_confidence')
        bbox = obj.get('bbox')
        center, pixels = get(bbox, 'c'), get(bbox, 'px')
        if (not isinstance(center, list) or len(center) != 2 or not all(finite(x) for x in center)
                or not isinstance(pixels, list) or len(pixels) != 4 or not all(finite(x) for x in pixels)
                or pixels[0] > pixels[2] or pixels[1] > pixels[3]):
            raise ValueError('invalid_bbox')
        result['objects'].append(dict(
            object_id=f'front-{frame}:{index}', source_object_id=key,
            label=text(obj.get('name'), 'label'), color=text(obj.get('color', ''), 'color', allow_empty=True),
            confidence=float(conf), bbox_norm=center, bbox_xyxy=pixels,
            depth_m={'state': 'unsupported', 'reason': 'no_depth_sensor'}))
    return result


def parse_image(message, *, annotated):
    fmt = text(get(message, 'format'), 'image_format', 128)
    if 'jpeg' not in fmt.lower() and 'jpg' not in fmt.lower():
        raise ValueError('unsupported_image_format')
    data = get(message, 'data')
    if data is None or not 4 <= len(data) <= JPEG_LIMIT:
        raise ValueError('invalid_or_oversized_jpeg')
    binary = bytes(data)
    if not binary.startswith(b'\xff\xd8') or not binary.endswith(b'\xff\xd9'):
        raise ValueError('invalid_jpeg_markers')
    header = get(message, 'header')
    name = text(get(header, 'frame_id', ''), 'image_frame', 512, allow_empty=True)
    stream, frame = None, None
    if annotated and ':' in name:
        candidate, counter = name.rsplit(':', 1)
        if counter.isascii() and counter.isdigit() and len(counter) <= 16:
            number = int(counter)
            if candidate and len(candidate) <= 192 and number <= 2**53 - 1:
                stream, frame = candidate, f'front-{number}'
    return dict(stream_id=stream, frame_id=frame, header_frame_id=name,
                source_stamp_ns=stamp_ns(get(header, 'stamp')), format=fmt), binary


def parse_joint(message, expected_joint):
    if get(message, 'joint') != expected_joint:
        raise ValueError('joint_topic_identity_mismatch')
    data = {}
    for key in ('joint', 'backend', 'phase', 'goal_id', 'control_enabled', 'motion_configured',
                'feedback_valid', 'position_raw', 'receipt_age_ms', 'query_duration_ms',
                'command_written', 'target_raw', 'target_deg', 'last_written_deg',
                'stop_state', 'error', 'session_id'):
        value = get(message, key)
        if key in ('joint', 'backend', 'phase', 'goal_id', 'stop_state', 'error', 'session_id'):
            value = text(value or '', key, 512, allow_empty=True)
        data[key] = value
    data['session_id'] = data.get('session_id') or None
    for key in ('received_at', 'published_at'):
        stamp = get(message, key)
        data[key] = {'sec': get(stamp, 'sec', 0), 'nanosec': get(stamp, 'nanosec', 0)}
    # Unknown ROS float fields are retained internally for the shared normalizer.
    # They never reach a JSON snapshot unchanged.
    return data
