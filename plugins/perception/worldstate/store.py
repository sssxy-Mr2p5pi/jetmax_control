"""One latest slot per source; diagnostics do not authorize motion."""
from __future__ import annotations

import copy
import hashlib
import json
import threading
import time
import uuid
from dataclasses import dataclass, field

from .schema import (PORTS, JOINT_PORTS, HEALTH_LIMITS_MS, freeze, plain,
                     finite, get, stamp_ns, parse_detection, parse_image, parse_joint)


@dataclass
class _Slot:
    data: dict | None = None
    jpeg: bytes | None = None
    received_ns: int = 0
    stamp_ms: float | None = None
    seq: int = 0
    epoch: str = ''
    epoch_started_ns: int = 0
    identity: tuple | None = None
    error: str = ''
    transport_state: str = 'not_observed'
    transport_binding: tuple | None = None
    receipt_anchor_ns: int | None = None
    feedback_seq: int = 0
    frame_counter: int = -1
    frame_digest: str = ''
    retired: set = field(default_factory=set)


class WorldStateStore:
    def __init__(self, *, clock_ns=time.monotonic_ns, wall_clock=time.time):
        self.clock_ns, self.wall_clock = clock_ns, wall_clock
        self._lock = threading.RLock()
        self.reset()

    def reset(self):
        with self._lock:
            self.session = 'world-' + uuid.uuid4().hex
            self._revision = 0
            self._slots = {name: _Slot() for name in PORTS}

    @property
    def version(self):
        with self._lock:
            return (self.session, self._revision)

    def _clear(self, slot, reason):
        slot.data, slot.jpeg, slot.receipt_anchor_ns = None, None, None
        slot.error = reason
        slot.seq += 1
        self._revision += 1

    def fail(self, source, reason):
        with self._lock:
            slot = self._slots[source]
            reason = str(reason)[:192]
            if slot.data is not None or slot.error != reason:
                self._clear(slot, reason)

    def transport(self, source, status):
        """A removed/rebound subscription cannot lend its old data to a new source."""
        with self._lock:
            slot = self._slots[source]
            binding = (status.get('environment_generation'), status.get('binding_generation'))
            state = str(status.get('state', 'unknown'))
            if slot.transport_binding is not None and binding != slot.transport_binding:
                self._clear(slot, 'binding_changed')
            slot.transport_binding, slot.transport_state = binding, state
            if not status.get('resource_created', False):
                self.fail(source, 'transport_' + state)
            elif state in ('error', 'closed', 'disabled'):
                self.fail(source, 'transport_' + str(status.get('reason_code') or state))

    def ingest(self, source, item):
        if source not in PORTS:
            raise ValueError('unknown_source')
        received = get(item, 'received_monotonic_ns')
        now = self.clock_ns()
        if type(received) is not int or not 0 <= received <= now:
            self.fail(source, 'invalid_receive_time')
            return False
        try:
            message, jpeg = get(item, 'message'), None
            if source == 'yolo_json':
                data = parse_detection(message)
            elif source in JOINT_PORTS:
                data = parse_joint(message, JOINT_PORTS[source])
            else:
                data, jpeg = parse_image(message, annotated=source == 'yolo_jpg')
        except (ValueError, TypeError, OverflowError, RecursionError, UnicodeError) as exc:
            self.fail(source, type(exc).__name__ + ':' + str(exc)[:140])
            return False
        publisher = get(item, 'source_id')
        if publisher is not None and (not isinstance(publisher, str) or len(publisher) > 512):
            self.fail(source, 'invalid_publisher_identity')
            return False
        if any(type(get(item, key, 0)) is not int for key in ('generation', 'binding_generation')):
            self.fail(source, 'invalid_binding_generation')
            return False
        identity = (get(item, 'generation', 0), get(item, 'binding_generation', 0),
                    get(item, 'source_id'), data.get('stream_id'),
                    data.get('upstream_epoch') or data.get('session_id'))
        with self._lock:
            slot = self._slots[source]
            # An in-flight old binding must not overwrite the current binding.
            if slot.transport_binding is not None and identity[:2] != slot.transport_binding:
                return False
            if identity in slot.retired:
                return False
            if slot.identity != identity:
                if len(slot.retired) >= 64:
                    self.fail(source, 'publisher_identity_capacity')
                    return False
                if slot.identity is not None:
                    slot.retired.add(slot.identity)
                self._clear(slot, '')
                slot.epoch = 'src-' + uuid.uuid4().hex
                slot.epoch_started_ns = received
                slot.identity = identity
                slot.feedback_seq = 0
                slot.frame_counter, slot.frame_digest = -1, ''
            elif received < slot.received_ns:
                return False
            counter = (data['source_frame_id'] if source == 'yolo_json' else
                       int(data['frame_id'].removeprefix('front-'))
                       if source == 'yolo_jpg' and data['frame_id'] is not None else None)
            if counter is not None:
                digest = hashlib.sha256(json.dumps(data, sort_keys=True).encode() + (jpeg or b'')).hexdigest()
                if counter <= slot.frame_counter:
                    if counter == slot.frame_counter and digest == slot.frame_digest:
                        return False
                    self.fail(source, 'non_increasing_frame')
                    return False
                slot.frame_counter, slot.frame_digest = counter, digest
            if (source == 'camera' and slot.data is not None and data['source_stamp_ns']
                    and data['source_stamp_ns'] == slot.data['source_stamp_ns'] and jpeg == slot.jpeg):
                return False
            if source in JOINT_PORTS:
                # An identical ROS publication is not a fresh readout or command.
                if slot.data is not None and json.dumps(data, sort_keys=True) == json.dumps(slot.data, sort_keys=True):
                    return False
                stamp = stamp_ns(data['received_at'])
                previous_stamp = stamp_ns(slot.data['received_at']) if slot.data is not None else None
                age = data.get('receipt_age_ms')
                anchor = received - round(age * 1e6) if finite(age) and age >= 0 else None
                if stamp and stamp == previous_stamp and slot.receipt_anchor_ns is not None:
                    # Even a faulty repeated publisher cannot rejuvenate one readout.
                    if data['position_raw'] != slot.data['position_raw']:
                        self.fail(source, 'position_changed_without_new_receipt')
                        return False
                    anchor = min(anchor, slot.receipt_anchor_ns) if anchor is not None else None
                    if anchor is not None:
                        data['receipt_age_ms'] = (received - anchor) / 1e6
                elif stamp:
                    slot.feedback_seq += 1
                slot.receipt_anchor_ns = anchor
            slot.data, slot.jpeg, slot.received_ns = data, jpeg, received
            slot.stamp_ms = self.wall_clock() * 1000 - (now - received) / 1e6
            slot.seq += 1
            slot.error = ''
            self._revision += 1
            return True

    def _health(self, source, slot, now):
        age = (now - slot.received_ns) / 1e6 if slot.data is not None else None
        error = slot.error
        if age is not None and age < 0:
            error = 'local_clock_regressed'
        if error or slot.data is None:
            health = 'missing'
        elif source == 'yolo_json' and slot.data['status'] != 'ok':
            health, error = 'missing', 'upstream_status:' + slot.data['status']
        else:
            fresh, expiry = HEALTH_LIMITS_MS[source]
            health = 'ok' if age <= fresh else 'stale' if age <= expiry else 'missing'
        return dict(status=health, age_ms=max(0, age) if age is not None else None,
                    error=error, seq=slot.seq, source_epoch=slot.epoch or None,
                    transport_state=slot.transport_state, source_id=source,
                    stamp_ms=slot.stamp_ms, stamp_basis='host_receive_estimate',
                    received_monotonic_ns=slot.received_ns if slot.seq else None)

    def sources(self):
        with self._lock:
            now = self.clock_ns()
            result = {p: self._health(p, s, now) for p, s in self._slots.items()}
            result['scan'] = dict(status='missing', age_ms=None, error='not_configured')
            return freeze(result)

    def _joint(self, port, slot, now):
        from .joint_normalization import normalize_joint_state
        if slot.data is None:
            return dict(joint=JOINT_PORTS[port], feedback_valid=False,
                        position_raw={'state': 'unsupported' if port == 'joint_gripper' else 'unknown',
                                      'reason': 'no_position_feedback' if port == 'joint_gripper' else 'source_missing'},
                        receipt_age_ms=None, sensor_timestamp_available=False,
                        physical_stop_confirmed=False,
                        last_written_deg={'state': 'unknown', 'reason': 'source_missing'})
        result = normalize_joint_state(slot.data, source_epoch=slot.epoch,
                                       received_monotonic_ns=slot.received_ns,
                                       now_monotonic_ns=now, max_age_ms=500)
        arm = port != 'joint_gripper'
        raw_target, angle_target = slot.data['target_raw'], slot.data['target_deg']
        has_goal = bool(slot.data['goal_id'])
        result.update(source_feedback_valid=slot.data['feedback_valid'] is True,
                      feedback_seq=slot.feedback_seq,
                      state_age_ms=max(0, now - slot.received_ns) / 1e6,
                      control_enabled=slot.data['control_enabled'] is True,
                      motion_configured=slot.data['motion_configured'] is True,
                      driver_error=slot.data['error'],
                      target_raw=({'state': 'command', 'value': raw_target, 'unit': 'raw'}
                                  if arm and has_goal and type(raw_target) is int else
                                  {'state': 'unknown', 'reason': 'no_applicable_goal'}),
                      target_deg=({'state': 'command', 'value': angle_target, 'unit': 'pwm_deg'}
                                  if not arm and finite(angle_target) else
                                  {'state': 'unknown', 'reason': 'no_applicable_command'}))
        return result

    def _image(self, now):
        det, image = self._slots['yolo_json'], self._slots['yolo_jpg']
        health = self._health('yolo_jpg', image, now)
        metadata = dict(available=False, match='missing', lag_frames=None,
                        frame_id=None, stream_id=None, age_ms=health['age_ms'])
        if image.data is None or image.jpeg is None or health['status'] == 'missing':
            return metadata
        metadata.update(frame_id=image.data['frame_id'], stream_id=image.data['stream_id'])
        if det.data is None or det.data['status'] != 'ok' or image.data['stream_id'] != det.data['stream_id']:
            return metadata
        # A restart/rebind invalidates old JPEGs even if upstream counters persist.
        if image.received_ns < det.epoch_started_ns:
            return metadata
        image_frame = image.data['frame_id']
        if image_frame is None:
            return metadata
        lag = det.data['source_frame_id'] - int(image_frame.removeprefix('front-'))
        if lag >= 0:
            metadata.update(available=True, match='exact' if lag == 0 else 'lagged', lag_frames=lag)
        return metadata

    def snapshot(self, *, now_ns=None):
        with self._lock:
            if not any(s.data is not None for s in self._slots.values()):
                return None
            now = self.clock_ns() if now_ns is None else now_ns
            det = self._slots['yolo_json']
            health = {p: self._health(p, s, now) for p, s in self._slots.items()}
            objects = []
            if det.data and health['yolo_json']['status'] != 'missing' and det.data['status'] == 'ok':
                objects = [dict(o, age_ms=health['yolo_json']['age_ms'],
                                track_session='det:' + det.epoch) for o in det.data['objects']]
            return freeze(dict(snapshot_id=f'{self.session}:{self._revision}',
                               generated_monotonic_ns=now, objects=objects,
                               image=self._image(now),
                               joints={joint: self._joint(port, self._slots[port], now)
                                       for port, joint in JOINT_PORTS.items()},
                               sources={**health, 'scan': dict(status='missing', age_ms=None,
                                                              error='not_configured')}))

    def raw_frame(self):
        """Freeze the raw ROS camera packet and its identity under one lock."""
        with self._lock:
            slot = self._slots['camera']
            now = self.clock_ns()
            health = self._health('camera', slot, now)
            if health['status'] != 'ok' or not slot.jpeg:
                return None
            stamp = slot.data.get('source_stamp_ns')
            if not stamp:
                return None
            source_age_ms = (self.wall_clock() * 1e9 - stamp) / 1e6
            if not 0 <= source_age_ms <= HEALTH_LIMITS_MS['camera'][0]:
                return None
            identifier = f'rgb-{slot.epoch}-{slot.seq}'
            image = {'available': True, 'source': 'raw_camera', 'observation_id': identifier,
                     'source_epoch': slot.epoch, 'received_monotonic_ns': slot.received_ns,
                     'age_ms': max(source_age_ms, health['age_ms']),
                     'source_stamp_ns': stamp, 'frame_id': slot.data['header_frame_id'],
                     'stream_id': 'camera', 'sha256': hashlib.sha256(slot.jpeg).hexdigest()}
            observation = {'source_id': 'jetmax.camera.rgb', 'source_epoch': slot.epoch,
                           'observation_id': identifier, 'health': {'status': 'ok'},
                           'age_ms': image['age_ms'], 'data': {'image': dict(image)}}
            return observation, image, slot.jpeg

    def latest_jpeg(self):
        """Human preview only: never use this method to satisfy a frame reference."""
        with self._lock:
            now = self.clock_ns()
            for source in ('yolo_jpg', 'camera'):
                slot = self._slots[source]
                if slot.jpeg and self._health(source, slot, now)['status'] != 'missing':
                    return slot.jpeg
            return None

    def jpeg_for(self, stream_id, frame_id):
        """Only the latest retained annotated JPEG can satisfy an exact reference."""
        with self._lock:
            image = self._image(self.clock_ns())
            if (image['available'] and image['stream_id'] == stream_id
                    and image['frame_id'] == frame_id):
                return self._slots['yolo_jpg'].jpeg
            return None

    def capture(self):
        """Private adapter input, captured atomically; no mutable slot escapes."""
        with self._lock:
            now = self.clock_ns()
            return dict(session=self.session, revision=self._revision, now_ns=now,
                        snapshot=self.snapshot(now_ns=now),
                        image=self._image(now),
                        slots={p: dict(data=copy.deepcopy(s.data), received_ns=s.received_ns,
                                       seq=s.seq, epoch=s.epoch, error=s.error,
                                       publisher_id=s.identity[2] if s.identity else None)
                               for p, s in self._slots.items()},
                        joints={joint: self._joint(p, self._slots[p], now)
                                for p, joint in JOINT_PORTS.items()})
