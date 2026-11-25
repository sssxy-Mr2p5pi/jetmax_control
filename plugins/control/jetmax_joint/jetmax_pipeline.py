"""Ordered primitive binding on EX's existing backend and control workers.

No ROS executor, hardware writer, physical-success evaluator or replay queue.
The ingress receipt log remains the durable duplicate-request authority.
"""
from __future__ import annotations

import copy
import uuid

from .jetmax_primitives import catalog, execution_params


class JetMaxPrimitivePipeline:
    def __init__(self, service, registry):
        self.service, self.registry = service, registry
        self.catalog = catalog()
        self.batch = None
        self.epoch = None
        self.backend = None
        self.index = 0
        self.phase = 'idle'
        self.reason = ''
        self.steps = []
        self.goal_id = None
        self.goal_revision = None
        self.owned_goals = set()
        self.binding = None

    @property
    def active(self):
        return self.phase in {'binding', 'ready', 'submitting', 'running', 'next'}

    def begin(self, batch):
        # Called with the service condition held, after ordinary ingress checks.
        self.batch, self.epoch, self.backend = batch, self.service.config_revision, self.service.backend
        self.index, self.phase, self.reason = 0, 'binding', ''
        self.steps, self.binding = [], None
        self.goal_id, self.goal_revision = None, None
        self.owned_goals.clear()

    def owns(self, goal):
        return goal is not None and goal.payload()['goal_id'] in self.owned_goals

    def cancel(self, reason):
        if self.active:
            self.phase, self.reason = 'canceled', reason
            for row in self.service._rows:
                if json_command(row).get('goal_id') == self.goal_id:
                    if self.steps:
                        self.steps[-1].update(command_id=row.command_id, state=row.status,
                                              result=copy.deepcopy(row.details))
                    if row.status in {'rejected', 'failed', 'unknown', 'timed_out'}:
                        self.phase = row.status
            self.service._primitive_request = None

    def _current(self, batch_id, index):
        return (self.active and self.batch is not None and self.batch.batch_id == batch_id
                and self.index == index and self.epoch == self.service.config_revision
                and self.backend is self.service.backend and not self.service._closed)

    def _observations(self):
        names = ['jetmax_joint.' + joint for joint in ('arm_base', 'arm_shoulder', 'arm_elbow', 'gripper')]
        return self.service.observations.snapshot(names)

    def _context(self):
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

    def bind_round(self, backend, batch_id, index):
        # This method runs only on DecisionService's existing backend worker.
        with self.service._condition:
            if not self._current(batch_id, index):
                return None
            segment, wire = self.batch.segments[index], self.batch.to_wire()
        try:
            observations, image, jpeg = self._context()
            bound = backend.bind_primitive(segment.text, observations, image, jpeg, batch=wire)
        except Exception as exc:
            with self.service._condition:
                if self._current(batch_id, index):
                    self.phase = 'failed'
                    self.reason = getattr(exc, 'code', type(exc).__name__)
                    self.steps.append({'segment_id': segment.segment_id, 'ordinal': segment.ordinal,
                                       'state': 'failed', 'reason': self.reason})
            raise
        with self.service._condition:
            if not self._current(batch_id, index):
                return None
            self.binding = bound
            self.phase = 'ready'
            self.steps.append({'segment_id': segment.segment_id, 'ordinal': segment.ordinal,
                               'state': 'bound', 'binding': copy.deepcopy(bound)})
            self.service._condition.notify_all()
        return bound

    def tick(self):
        # Only the control worker submits Goals; HTTP callbacks only fill fields.
        service = self.service
        with service._condition:
            if not self.active:
                return
            if self.epoch != service.config_revision or self.backend is not service.backend:
                self.cancel('configuration_changed')
                return
            if service.goals.phase == 'blocked':
                self.phase, self.reason = 'unknown', service.goals.reason
                return
            if self.phase == 'running':
                for row in service._rows:
                    command = json_command(row)
                    if command.get('goal_id') != self.goal_id:
                        continue
                    self.steps[-1].update(command_id=row.command_id, state=str(row.status),
                                          result=copy.deepcopy(row.details))
                    if row.status in {'rejected', 'failed', 'unknown', 'timed_out', 'canceled'}:
                        self.phase, self.reason = str(row.status), 'joint_execution_' + str(row.status)
                        return
                return  # Existing completion hook retires the Goal before next.
            if self.phase == 'next':
                if (service._instruction_running is None and service._backend_input is None
                        and service._backend_result is None and service._live_snapshot is None
                        and service._primitive_request is None and service._primitive_running is None):
                    service._primitive_request = (self.batch.batch_id, self.index)
                    self.phase = 'binding'
                    service._condition.notify_all()
                return
            if self.phase != 'ready':
                return
            if self.binding['state'] != 'ready':
                self.phase = 'needs_input'
                self.reason = self.binding['reason'] or 'missing_fields'
                self.steps[-1]['state'] = self.phase
                return
            if service.mode != 'execute' or service.actions.control_mode != 'decision':
                self.phase, self.reason = 'bound', 'execution_disabled'
                return
            segment = self.batch.segments[self.index]
            observation = next((o for o in self._observations()
                                if o['source_id'] == 'jetmax_joint.' + self.binding['joint']), None)
            try:
                params = execution_params(self.binding, observation)
                self.goal_id = 'primitive-' + uuid.uuid4().hex
                self.owned_goals.add(self.goal_id)
                self.phase = 'submitting'
                action = self.binding['action_id']
                receipt = service.submit_goal({
                    'schema_version': 1, 'request_id': 'primitive-' + uuid.uuid4().hex,
                    'ex_session': self.batch.ex_session, 'task_id': self.batch.plan_id,
                    'step_id': segment.segment_id, 'goal_id': self.goal_id,
                    'goal_text_en': 'Execute this one bound joint primitive once: ' + segment.text,
                    'allowed_actions': [action], 'parameters': {action: params},
                    'completion': {'required_success_actions': [action]},
                    'lease_ms': 60000, 'expected_revision': service.goals.revision,
                })
                self.goal_revision = receipt['revision']
                self.steps[-1].update(state='submitted', goal_id=self.goal_id,
                                      goal_revision=self.goal_revision, execution_params=params,
                                      receipt=receipt)
                self.phase = 'running'
            except Exception as exc:
                self.phase, self.reason = 'rejected', getattr(exc, 'code', str(exc))
                self.steps[-1].update(state='rejected', reason=self.reason)

    def complete(self, goal, epoch, summary):
        """Consume the existing lower-result completion; no success evaluator."""
        service = self.service
        with service._condition:
            if not self.owns(goal) or not service.goals.finish_stopped(goal, epoch):
                return False
            commands = []
            for row in service._rows:
                if json_command(row).get('goal_id') == goal.payload()['goal_id']:
                    commands.append({'command_id': row.command_id, 'status': str(row.status),
                                     'details': copy.deepcopy(row.details)})
            step = next((s for s in self.steps if s.get('goal_id') == goal.payload()['goal_id']), None)
            if step is not None:
                step.update(state=summary['status'], commands=commands,
                            result_scope='joint_control', task_success_verified=False)
            if not self.active:
                return True
            if summary['status'] != 'succeeded':
                self.phase, self.reason = summary['status'], summary.get('reason_code', '')
            elif self.index + 1 == len(self.batch.segments):
                self.phase, self.reason = 'completed', ''
            else:
                self.index += 1
                self.binding = None
                self.phase = 'next'
            service._condition.notify_all()
            return True

    def status(self):
        with self.service._lock:
            return {'phase': self.phase, 'reason': self.reason,
                    'batch_id': self.batch.batch_id if self.batch else None,
                    'plan_id': self.batch.plan_id if self.batch else None,
                    'profile_status': 'pending', 'vision_default': True,
                    'missing_image_behavior': 'continue', 'task_success_verified': False,
                    'steps': copy.deepcopy(self.steps)}


def json_command(row):
    import json
    return json.loads(row.canonical_command)['command']
