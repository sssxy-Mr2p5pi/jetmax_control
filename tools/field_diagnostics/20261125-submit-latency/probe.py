"""Nano fake-only, one-gripper profiling. Run from the extracted candidate's root."""
import argparse
from functools import wraps
import json
import os
from pathlib import Path
import sys
import time

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path)
    args = parser.parse_args()
    sys.path.insert(0, os.path.abspath('experiments'))
    import fake_matrix
    from astrbot_ex.core.decision.service import DecisionService
    from astrbot_ex.core.decision.catalog import CapabilityCatalog
    from astrbot_ex.core.actions.dispatcher import ActionDispatcher
    from astrbot_ex.core.actions.service import ActionService
    from astrbot_ex.core.decision.goal_manager import GoalManager
    from astrbot_ex.core.decision.primitive_pipeline import PrimitivePipeline
    spans = []
    if args.trace:
        def instrument(cls, name):
            original = getattr(cls, name)
            key = f'{cls.__name__}.{name}'
            @wraps(original)
            def measured(*args, **kwargs):
                start = time.monotonic_ns()
                try:
                    return original(*args, **kwargs)
                finally:
                    spans.append((key, start, time.monotonic_ns()))
            setattr(cls, name, measured)
        for cls, names in (
            (DecisionService, '_submit_goal _step _validate_response _hard_start _apply build_snapshot _progress _poll_rows _process_control _versions _current_rows'),
            (CapabilityCatalog, 'snapshot'),
            (ActionDispatcher, '_start _check'),
            (GoalManager, 'submit status'),
            (ActionService, 'start'),
            (PrimitivePipeline, 'tick'),
        ):
            for name in names.split():
                instrument(cls, name)
    def cases():
        result = []
        for index in range(20):
            angle = (45, 75)[index % 2]
            action = fake_matrix.action('gripper', 'absolute', angle)
            result.append({'case_id': f'latency-{index+1:02}', 'stage': 'fake', 'joint': 'gripper',
                'text': f'将夹爪设置为{angle}度。', 'expected_phase': 'completed',
                'expected_action': action, 'fixture_action': action})
        return result
    fake_matrix.cases = cases
    fake_matrix.LIMITS = {'gripper': [45, 75]}
    sys.argv = ['fake_matrix', '--provider', 'fixture', '--group', 'A', '--domain', '197']
    try:
        return fake_matrix.main()
    finally:
        if args.trace:
            args.trace.write_text(json.dumps(spans))
if __name__ == '__main__':
    raise SystemExit(main())
