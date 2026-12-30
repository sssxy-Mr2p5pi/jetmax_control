"""Replay fixed-wrist captures with the JetMax detector. Never publish observations or actions."""

import argparse
import base64
import json
from pathlib import Path

import cv2
import numpy as np

from plugins.control.jetmax_basic_actions.motion.planner import Planner
from plugins.vision.jetmax_perception.fixed_wrist import StationDetector
from plugins.vision.jetmax_perception.station import observe, overlay

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "vision/jetmax-dual/deploy/fixed_wrist/workstation.json"


def replay(stream, output, detector, profile, limit=None):
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    count = 0
    with (output / "measurements.jsonl").open("x") as log:
        for line in stream:
            frame = json.loads(line)
            frame.update(origin="replay", validated_exposure=False)
            frame.pop("planner_socket", None)
            result = detector.detect(frame)
            measured = observe(frame, result, profile, planner_factory=Planner)
            measured.update(observation_only=True, motion_ready=False)
            jpeg = base64.b64decode(frame["jpeg"], validate=True)
            image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            name = f"{count:06d}-{frame['identity']['camera_id']}"
            if not cv2.imwrite(str(output / (name + ".jpg")), overlay(image, result, measured, frame, profile)):
                raise OSError("overlay_write_failed")
            (output / (name + ".json")).write_text(json.dumps(result, allow_nan=False))
            (output / (name + ".input.json")).write_text(json.dumps(frame, allow_nan=False))
            record = dict(frame=name, result=measured, inference_ms=result["elapsed_ms"])
            print(json.dumps(record, allow_nan=False), file=log, flush=True)
            count += 1
            if limit and count >= limit:
                break
    if not count:
        raise ValueError("empty_replay")
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=CONFIG)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--frames", type=int)
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error("--frames must be positive")
    cfg = json.loads(args.config.read_text())
    profile = json.loads(args.profile.read_text())
    cfg.update(weights_dir=args.weights, device=args.device,
               max_frame_age_ms=profile["fixed_wrist"].get("max_frame_age_ms", 200))
    detector = StationDetector(cfg)
    with args.replay.open("rb") as stream:
        replay(stream, args.output, detector, profile, args.frames)


if __name__ == "__main__":
    main()
