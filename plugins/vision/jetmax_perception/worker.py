"""Isolated Gemini segmentation. Stdio keeps the full fixed-wrist mask protocol."""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

import contextlib
import sys

# Ultralytics can print a first-run banner. Stdio clients expect JSON only.
with contextlib.redirect_stdout(sys.stderr):
    from fixed_wrist import StationDetector, serve


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--stdio", action="store_true")
    mode.add_argument("--mailbox", type=Path)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    config = json.loads((here / "detector.json").read_bytes())
    config.update(device=args.device, weights_dir=str(here / "models"))
    if args.stdio:
        return serve(config)
    detector = StationDetector(config)
    folder = args.mailbox
    (folder / "ready").touch()
    while True:
        try:
            os.replace(folder / "request.npz", folder / "processing.npz")
        except FileNotFoundError:
            time.sleep(.01)
            continue
        with np.load(folder / "processing.npz", allow_pickle=False) as data:
            jpeg = data["image"].tobytes()
            meta = json.loads(data["metadata"].item())
        (folder / "processing.npz").unlink()
        result = detector.detect(dict(identity=meta["identity"], captured_ns=meta["captured_ns"],
                                      jpeg=base64.b64encode(jpeg).decode(), sha256=hashlib.sha256(jpeg).hexdigest()))
        # The lightweight subscription carries boxes. The planning pipe keeps masks.
        packet = dict(meta, **result, status="ok")
        packet["objects"] = [{key: value for key, value in obj.items() if key != "mask_png"}
                             for obj in result["objects"]]
        with (folder / "result.tmp").open("wb") as stream:
            np.savez(stream, packet=json.dumps(packet, allow_nan=False), jpeg=np.empty(0, dtype=np.uint8))
        os.replace(folder / "result.tmp", folder / "result.npz")


if __name__ == "__main__":
    main()
