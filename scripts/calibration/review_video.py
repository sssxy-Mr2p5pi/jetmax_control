"""Export one review MP4 per camera. Original exposure keys stay in the frame index."""

import argparse
import base64
import hashlib
import json
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import cv2


def export(run, fps, ffmpeg):
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("invalid_review_fps")
    if any((run / name).exists() for name in ("camera1-review.mp4", "camera2-review.mp4", "video-index.json")):
        raise FileExistsError("review already exists")
    index = {}
    for camera in ("camera1", "camera2"):
        inputs = sorted(run.glob(f"*-{camera}.input.json"))
        if not inputs:
            continue
        records = []
        with tempfile.TemporaryDirectory(dir=run) as scratch:
            temp = Path(scratch)
            for i, path in enumerate(inputs):
                frame = json.loads(path.read_bytes())
                if frame["identity"]["camera_id"] != camera:
                    raise ValueError("source_camera_mismatch")
                raw = base64.b64decode(frame["jpeg"], validate=True)
                if hashlib.sha256(raw).hexdigest() != frame["sha256"]:
                    raise ValueError("source_frame_hash_mismatch")
                overlay = path.with_suffix("").with_suffix(".jpg")
                (temp / f"rgb-{i:06}.jpg").write_bytes(raw)
                (temp / f"overlay-{i:06}.jpg").symlink_to(overlay.resolve(strict=True))
                records.append(
                    dict(
                        index=i,
                        identity=frame["identity"],
                        captured_ns=frame.get("captured_ns"),
                        origin=frame["origin"],
                        sha256=frame["sha256"],
                    )
                )
            out = temp / "review.mp4"
            subprocess.run(
                [
                    ffmpeg,
                    "-loglevel",
                    "error",
                    "-framerate",
                    str(fps),
                    "-i",
                    str(temp / "rgb-%06d.jpg"),
                    "-framerate",
                    str(fps),
                    "-i",
                    str(temp / "overlay-%06d.jpg"),
                    "-filter_complex",
                    "hstack=inputs=2,pad=ceil(iw/2)*2:ceil(ih/2)*2",
                    "-c:v",
                    "libx264",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    str(out),
                ],
                check=True,
            )
            cap = cv2.VideoCapture(str(out))
            try:
                decoded = 0
                while cap.read()[0]:
                    decoded += 1
            finally:
                cap.release()
            if decoded != len(records):
                raise ValueError("video_frame_count_mismatch")
            dest = run / (camera + "-review.mp4")
            out.replace(dest)
            index[camera] = dict(
                video=dest.name,
                sha256=hashlib.sha256(dest.read_bytes()).hexdigest(),
                playback_fps=fps,
                frames=records,
            )
    if not index:
        raise ValueError("no_camera_frames")
    out = run / "video-index.json"
    tmp = out.with_suffix(".tmp")
    with tmp.open("x") as stream:
        json.dump(index, stream, indent=2, allow_nan=False)
    tmp.replace(out)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("run", type=Path)
    p.add_argument("--fps", type=float, default=2.0)
    p.add_argument("--ffmpeg", default=shutil.which("ffmpeg") or "ffmpeg")
    a = p.parse_args()
    export(a.run, a.fps, a.ffmpeg)
