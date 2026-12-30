"""Orbbec SDK accessors for the Gemini publisher. No camera is opened on import."""
import numpy as np


def calibration(profile):
    k, d = profile.get_intrinsic(), profile.get_distortion()
    return dict(
        width=k.width,
        height=k.height,
        fx=k.fx,
        fy=k.fy,
        cx=k.cx,
        cy=k.cy,
        model=d.model.name,
        coeff=[getattr(d, v) for v in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")],
    )


def raw_depth(frame):
    return np.frombuffer(frame.get_data(), "<u2").reshape(
        frame.get_height(), frame.get_width()
    )


def video_profiles(pipe, sensor_type):
    profiles = pipe.get_stream_profile_list(sensor_type)
    return [profiles[i].as_video_stream_profile() for i in range(len(profiles))]
