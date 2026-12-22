"""Finger masks only. The standalone archive includes the common mask encoder."""
if __package__:
    from .frame_detector import HeadDetector
else:
    from frame_detector import HeadDetector


def create_detector(config):
    return HeadDetector(config, "pads")
