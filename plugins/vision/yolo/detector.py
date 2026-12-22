"""General instance segmentation for a frame supplied by the capture process."""
from .frame_detector import HeadDetector


def create_detector(config):
    return HeadDetector(config, "general")
