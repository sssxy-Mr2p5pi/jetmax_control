"""Source checkout uses the common encoder. The ZIP contains its own copy."""
from plugins.vision.yolo.frame_detector import HeadDetector, serve

__all__ = ["HeadDetector", "serve"]
