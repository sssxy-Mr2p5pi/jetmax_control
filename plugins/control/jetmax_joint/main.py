"""Joint execution through EX-managed ROS clients."""
from .jetmax_joint import JetMaxJointPlugin
from .primitive_provider import JointPrimitiveProvider


class Plugin(JetMaxJointPlugin):
    worker_interval_s = 0.01

    create_primitive_provider = staticmethod(JointPrimitiveProvider)
