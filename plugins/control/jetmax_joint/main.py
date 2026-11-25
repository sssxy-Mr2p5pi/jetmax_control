"""Joint execution through EX-managed ROS clients."""
from .jetmax_joint import JetMaxJointPlugin
from .primitive_provider import JointPrimitiveProvider


class Plugin(JetMaxJointPlugin):
    create_primitive_provider = staticmethod(JointPrimitiveProvider)
