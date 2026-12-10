"""Joint execution through EX-managed ROS clients."""
from .jetmax_joint import JetMaxJointPlugin
from .primitive_provider import JointPrimitiveProvider


class Plugin(JetMaxJointPlugin):
    def create_primitive_provider(self, observations, registry):
        return JointPrimitiveProvider(observations, registry, self)
