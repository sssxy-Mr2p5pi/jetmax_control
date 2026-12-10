"""Compatibility import for the physical route used by JetMax experiment clients."""
from astrbot_ex.core.decision.backends.connection import ConnectionPool


class PhysicalRoutePool(ConnectionPool):
    def __init__(self):
        super().__init__(require_physical_route=True)
