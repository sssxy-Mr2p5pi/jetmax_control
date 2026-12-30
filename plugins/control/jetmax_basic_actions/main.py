"""Manipulation owner and optional backwards-compatible JetMax control endpoint."""
from .language.owners import ActionOwner


class Plugin(ActionOwner):
    worker_interval_s = 0.01

    def on_enable(self):
        from .adapter import install
        host = getattr(self.context, "control_extensions", None)
        if host is None:
            raise RuntimeError("control_extensions_unavailable")
        host.attach(self, "jetmax", install)

    def on_disable(self):
        host = getattr(self.context, "control_extensions", None)
        if host:
            host.detach(self, "jetmax")

    def on_unload(self):
        self.on_disable()
        super().on_unload()
