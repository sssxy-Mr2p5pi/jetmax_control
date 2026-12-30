"""Navigation uses the same versioned registry and checked execution scope as manipulation."""
from threading import RLock


class Plugin:
    worker_interval_s = 0.02

    def __init__(self, context):
        self.context = context
        self._lock = RLock()
        self._owner = self._extension = None

    def _get(self):
        with self._lock:
            extension = self.context.control_extension("jetmax")
            if self._extension is not extension:
                if self._owner:
                    self._owner.on_unload()
                self._owner = extension.create_navigation_owner(self.context)
                self._extension = extension
            return self._owner

    def jetmax_port_facts(self, action_id):
        return self._get().jetmax_port_facts(action_id)

    def jetmax_port_facts_for_entry(self, entry):
        return self._get().jetmax_port_facts_for_entry(entry)

    def on_action_command(self, command):
        return self._get().on_action_command(command)

    def on_worker_step(self):
        if self._owner:
            self._owner.on_worker_step()

    def on_action_cancel(self, command_id, reason):
        return bool(self._owner and self._owner.on_action_cancel(command_id, reason))

    def evaluate_step(self, *args):
        return self._get().evaluate_step(*args)

    def on_runtime_stop(self, reason="runtime_stop"):
        if self._owner:
            self._owner.on_runtime_stop(reason)

    def on_unload(self):
        if self._owner:
            self._owner.on_unload()
        self._owner = self._extension = None
