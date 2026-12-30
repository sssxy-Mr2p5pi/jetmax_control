"""Capture configuration only. Image acquisition and validation belong to the vision actor."""
import os
from pathlib import Path
from . import frame_age_ms


def boot_id():
    # Real observations are only shared across processes on Linux.
    if os.name == "nt":
        return None
    return Path("/proc/sys/kernel/random/boot_id").read_text().strip()


class ReadingSource:
    def __init__(self, directory, profile):
        self.directory = Path(directory)
        self.profile = profile
        self.max_age_ms = frame_age_ms(profile)
