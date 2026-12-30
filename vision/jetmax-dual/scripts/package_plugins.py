"""Compatibility entry point for the shared Control packager."""
from pathlib import Path
from runpy import run_path

_packager = run_path(str(Path(__file__).resolve().parents[3] / "scripts/package_plugins.py"))
package_plugins = _packager["package_plugins"]
PLUGINS = _packager["PLUGINS"]
runtime_files = _packager["runtime_files"]


if __name__ == "__main__":
    _packager["main"]()
