"""Build reproducible, disabled EX plugin archives from the JetMax device packages."""
from argparse import ArgumentParser
import json
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

ROOT = Path(__file__).resolve().parents[1]
PLUGINS = (
    "perception/worldstate",
    "vision/jetmax_perception",
    "decision/jetmax_verifier",
    "control/jetmax_joint",
    "control/jetmax_navigation",
    "control/jetmax_basic_actions",
)
ROOT_FILES = {
    "plugin.json", "config.schema.json", "detector.json", "dashboard.html",
    "guide.md", "primitives.json", "primitives.md", "requirements.txt", "ULTRALYTICS_LICENSE.txt",
}


def runtime_files(source):
    """Select code and declarative resources. Never copy settings, weights or evidence."""
    for path in sorted(source.rglob("*")):
        rel = path.relative_to(source)
        if path.is_symlink():
            raise ValueError(f"symlink in plugin source: {rel}")
        if not path.is_file() or any(part.startswith(".") for part in rel.parts):
            continue
        if path.name in {"config.json", "structured.py"}:
            continue  # Instance settings and the retired joint binding.
        if len(rel.parts) == 1 and path.name in ROOT_FILES:
            yield path
        elif rel.parts[0] == "resources" and path.suffix in {".json", ".md"}:
            yield path
        elif (len(rel.parts) == 1 or rel.parts[0] in {"language", "motion"}) and (
                path.suffix == ".py" and not path.name.startswith("test_")):
            yield path


def package_plugins(destination):
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    plan = []
    for folder in PLUGINS:
        source = ROOT / "plugins" / folder
        if source.resolve() != source:
            raise ValueError(f"indirect plugin path: {folder}")
        files = list(runtime_files(source))
        spec = json.loads((source / "plugin.json").read_bytes())
        if (spec["id"] != source.name or spec.get("enabled_default") is not False
                or spec["entry"] != "main.py" or source / "main.py" not in files):
            raise ValueError(f"unexpected or enabled plugin: {folder}")
        target = destination / (source.name + ".zip")
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        plan.append((source, target, files))

    # Check all targets before writing. Exclusive creation also protects
    # against a concurrent build starting after the preflight check.
    for source, target, files in plan:
        with ZipFile(target, "x") as archive:
            for path in files:
                info = ZipInfo(path.relative_to(source).as_posix())
                info.external_attr = 0o100644 << 16
                archive.writestr(info, path.read_bytes(), compress_type=ZIP_DEFLATED)
        yield target


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "dist")
    for path in package_plugins(parser.parse_args().out):
        print(path)


if __name__ == "__main__":
    main()
