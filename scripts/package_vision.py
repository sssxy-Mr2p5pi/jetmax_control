"""Package either vision provider using local, hash-checked weights only."""
import argparse
import hashlib
import json
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

VISION = Path(__file__).resolve().parents[1] / "plugins/vision"


PLUGINS = ("yolo", "jetmax_gripper_yolo")


def package_vision(destination, weights, *, plugin=None):
    if plugin is not None and plugin not in PLUGINS:
        raise ValueError("unknown_detector")
    destination.mkdir(parents=True, exist_ok=True)
    for name in ((plugin,) if plugin else PLUGINS):
        src = VISION / name
        files = {f.name: f for f in src.iterdir() if f.suffix in {".py", ".md", ".txt", ".json"}}
        if name == "yolo":
            files["models/manifest.json"] = src / "models/manifest.json"
            specs = [json.loads(files["models/manifest.json"].read_bytes())]
        else:
            config = json.loads(files["detector.json"].read_bytes())
            specs = [config["pads"]]
            for shared in ("frame_detector.py", "packet_builder.py"):
                files[shared] = VISION / "yolo" / shared
        for spec in specs:
            path = weights / spec["file"]
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != spec["sha256"]:
                raise ValueError("missing or mismatched weight: " + str(path))
            files["models/" + path.name] = path
        out = destination / (name + ".zip")
        with ZipFile(out, "w", compression=ZIP_DEFLATED) as archive:
            for relative, source in sorted(files.items()):
                archive.write(source, relative)
        yield out


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--plugin", choices=PLUGINS, help="Build only the selected detector")
    args = parser.parse_args()
    for bundle in package_vision(args.out, args.weights, plugin=args.plugin):
        print(bundle)
