"""Stage candidates .71.1 and .71.2 from the frozen .71 Gazebo workspace."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
PACKAGE = Path("src/osp_mission")
VERSIONS = ("1.5.2.71.1", "1.5.2.71.2")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def install(parent, destination, version=VERSIONS[0]):
    if version not in VERSIONS:
        raise ValueError("Unknown candidate version")
    parent = parent.resolve()
    destination = destination.resolve()
    if destination.exists() or destination.is_relative_to(parent):
        raise ValueError("Choose a new workspace outside the parent")
    manifest = json.loads((parent / "far_marker_manifest.json").read_text())
    if manifest["version"] != "1.5.2.71-far-marker":
        raise ValueError("This candidate requires Mixed 1.5.2.71")
    sources = json.loads((HERE / "parent_sources.json").read_text())
    for name, expected in sources.items():
        if digest(parent / PACKAGE / name) != expected:
            raise ValueError(f"Unexpected parent source: {name}")
    with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
        stage = Path(temp) / "workspace"
        for name in ("src", "frozen-config"):
            shutil.copytree(parent / name, stage / name,
                            ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        for path in [*parent.glob("*.json"), parent / "nav2_override.yaml"]:
            if path.is_file():
                shutil.copy2(path, stage / path.name)
        patches = ["candidate.patch"]
        if version == VERSIONS[1]:
            patches.append("verified_long_range.patch")
        for patch in patches:
            subprocess.run(["patch", "-p1", "--batch", "--fuzz=0", "-i", str(HERE / patch)],
                           cwd=stage / PACKAGE, check=True)
        info = {"version": version, "parent": manifest["version"],
                "sources": {name: digest(stage / PACKAGE / name) for name in sources}}
        (stage / f"mixed_71_{version.split('.')[-1]}_manifest.json").write_text(json.dumps(info, indent=2) + "\n")
        stage.rename(destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--version", choices=VERSIONS, default=VERSIONS[0])
    args = parser.parse_args()
    install(args.parent, args.destination, args.version)
