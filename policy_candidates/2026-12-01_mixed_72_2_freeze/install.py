"""Create a verified Mixed .72.2 workspace alongside the frozen .72.1 parent."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


HERE = Path(__file__).resolve().parent
PACKAGE = Path("src/osp_mission")


def verify(stage, sources):
    for name, digest in sources.items():
        if hashlib.sha256((stage / PACKAGE / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"Unexpected bytes in {name}")


def install(parent, output, first_validation=False):
    parent, output = parent.resolve(), output.resolve()
    manifest = json.loads((parent / "mixed_72_1_manifest.json").read_text())
    if manifest["version"] != "1.5.2.72.1" or output.exists() or output.is_relative_to(parent):
        raise ValueError("Expected a frozen .72.1 parent and a new sibling destination")
    sources = json.loads((HERE / "sources.json").read_text())
    verify(parent, sources["parent"])
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp) / "workspace"
        for name in ("src", "frozen-config"):
            shutil.copytree(parent / name, stage / name, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        for file in (*parent.glob("*.json"), *parent.glob("*.yaml")):
            shutil.copy2(file, stage / file.name)
        subprocess.run(["patch", "--batch", "--fuzz=0", "-p1", "-i", str(HERE / "candidate.patch")],
                       cwd=stage / PACKAGE, check=True)
        verify(stage, sources["candidate"])
        if not first_validation:
            subprocess.run(["patch", "--batch", "--fuzz=0", "-p1", "-i", str(HERE / "dwell_handoff.patch")],
                           cwd=stage / PACKAGE, check=True)
            sources["candidate"].update(json.loads((HERE / "handoff_sources.json").read_text()))
            verify(stage, sources["candidate"])
        (stage / "mixed_72_2_manifest.json").write_text(json.dumps({
            "version": "1.5.2.72.2", "parent": manifest["version"],
            "profile": manifest.get("profile", "gazebo"), "sources": sources["candidate"],
        }, indent=2) + "\n")
        stage.rename(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--first-validation", action="store_true", help="Reproduce the initial three-run benchmark")
    args = parser.parse_args()
    install(args.parent, args.output, args.first_validation)
