"""Install the continuous-lap candidate alongside a frozen Mixed .72 workspace."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
PACKAGE = Path('src/osp_mission')


def verify(stage, hashes):
    for name, digest in hashes.items():
        if hashlib.sha256((stage / PACKAGE / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f'Unexpected source in {name}')


def install(parent, output):
    parent, output = parent.resolve(), output.resolve()
    manifest = json.loads((parent / 'mixed_72_manifest.json').read_text())
    if manifest['version'] != '1.5.2.72' or output.exists() or output.is_relative_to(parent):
        raise ValueError('Expected an existing .72 and a new sibling destination')
    hashes = json.loads((HERE / 'sources.json').read_text())
    verify(parent, hashes['parent'])
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp) / 'workspace'
        for name in ('src', 'frozen-config'):
            shutil.copytree(parent/name, stage/name, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
        for f in (*parent.glob('*.json'), *parent.glob('*.yaml')):
            shutil.copy2(f, stage/f.name)
        subprocess.run(['patch','-p1','--batch','--fuzz=0','-i',str(HERE/'candidate.patch')],
                       cwd=stage / PACKAGE, check=True)
        verify(stage, hashes['candidate'])
        (stage / 'mixed_72_1_manifest.json').write_text(json.dumps({
            'version':'1.5.2.72.1', 'parent':manifest['version'], 'profile':manifest.get('profile', 'gazebo'),
            'sources':hashes['candidate']}, indent=2)+'\n')
        stage.rename(output)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('parent', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    install(args.parent, args.output)
