set -eu
pkg=$HOME/mixed722-escape-test
p=$pkg/probe
source_fixture=$HOME/mixed71_1_candidate/heldout/random-room/seed-3802
test ! -e "$p/seed-3802"
cp -a "$source_fixture" "$p/seed-3802"
python3 - "$p/seed-3802" "$HOME/mixed722-rotation/anchor-3802" <<'PY'
import yaml,json,sys,csv
from pathlib import Path
p,old=map(Path,sys.argv[1:])
stationary=list(csv.reader((old/'headings.csv').open()))[-1]
pose=list(map(float,stationary[1:4]));path=p/'scene.yaml';y=yaml.safe_load(path.read_text());y.update(start=pose,duration=28);path.write_text(yaml.safe_dump(y))
path=p/'scene.json';s=json.loads(path.read_text());s['robot_spawn']=s['robot_start_expected']=dict(zip(['x','y','yaw'],pose));path.write_text(json.dumps(s))
PY
export PYTHONPATH="$p/adapter:${PYTHONPATH:-}" OSP_ESCAPE_PROBE=1 OSP_ESCAPE_PROBE_ROOT="$p"
exec bash "$HOME/classroom-twin/code-v100/twin/trial.sh" "$p/seed-3802" "$HOME/mixed722-escape-backup0" "$p/native-run" 174 > "$p/probe.log" 2>&1
