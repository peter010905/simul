#!/usr/bin/env bash
# Run a frozen candidate against an existing fixture under the corrected observer.
set -euo pipefail
original=$(realpath "${OSP_ORIGINAL_TRIAL:?Set the original native trial script path}")
here=$(cd "$(dirname "$0")" && pwd)
scratch=$(mktemp -d)
trap 'rm -r "$scratch"' EXIT
ln -s "$(dirname "$original")/follower.py" "$scratch/follower.py"
export OSP_RECOVERY_OBSERVER="$here/observer_after_registration.py"
python3 - "$original" "$scratch/trial.sh" <<'PY'
from pathlib import Path
import sys
original, output = map(Path, sys.argv[1:])
text = original.read_text()
line = 'python3 -u "$team/tools/team_sim/observer.py"'
if text.count(line) != 1:
    raise ValueError('Expected one native observer entry point')
output.write_text(text.replace(line, 'python3 -u "$OSP_RECOVERY_OBSERVER" "$team/tools/team_sim/observer.py"'))
PY
bash "$scratch/trial.sh" "$@"
