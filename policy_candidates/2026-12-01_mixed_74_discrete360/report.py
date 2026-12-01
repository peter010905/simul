"""Join independent Gazebo receipts into a matched Mixed .73.20 / .74 matrix."""
import argparse
import json
from pathlib import Path

from stage import BASELINE

SEEDS = (3701, 3801, 3802, 730097, 730178, 730201, 730215, 730225, 730226, 730228, 730230)


def finite_max(errors):
    values = list(errors.values()) if isinstance(errors, dict) else (errors or [])
    return max((n for n in values if isinstance(n, (int, float))), default=None)


def receipt(score):
    return dict(strict_pass=score.get('strict_pass'), raw_strict_pass=score.get('raw_strict_pass'),
                elapsed_s=score.get('elapsed_sim_s'), distance_m=score.get('distance_m', score.get('path_m')),
                max_marker_error_m=finite_max(score.get('saved_errors_m')),
                freeze_pct=score.get('freeze_pct'), max_no_navigate_s=score.get('max_no_navigate_s'),
                bumper_events=score.get('bumper_events'), unexpected_ids=score.get('unexpected_ids'),
                source_hash=score.get('source_settings_sha256'), world_sha256=score.get('world_sha256'),
                actual_start=score.get('actual_start'), seed=score.get('seed'))


def load_run(directory, key, seed, expected):
    path = directory/f'{key}-{seed}-score.json'
    status = directory/f'{key}-{seed}.status'
    state = status.read_text().strip() if status.exists() else 'pending'
    if not path.is_file():
        return dict(status=state)
    score = receipt(json.loads(path.read_text()))
    if score['source_hash'] != expected or score['seed'] != seed:
        return dict(status='provenance_mismatch', score=score)
    return dict(status='scored', score=score)


def collect(directory, candidate, historical):
    rows = []
    for seed in SEEDS:
        control, guard = (load_run(directory,key,seed,expected) for key,expected in
                          (('baseline',BASELINE),('guard',candidate)))
        prior = historical.get(str(seed))
        comparable = None
        if control['status'] == guard['status'] == 'scored':
            a, b = control['score'], guard['score']
            comparable = bool(a['world_sha256'] and a['world_sha256'] == b['world_sha256'])
        rows.append(dict(seed=seed, baseline=control, guard=guard,
                         matching_world=comparable, historical=prior))
    return dict(baseline_source_hash=BASELINE, guard_source_hash=candidate,
                paired_runs=sum(r['matching_world'] is True for r in rows), runs=rows)


def table(report):
    def value(value, decimals=2):
        if isinstance(value, bool):
            return 'PASS' if value else 'FAIL'
        return format(value, f'.{decimals}f') if isinstance(value, float) else str(value) if value is not None else '—'
    rows = [
        '| Seed | Version | State | Strict | Raw | Time s | Travel m | Max error m | Freeze % | No goal s | Bumper | Wrong IDs |',
        '|---:|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|'
    ]
    for pair in report['runs']:
        for key, version in (('baseline','.73.20'),('guard','.74')):
            run = pair[key]
            s = run.get('score', {})
            ids = s.get('unexpected_ids')
            columns = [pair['seed'],version,run['status'],s.get('strict_pass'),s.get('raw_strict_pass'),
                       s.get('elapsed_s'),s.get('distance_m'),s.get('max_marker_error_m'),s.get('freeze_pct'),
                       s.get('max_no_navigate_s'),s.get('bumper_events'),
                       len(ids) if isinstance(ids, (dict,list)) else ids]
            rows.append('| '+' | '.join(value(v,3 if i==7 else 2) for i,v in enumerate(columns))+' |')
    return '\n'.join(rows)+'\n'


def write_atomic(path, value):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(value)
    temporary.replace(path)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('receipts',type=Path)
    parser.add_argument('candidate_hash')
    parser.add_argument('--historical',type=Path)
    parser.add_argument('--results',type=Path)
    parser.add_argument('--markdown',type=Path)
    options=parser.parse_args()
    history=json.loads(options.historical.read_text()) if options.historical else {}
    report=collect(options.receipts, options.candidate_hash, history)
    write_atomic(options.results or options.receipts/'results.json',json.dumps(report,indent=2)+'\n')
    if options.markdown:
        write_atomic(options.markdown,table(report))
