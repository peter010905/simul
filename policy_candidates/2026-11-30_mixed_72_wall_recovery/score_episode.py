"""Read-only post-run scoring. The simulator, planner and detector never import this file."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path


def score(root):
    d=json.loads((root/'metrics.json').read_text())
    scene=json.loads((root/'scene.json').read_text())
    provenance=json.loads((root/'provenance.json').read_text())
    truth={t['id']:(t['x'],t['y']) for t in scene['targets']}
    align=d.get('world_from_map_initial_alignment')
    saved=list((root/'native').glob('*/markers.csv'))
    csv_ids=set()
    errors={}
    if len(saved)==1 and align:
        r=align['rotation']
        x0,y0=align['translation']
        for row in csv.DictReader(saved[0].open()):
            i,x,y=int(row['id']),float(row['x']),float(row['y'])
            if i in csv_ids: raise ValueError(f'Duplicate saved marker ID {i}')
            csv_ids.add(i)
            if i in truth:
                errors[str(i)]=math.dist(truth[i],(x0+r[0][0]*x+r[0][1]*y,y0+r[1][0]*x+r[1][1]*y))
    # Also check transient registrations, even if withdrawn before the final targets array.
    ever=set(map(int,d['registered_s'])) | set(d.get('unexpected_ids',[]))
    within=d['registered_and_within_s']
    proof=d.get('sensor_verified_at_s',{})
    deadline=600.
    exactly=set(truth)==csv_ids==set(d['final_ids']) and len(truth)==3
    verified=(set(truth)==set(map(int,within))==set(map(int,proof)) and
              all(d['registered_s'][k] <= v <= deadline for k,v in within.items()) and
              all(t <= deadline for t in proof.values()))
    strict=(bool(d['strict_success']) and exactly and verified and ever<=set(truth) and
            max(errors.values(),default=math.inf)<=.25 and d['bumper_events']==0 and
            d['elapsed_sim_s']<=deadline+.001)
    return dict(seed=scene['seed'],workspace=provenance['workspace'],world_sha256=d['world_sha256'],
                source_settings_sha256=provenance['source_settings_sha256'],
                strict_pass=strict,observer_strict=d['strict_success'],reason=d['reason'],
                elapsed_sim_s=d['elapsed_sim_s'],path_m=d['path_length_m'],expected_ids=sorted(truth),
                registered_s=d['registered_s'],near_after_registration_s=within,onboard_proof_s=proof,
                saved_ids=sorted(csv_ids),saved_errors_m=errors,judge_errors_m=d['marker_position_errors_m'],
                unexpected_ids=sorted(ever-set(truth)),bumper_events=d['bumper_events'],
                metrics_sha256=hashlib.sha256((root/'metrics.json').read_bytes()).hexdigest())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode',type=Path)
    print(json.dumps(score(parser.parse_args().episode),indent=2,allow_nan=False))
