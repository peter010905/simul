"""Join two independent native workers and lock a finalist before blind evaluation."""
import argparse
import concurrent.futures
import json
from pathlib import Path
import shlex
import subprocess
import time
import traceback

from ledger import publish
from report import incident_groups, summary
from protocol import initial, job, locked_panel, save, select, with_challengers

HERE=Path(__file__).resolve().parent
ROOTS={'vm':'mixed73-suite','v100':'osp-twin/home/classroom-twin/mixed73-suite'}


def remote(host, command, payload=None):
    runner=(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8','milab-v100'] if host=='v100'
            else ['multipass','exec','osp-jazzy','--','bash','-c'])
    return subprocess.run(runner+[command],input=payload,text=True,check=True,capture_output=True,timeout=55).stdout


def fetch(host):
    root=ROOTS[host]
    return json.loads(remote(host,f'python3 {root}/ops/snapshot.py {root}'))


def deploy(host, plan):
    name=ROOTS[host]+'/ops/plan.json'
    # Send content as a command argument: multipass does not forward stdin on every backend.
    raw=json.dumps(plan,separators=(',',':'))
    cmd="from pathlib import Path; import sys; p=Path(sys.argv[1]); t=p.with_suffix('.next'); t.write_text(sys.argv[2]); t.replace(p)"
    remote(host,shlex.join(['python3','-c',cmd,name,raw]))


def effective(jobs):
    replaced={j['replaces'] for j in jobs if 'replaces' in j}
    return [j for j in jobs if j['seed'] not in replaced]


def wall_revision_supported(jobs, scores):
    # Require reproduction on the immediate parent, on fresh scored fixtures.
    cases=[]
    for j in jobs:
        r=scores.get(str(j['seed']),{})
        if (j['version']=='73.5' and not r.get('infra_error') and r.get('all_gates') is False
                and r.get('source_settings_sha256')==j['source_settings_sha256']
                and r.get('world_sha256')==j['world_sha256']
                and r.get('bottlenecks',{}).get('repeated_wall_runs')):
            cases.append(r)
    return len(cases)>=2 or any(not (r['strict_pass'] and r['raw_strict_pass']) for r in cases)


def lateral_revision_supported(jobs, scores):
    for j in jobs:
        if j['version'] not in ('73.6','73.7') or j['phase']!='development':
            continue
        r=scores.get(str(j['seed']),{})
        if (not r.get('infra_error') and r.get('strict_pass') is False
                and r.get('world_sha256')==j['world_sha256']
                and r.get('source_settings_sha256')==j['source_settings_sha256']
                and r.get('bottlenecks',{}).get('missed_strong_arrivals')):
            return True
    return False


def start_revision_supported(jobs, scores):
    for j in jobs:
        if j['version']!='73.9' or j['phase']!='development':
            continue
        r=scores.get(str(j['seed']),{})
        if (r.get('world_sha256')!=j['world_sha256'] or
                r.get('source_settings_sha256')!=j['source_settings_sha256']):
            continue
        starts=r.get('bottlenecks',{}).get('initial_rejected_decisions',[])
        early_gap=any(a==0 and b>5 for a,b in r.get('no_navigate_over_5_s',[]))
        if early_gap and sum(x['candidates']>0 and x['unknown_inside_departure_clearance'] for x in starts)>=2:
            return True
    return False


def integration_witnesses(jobs, scores):
    """Require actual use of each feature on a fresh successful parent mission."""
    witnesses={}
    for j in jobs:
        version=j['version']
        if version not in ('73.10','73.11','73.12') or j['phase']!='development':
            continue
        r=scores.get(str(j['seed']),{})
        if (not r.get('strict_pass') or not r.get('raw_strict_pass') or r.get('bumper_events')!=0
                or r.get('unexpected_ids')!=[] or r.get('elapsed_sim_s',float('inf'))>600.
                or r.get('source_settings_sha256')!=j['source_settings_sha256']
                or r.get('world_sha256')!=j['world_sha256']):
            continue
        info=r.get('bottlenecks',{})
        if version=='73.10':
            used=info.get('checked_start_dispatches',0)>0 and r.get('max_no_navigate_s',float('inf'))<=5.
        elif version=='73.11':
            used=(info.get('floor_depth') or {}).get('peak_cells',0)>0
        else:
            used=any(view.get('used_measured_normal') and view.get('expected_id')
                     and view.get('goal_face_incidence_deg',180)<=45.
                     and 'registered_before_next_choice_s' in view for view in info.get('named_views',[]))
        if used:
            witnesses.setdefault(version,j['seed'])
    return witnesses


def next_plan(plan, scores, fixtures):
    plan=with_challengers(plan,fixtures)
    jobs=effective(plan)
    additions=[]
    used={j['seed'] for j in plan}
    for j in jobs:
        r=scores.get(str(j['seed']),{})
        # Only a proven pre-observer launch failure earns a replacement.
        # Unexplained observer/scoring failures stay visible and block promotion.
        if not r.get('infra_error','').startswith(('Launcher exited','Nav2 bringup failed before mission start: follow_path discovery timeout')):
            continue
        for seed in range(730057,730089):
            if seed not in used and fixtures[str(seed)]['profile']==j['profile']:
                added=job(fixtures,seed,j['host'],j['version'],j['phase'])
                additions.append(dict(added,replaces=j['seed']))
                used.add(seed)
                break
    if additions:
        return plan+additions
    if (not any(j['phase']!='development' or j['version']=='73.6' for j in jobs)
            and wall_revision_supported(jobs,scores)):
        return plan+[job(fixtures,730113+i,('v100','vm')[(i+1)%2],'73.6','development') for i in range(8)]
    if (not any(j['phase']!='development' or j['version']=='73.8' for j in jobs)
            and any(j['version']=='73.6' for j in jobs) and lateral_revision_supported(jobs,scores)):
        return plan+[job(fixtures,730129+i,('v100','vm')[i%2],'73.8','development') for i in range(8)]
    if (not any(j['phase']!='development' or j['version']=='73.10' for j in jobs)
            and start_revision_supported(jobs,scores)):
        return plan+[job(fixtures,730145+i,('v100','vm')[i%2],'73.10','development') for i in range(8)]
    if (not any(j['phase']!='development' or j['version']=='73.13' for j in jobs)
            and len(integration_witnesses(jobs,scores))==3):
        return plan+[job(fixtures,730169+i,('v100','vm')[i%2],'73.13','development') for i in range(8)]
    if not any(j['phase']!='development' for j in jobs):
        finalist=select(jobs,scores)
        if finalist:
            return plan+locked_panel(fixtures,finalist)
    return plan


def run(store,public,once=False):
    store.mkdir(parents=True,exist_ok=True)
    public.mkdir(parents=True,exist_ok=True)
    fixtures=json.loads((HERE/'fixtures.json').read_text())
    ledger=store/'plan.json'
    if not ledger.exists():
        save(ledger,initial(fixtures))
    while True:
        try:
            with concurrent.futures.ThreadPoolExecutor(2) as pool:
                requests={h:pool.submit(fetch,h) for h in ROOTS}
                for h,request in requests.items():
                    try:
                        save(store/(h+'.json'),request.result())
                    except Exception as exc:
                        print(f'{h}: {exc}',flush=True)
            snapshots={h:json.loads((store/(h+'.json')).read_text()) for h in ROOTS if (store/(h+'.json')).exists()}
            plan=json.loads(ledger.read_text())
            scores={s:r for snap in snapshots.values() for s,r in snap['scores'].items()}
            # A user-selected frozen campaign keeps explicit assignments and
            # never reopens earlier challengers or automatically selects a version.
            frozen=store/'frozen-version.json'
            if frozen.is_file():
                lock=json.loads(frozen.read_text())
                if any(j['version']!=lock['version'] and str(j['seed']) not in scores for j in plan):
                    raise ValueError('Unfinished assignment violates the frozen policy version')
                proposed=plan
            else:
                proposed=next_plan(plan,scores,fixtures)
            if proposed!=plan:
                save(ledger,proposed)
                plan=proposed
            for h in ROOTS:
                ack=store/(h+'-dispatched.json')
                if not ack.exists() or json.loads(ack.read_text())!=plan:
                    deploy(h,plan)
                    save(ack,plan)
            for s,r in scores.items():
                save(public/(s+'-score.json'),r)
            replays={s:r for snap in snapshots.values() for s,r in snap.get('camera_replays',{}).items()}
            for s,r in replays.items():
                dest=public/(s+'-camera.json')
                if not dest.is_file():
                    save(dest,r)
            tracks={s:t for snap in snapshots.values() for s,t in snap['tracks'].items()}
            by_version=summary(plan,scores)
            small={s:{k:v for k,v in r.items() if k in ('strict_pass','raw_strict_pass','all_gates','elapsed_sim_s',
                       'freeze_pct','max_no_navigate_s','unexpected_ids','bumper_events','saved_ids','infra_error',
                       'saved_errors_m','version','profile','world_sha256','source_settings_sha256')} for s,r in scores.items()}
            save(public/'status.json',dict(updated=time.time(),jobs=plan,scores=small,tracks=tracks,
                incidents=incident_groups(scores,replays),
                hosts={h:v['live'] for h,v in snapshots.items()},camera_replays=sorted(replays),
                frozen_policy=lock if frozen.is_file() else None,
                planned=sum(j['version']==lock['version'] for j in plan) if frozen.is_file() else 8*len(by_version)+32,
                versions=by_version))
            try:
                publish(store/'results-worktree',scores,plan,by_version)
            except Exception as exc:
                print(f'Results publishing will retry: {exc}',flush=True)
                if all(str(j['seed']) in scores for j in effective(plan)):
                    raise
            if any(j['phase']=='blind' for j in plan) and all(str(j['seed']) in scores for j in effective(plan)):
                save(store/'panel-conclusion.json',dict(versions=by_version,
                     qualified=[v for v,s in by_version.items() if s['qualified']],
                     needs_followup=not any(v['qualified'] for v in by_version.values())))
                return
        except Exception:
            traceback.print_exc()
        if once:
            return
        time.sleep(18)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('store',type=Path)
    p.add_argument('public',type=Path)
    p.add_argument('--once',action='store_true')
    a=p.parse_args()
    run(a.store,a.public,a.once)
