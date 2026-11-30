"""Score the whole observer interval including startup, stationary tasks and terminal gaps."""
import argparse
import csv
import importlib.util
import json
from pathlib import Path
import re

import numpy as np


def clocks(root):
    t = {int(r['frame']):float(r['elapsed_sim_s']) for r in csv.DictReader((root/'frames.csv').open())}
    if (root/'frame-mtime.txt').exists():
        rows = (line.split() for line in (root/'frame-mtime.txt').read_text().splitlines())
        samples = [(float(epoch),t[int(Path(name).stem)]) for name,epoch in rows if int(Path(name).stem) in t]
    else:
        samples = [((root/'camera'/f'{i:05d}.jpg').stat().st_mtime, val) for i,val in t.items()]
    epochs, secs = np.array(sorted(samples)).T
    return lambda epoch: float(np.interp(epoch,epochs,secs))


def movement(root, end, start=0.):
    h = np.atleast_2d(np.genfromtxt(root/'headings.csv',delimiter=',',skip_header=1))
    h = h[np.isfinite(h).all(axis=1)]
    dt = np.diff(h[:,0])
    use = dt > 1e-8
    interval = np.maximum(0., np.minimum(end,h[1:,0])-np.maximum(start,h[:-1,0]))
    yaw_delta = (np.diff(h[:,3])+np.pi)%(2*np.pi)-np.pi
    still = ((np.linalg.norm(np.diff(h[:,1:3],axis=0),axis=1)<.02*dt) & (abs(yaw_delta)<.10*dt) & use)
    frozen = float(interval[still].sum())
    fractions = interval[use] / dt[use]
    return dict(freeze_s=frozen, freeze_pct=100*frozen/(end-start) if end>start else 0.,
                pose_covered_s=float(interval[use].sum()), sampled_until=float(h[-1,0]),
                distance_m=float(np.linalg.norm(np.diff(h[:,1:3],axis=0)[use],axis=1) @ fractions),
                absolute_rotation_rad=float(abs(yaw_delta[use]) @ fractions))


def registered_pose_witnesses(root, result):
    """Search the original pose stream strictly at or after registration, with no time margin."""
    poses=np.atleast_2d(np.genfromtxt(root/'headings.csv',delimiter=',',skip_header=1))
    scene=json.loads((root/'scene.json').read_text())
    out={}
    for target in scene['targets']:
        key=str(target['id'])
        if key not in result['registered_s']:
            continue
        d=np.linalg.norm(poses[:,1:3]-[target['x'],target['y']],axis=1)
        eligible=np.flatnonzero((poses[:,0]>=result['registered_s'][key]) &
                                (poses[:,0]<=min(600.,result['elapsed_sim_s'])) & (d<=1.5))
        if len(eligible):
            i=eligible[0]
            out[key]=dict(sim_s=float(poses[i,0]),distance_m=float(d[i]))
    return out


def actions(root, end):
    align = clocks(root)
    logs = list((root/'ros_logs').glob('bt_navigator_*.log'))
    if len(logs)!=1:
        raise ValueError('Expected one bt_navigator clock stream')
    begin = None
    intervals = []
    for line in logs[0].read_text().splitlines():
        m = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: (.+)',line)
        if not m:
            continue
        stamp = min(end,max(0.,align(float(m[1]))))
        if 'Begin navigating' in m[2]:
            if begin is not None:
                intervals.append((begin,stamp,'preempted'))
            begin=stamp
        elif begin is not None and re.search('Goal (succeeded|canceled|failed|aborted)|Navigation failed',m[2],re.I):
            intervals.append((begin,stamp,m[2]))
            begin=None
    if begin is not None:
        intervals.append((begin,end,'active_at_end'))
    cursor=0.
    gaps=[]
    for start,stop,_ in intervals:
        if start>cursor:
            gaps.append((cursor,start))
        cursor=max(cursor,stop)
    if end>cursor:
        gaps.append((cursor,end))
    gap=max(gaps,key=lambda g:g[1]-g[0],default=(0.,0.))
    log=(root/'launch.log').read_text(errors='replace')
    delta=[]
    ack=next(json.loads(l)['sim'] for l in (root/'events.jsonl').read_text().splitlines() if json.loads(l)['event']=='start_ack')
    for m in re.finditer(r'\[(\d+\.\d+)\] \[diffdrive_controller\]: [^\n]*?\(timestamp ([\d.]+)\)[^\n]*?current time by ([\d.]+) seconds',log):
        epoch,stamp,age=map(float,m.groups())
        observation=stamp+age-ack
        if .3<observation<end-.3:
            delta.append(abs(align(epoch)-observation))
    resume=[]
    recovered_walls=[]
    interrupted=None
    reason=None
    sent_again=False
    for m in re.finditer(r'\[(\d+\.\d+)\] \[mission\]: (Wall lap result status=\d+ resume=\w+ entered=\w+ stops=\d+|Resuming nav after sensor recovery|Cancel nav: [a-z0-9_]+|Navigation goal \([^\n]+)',log):
        t=round(align(float(m[1])),3)
        msg=m[2]
        if msg.startswith('Navigation goal '):
            interrupted=None
            sent_again=False
            continue
        if msg.startswith('Cancel nav:'):
            reason=msg.split(': ',1)[-1]
        elif 'status=5 resume=True' in msg:
            interrupted=dict(cancel_s=t,reason=reason,stops_before=int(msg.split('stops=')[1]))
            sent_again=False
        elif msg=='Resuming nav after sensor recovery' and interrupted:
            interrupted['reissued_s']=t
            sent_again=True
        elif msg.startswith('Wall lap result'):
            if interrupted and sent_again and 'status=4' in msg:
                recovered_walls.append(dict(**interrupted,arrival_s=t,entered_wall='entered=True' in msg,
                                            stops_after=int(msg.split('stops=')[1])))
            interrupted=None
            sent_again=False
        resume.append(dict(t=t,message=msg))
    return dict(navigate_goals=len(intervals),max_no_navigate_s=gap[1]-gap[0],longest_gap_s=gap,
                no_navigate_over_5_s=[(round(a,3),round(b,3)) for a,b in gaps if b-a>5.],
                clock_crosscheck_n=len(delta), clock_abs_error_p95_s=float(np.quantile(delta,.95)) if delta else None,
                wall_lap_events=resume, recovered_wall_successes=recovered_walls)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('--scorer',type=Path,default=Path(__file__).resolve().parents[1]/
                   '2026-11-30_mixed_72_wall_recovery'/'score_episode.py')
    p.add_argument('--live', action='store_true', help='Provisional figures through the last recorded pose')
    args=p.parse_args()
    if args.live:
        end=float((args.root/'headings.csv').read_text().splitlines()[-1].split(',')[0])
        result=dict(provisional=True,elapsed_sim_s=end)
    else:
        spec=importlib.util.spec_from_file_location('original_strict',args.scorer)
        scorer=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(scorer)
        result=scorer.score(args.root)
        end=result['elapsed_sim_s']
        poses=registered_pose_witnesses(args.root,result)
        result['raw_registered_pose_witness']=poses
        expected=set(map(str,result['expected_ids']))
        result['raw_strict_pass']=bool(result['observer_strict'] and len(expected)==3 and
            set(poses)==expected==set(map(str,result['saved_ids']))==set(result['saved_errors_m']) and
            set(result['onboard_proof_s'])==expected and all(0<=t<=600 for t in result['onboard_proof_s'].values()) and
            max(result['saved_errors_m'].values())<=.25 and not result['unexpected_ids'] and
            not result['bumper_events'] and end<=600.001)
    result.update(movement(args.root,end),**actions(args.root,end))
    a,b=result['longest_gap_s']
    result['longest_gap_motion']=movement(args.root,b,start=a)
    print(json.dumps(result,indent=2,allow_nan=False))
