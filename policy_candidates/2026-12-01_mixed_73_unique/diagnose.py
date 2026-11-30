"""Evaluator-only attribution of costly selected goals and stops. Never imported by the policy."""
from collections import Counter
import json
import math
from pathlib import Path
import re

import numpy as np

from contact_geometry import contacts
from start_evidence import rejected_start
from bt_evidence import summarize as planner_evidence


def rows(path):
    if not path.exists():
        return []
    return [json.loads(l) for l in path.read_text().splitlines() if l.strip()]


def freeze_spells(h):
    dt=np.diff(h[:,0])
    w=(np.diff(h[:,3])+np.pi)%(2*np.pi)-np.pi
    slow=(dt>0)&(np.linalg.norm(np.diff(h[:,1:3],axis=0),axis=1)<.02*dt)&(np.abs(w)<.10*dt)
    edges=np.flatnonzero(np.diff(np.r_[False,slow,False].astype(int)))
    return [(float(h[i,0]),float(h[j,0]),h[i,1:3].round(3).tolist())
            for i,j in edges.reshape((-1,2)) if h[j,0]-h[i,0]>=2.]


def transformed(decision, point, world):
    a=world[3]-decision['heading']
    c,s=math.cos(a),math.sin(a)
    return world[1:3]+np.array([[c,-s],[s,c]])@(np.asarray(point[:2])-decision['robot'])


def surface_distance(point,box):
    a=box['yaw']
    c,s=math.cos(a),math.sin(a)
    p=np.array([[c,s],[-s,c]])@(point-np.array([box['x'],box['y']]))
    half=.5*np.array([box['sx'],box['sy']])
    return float(np.linalg.norm(np.maximum(abs(p)-half,0.)))


def box_surface_choices(choices, decisions, poses, boxes, targets, registration):
    """Attribute explicit interior goals to unique physical boxes after the episode."""
    # The scene generator stores its movable obstacles here. Wall-attached prints
    # have no matching obstacle name and are outside this measurement.
    attached = {target['attached_to']: ident for ident, target in targets.items()
                if target['attached_to'] in boxes}
    tally = {str(ident): {'before_registration': [], 'after_registration': []}
             for ident in attached.values()}
    attempted = synchronized = unique_boxes = 0
    for row in choices:
        if row.get('kind') != 'interior_surface' or row.get('surface') is None:
            continue
        attempted += 1
        stamp = round(row['elapsed'], 3)
        if stamp not in decisions or not len(poses):
            continue
        pose = poses[np.argmin(abs(poses[:, 0] - stamp))]
        if abs(pose[0] - stamp) > .30:
            continue
        synchronized += 1
        surface = transformed(decisions[stamp], row['surface'], pose)
        matches = [name for name, box in boxes.items() if surface_distance(surface, box) <= .15]
        if len(matches) != 1:
            continue
        unique_boxes += 1
        ident = attached.get(matches[0])
        if ident is None:
            continue
        phase = 'after_registration' if registration.get(ident, math.inf) < stamp else 'before_registration'
        tally[str(ident)][phase].append(stamp)
    return dict(interior_goals=attempted, synchronized=synchronized, unique_box_goals=unique_boxes,
                by_marker=tally)


def wall_runs(choices, end, registration):
    result=[]
    start=None
    count=0
    for r in [*choices,dict(elapsed=end)]:
        t=r['elapsed']
        if (r.get('reason')=='wall_box_gain_per_second' and r.get('kind')=='wall_surface'
                and r.get('available',{}).get('interior',0)>=3):
            if start is None:
                start=t
            count+=1
            continue
        if start is not None:
            if count>=3 and t-start>=45 and not any(start<=v<t for v in registration.values()):
                result.append(dict(start=round(start,3),end=round(t,3),duration=round(t-start,3),selections=count))
            start=None
            count=0
    return result


def missed_strong_arrivals(root, choices, goals, registration):
    requests=[]
    for r in choices:
        ident=r.get('bearing_advance_id')
        t=round(r['elapsed'],3)
        if r.get('bearing_tier')=='strong' and r.get('bearing_pixels',0)>=10 and ident not in registration and t in goals:
            requests.append((t,ident,goals[t]))
    if not requests:
        return []
    from evaluate import clocks
    align=clocks(root)
    log=next((root/'ros_logs').glob('bt_navigator_*.log'))
    active=None
    evidence=[]
    for line in log.read_text(errors='replace').splitlines():
        m=re.search(r'\[([0-9.]+)\] \[bt_navigator\]: (.*)',line)
        if not m:
            continue
        msg=m[2]
        if 'Begin navigating' in msg:
            active=None
            xy=re.search(r' to \(([-+\d.]+), ([-+\d.]+)\)',msg)
            if xy is not None:
                t=align(float(m[1]))
                matches=[(dt,ident,goal) for dt,ident,goal in requests if -.15<=t-dt<=2 and
                         math.dist(goal[:2],(float(xy[1]),float(xy[2])))<.15]
                if matches:
                    dt,ident,goal=max(matches,key=lambda x:x[0])
                    active=dict(id=ident,decision_s=dt,nav_begin_s=round(t,3),goal_map=goal[:2])
        elif 'Goal succeeded' in msg and active:
            evidence.append(dict(active,arrival_s=round(align(float(m[1])),3)))
            active=None
        elif re.search(r'Goal (canceled|failed|aborted)|Navigation failed',msg,re.I):
            active=None
    return evidence


def named_views(choices, goals, decisions, poses, targets, registration):
    views=[]
    for index, row in enumerate(choices):
        ident=row.get('bearing_advance_id')
        stamp=round(row['elapsed'],3)
        if ident is None or stamp not in goals or stamp not in decisions:
            continue
        frame=poses[np.argmin(abs(poses[:,0]-stamp))]
        if abs(frame[0]-stamp)>.30:
            continue
        record=dict(id=ident,decision_s=stamp,tier=row.get('bearing_tier'),pixels=row.get('bearing_pixels'),
                    used_measured_normal=row.get('bearing_face_map') is not None,
                    expected_id=ident in targets)
        views.append(record)
        if ident not in targets:
            continue
        target=targets[ident]
        xy=np.array([target['x'],target['y']])
        point=transformed(decisions[stamp],goals[stamp],frame)
        delta=point-xy
        axis=math.atan2(delta[1],delta[0])
        yaw=goals[stamp][2]+frame[3]-decisions[stamp]['heading']
        record.update(goal_world=point.round(3).tolist(),goal_marker_distance_m=round(math.hypot(*delta),3),
            goal_face_incidence_deg=round(abs(math.degrees(math.remainder(axis-target['yaw'],math.tau))),2),
            goal_body_bearing_deg=round(abs(math.degrees(math.remainder(axis+math.pi-yaw,math.tau))),2))
        end=choices[index+1]['elapsed'] if index+1<len(choices) else poses[-1,0]
        segment=poses[(poses[:,0]>=stamp)&(poses[:,0]<=end)]
        if len(segment):
            record['actual_closest_to_goal_m']=round(float(np.linalg.norm(segment[:,1:3]-point,axis=1).min()),3)
        if stamp<=registration.get(ident,math.inf)<=end:
            record['registered_before_next_choice_s']=round(registration[ident],3)
    return views


def delayed_focus(root, choices, registration, end):
    audits=rows(root/'native/marker_followups.jsonl')
    result=[]
    for r in choices:
        ident=r.get('marker_id')
        t=r['elapsed']
        if r.get('reason')!='accepted_marker_followup' or ident is None:
            continue
        if any(earlier['id']==ident for earlier in result):
            continue
        next_confirmation=registration.get(ident)
        until=next_confirmation if next_confirmation is not None else end
        if until-t<90.:
            continue
        matches=[m for m in audits if m['id']==ident]
        result.append(dict(id=ident,first_dispatched_s=round(t,3),
                           registered_s=None if next_confirmation is None else round(next_confirmation,3),
                           outstanding_s=round(until-t,3),
                           first_measured_point=matches[0]['point'] if matches else None,
                           followup_dispatches=sum(row.get('marker_id')==ident and
                               row.get('reason')=='accepted_marker_followup' for row in choices)))
    return result


def continued_actions(log, align, registration):
    """Match each same-ID continuation to its own Nav2 action and observer registration."""
    pattern = (r'\[([0-9.]+)\] \[(?:bt_navigator|mission)\]: '
               r'(Begin navigating[^\n]*|Goal (?:succeeded|canceled|aborted|failed)|Navigation failed'
               r'|Continuing active bearing goal for ranged marker [0-9]+)')
    events = sorted((float(epoch),msg) for epoch,msg in re.findall(pattern,log))
    active = None
    pending = []
    results = []
    for epoch,msg in events:
        stamp = align(epoch)
        begins = msg.startswith('Begin navigating')
        if msg.startswith('Continuing'):
            if active is not None:
                item = dict(id=int(msg.split()[-1]),began_s=round(active,3),continued_s=round(stamp,3))
                pending.append((item,stamp))
                results.append(item)
            continue
        for item,continued in pending:
            item.update(ended_s=round(stamp,3),outcome='preempted' if begins else msg)
            when=registration.get(item['id'],math.inf)
            if continued<=when<=stamp:
                item['registered_while_active_s']=round(when,3)
        pending.clear()
        active = stamp if begins else None
    return results


def post_backup_departures(log, align):
    attempts = []
    backup = pending = None
    pattern = (r'\[([0-9.]+)\] \[(behavior_server|mission|bt_navigator)\]: '
               r'(backup completed successfully|Planning connected departure before anonymous post-backup survey'
               r'|Running (?:spin|backup)|Begin navigating[^\n]*)')
    for epoch, node, msg in re.findall(pattern, log):
        t = round(align(float(epoch)), 3)
        if node == 'behavior_server' and msg == 'backup completed successfully':
            backup, pending = t, None
        elif node == 'mission' and backup is not None and 0 <= t-backup <= 2. and pending is None:
            pending = dict(backup_success_s=backup, plan_s=t)
            attempts.append(pending)
        elif node in ('behavior_server', 'bt_navigator'):
            if pending is not None:
                pending.update(next_action_s=t, next_action='navigate' if node=='bt_navigator' else msg[8:])
            backup = pending = None
    return attempts


def recent_goal_stalls(log, align, poses):
    """A ten-second translation watchdog can span more than one NavigateToPose."""
    pattern = (r'\[([0-9.]+)\] \[(bt_navigator|mission)\]: '
               r'(Begin navigating[^\n]*|Goal (?:succeeded|canceled|aborted|failed)'
               r'|Navigation failed|Cancel nav: no_progress_10s)')
    events = sorted((float(epoch),node,msg) for epoch,node,msg in re.findall(pattern,log))
    active = None
    records = []
    for epoch,node,msg in events:
        t = align(epoch)
        if node=='bt_navigator':
            active = t if msg.startswith('Begin navigating') else None
            continue
        if active is None or not 0 <= t-active < 5.:
            continue
        new = poses[(poses[:,0]>=active) & (poses[:,0]<=t)]
        history = poses[(poses[:,0]>=t-10.) & (poses[:,0]<=t)]
        if len(new)<2 or len(history)<2:
            continue
        yaw = np.abs((np.diff(new[:,3])+math.pi) % math.tau-math.pi).sum()
        excursion = np.linalg.norm(history[:,1:3]-history[0,1:3],axis=1).max()
        motion = np.linalg.norm(np.diff(new[:,1:3],axis=0),axis=1).sum()
        records.append(dict(nav_begin_s=round(active,3),mission_cancel_s=round(t,3),
            active_s=round(t-active,3),distance_in_current_action_m=round(float(motion),4),
            rotation_in_current_action_deg=round(math.degrees(float(yaw)),1),
            ten_second_max_offset_m=round(float(excursion),4)))
        active = None
    return records


def diagnose(root, fixture):
    h=np.atleast_2d(np.genfromtxt(root/'headings.csv',delimiter=',',skip_header=1))
    h=h[np.isfinite(h).all(axis=1)]
    scene=json.loads((fixture/'scene.json').read_text())
    targets={t['id']:t for t in scene['targets']}
    boxes={b['name']:b for b in scene['obstacles']}
    events=rows(root/'events.jsonl')
    zero=next(r['sim'] for r in events if r['event']=='start_ack')
    registration={}
    for e in events:
        for ident in e.get('ids',[]):
            registration.setdefault(ident,e['sim']-zero)
    decisions={}
    for p in sorted((root/'native/policy_decisions').glob('*.npz')):
        with np.load(p,allow_pickle=False) as d:
            decisions[round(float(d['elapsed']),3)]=dict(heading=float(d['heading']),robot=d['robot'])
    goals={round(r['elapsed_seconds'],3):r['selected'] for r in rows(root/'native/exploration_memory.jsonl')}
    choices=rows(root/'native/center_wall.jsonl')
    revisits=[]
    first_box_goals=[]
    switches=[]
    last=None
    for index,r in enumerate(choices):
        t=round(r['elapsed'],3)
        if t not in goals or t not in decisions or not r.get('surface'):
            last=None
            continue
        pose=h[np.argmin(abs(h[:,0]-t))]
        if abs(pose[0]-t)>.3:
            last=None
            continue
        goal=transformed(decisions[t],goals[t],pose)
        surface=transformed(decisions[t],r['surface'],pose)
        end=choices[index+1]['elapsed'] if index+1<len(choices) else h[-1,0]
        points=h[(h[:,0]>=t)&(h[:,0]<=end)]
        distance=float(np.linalg.norm(np.diff(points[:,1:3],axis=0),axis=1).sum())
        if r.get('reason')=='unserved_fitted_box':
            names=[name for name,box in boxes.items() if surface_distance(surface,box)<=.15]
            matched=names[0] if len(names)==1 else None
            view=dict(elapsed=t,surface_world=surface.round(3).tolist(),goal_world=goal.round(3).tolist(),
                      matched_box=matched,travel_to_next_choice_m=round(distance,3))
            for ident,target in targets.items():
                if matched is not None and target['attached_to']==matched:
                    delta=goal-np.array([target['x'],target['y']])
                    incidence=math.remainder(math.atan2(delta[1],delta[0])-target['yaw'],math.tau)
                    view.update(id=ident,goal_marker_distance_m=round(float(np.linalg.norm(delta)),3),
                                goal_incidence_deg=round(abs(math.degrees(incidence)),1))
                    if t<=registration.get(ident,math.inf)<=end:
                        view['registered_before_next_choice_s']=round(registration[ident],3)
            first_box_goals.append(view)
        if r.get('weak_wall') and distance>=3.:
            for ident,when in registration.items():
                if ident not in targets or when>=t:
                    continue
                target=np.array([targets[ident]['x'],targets[ident]['y']])
                near=h[(h[:,0]>=when)&(h[:,0]<t)]
                if (np.linalg.norm(surface-target)<=1.25 and len(near) and
                        np.linalg.norm(near[:,1:3]-target,axis=1).min()<=1.5):
                    revisits.append(dict(t=t,next_t=round(float(end),3),id=ident,
                        actual_path_m=round(distance,2),surface_to_marker_m=round(float(np.linalg.norm(surface-target)),2)))
        if r['phase']=='wall' and last is not None and last['kind']=='interior_surface':
            if np.linalg.norm(pose[1:3]-last['goal'])<=.5:
                for ident,target in targets.items():
                    box=boxes.get(target['attached_to'])
                    if not box or registration.get(ident,math.inf)<=t:
                        continue
                    if surface_distance(last['surface'],box)<=.2:
                        switches.append(dict(t=t,prior_t=last['t'],unregistered_id=ident,
                            prior_surface_world=last['surface'].round(2).tolist(),
                            wall_surface_world=surface.round(2).tolist(),reason=r['reason'],
                            candidate_scores=r.get('wall_box_options')))
        last=dict(kind=r['kind'],surface=surface,goal=goal,t=t)
    log=(root/'launch.log').read_text(errors='replace')
    stops=freeze_spells(h)
    biggest=[]
    for a,b,xy in sorted(stops,key=lambda s:s[1]-s[0],reverse=True)[:5]:
        latest=next((r for r in reversed(choices) if r['elapsed']<=a),{})
        biggest.append(dict(start=round(a,3),end=round(b,3),duration=round(b-a,3),
                            world=xy,last_selected_reason=latest.get('reason')))
    failures=Counter(re.findall(r'\[planner_server\]: (\w+) plugin failed to plan from',log))
    evidence=root.parent.parent/'costmap_evidence'/root.name/'bt-events.jsonl'
    last_status=json.loads((root/'metrics.json').read_text()).get('last_policy_status',{})
    maintained = []
    short_stalls = []
    departures = []
    if 'Cancel nav: no_progress_10s' in log or 'Continuing active bearing goal for ranged marker' in log:
        from evaluate import clocks
        align = clocks(root)
        maintained = continued_actions(log,align,registration)
        short_stalls = recent_goal_stalls(log,align,h)
        departures = post_backup_departures(log,align)
    return dict(post_backup_departures=departures,short_nav_watchdog_cancels=short_stalls,unserved_fitted_goals=first_box_goals,box_surface_choices=box_surface_choices(choices,decisions,h,boxes,targets,registration),
                readable_frame_wakeups=log.count('Replanning after settled readable-marker frames'),
                continued_metric_actions=maintained,contacts=contacts(fixture,h,events,zero),floor_depth=last_status.get('floor_depth'),
                initial_rejected_decisions=rejected_start(root/'native/policy_decisions'),
                planner_failures=dict(failures),planner_bt=planner_evidence(evidence),
                continued_metric_bearing_ids=[int(i) for i in re.findall(r'Continuing active bearing goal for ranged marker (\d+)',log)],
                checked_start_dispatches=log.count('Starting through scan-checked departure corridor'),
                slow_metric_focus=delayed_focus(root,choices,registration,h[-1,0]),
                named_views=named_views(choices,goals,decisions,h,targets,registration),
                weak_returns_near_registered=revisits,interior_to_wall=switches,
                missed_strong_arrivals=missed_strong_arrivals(root,choices,goals,registration),
                repeated_wall_runs=wall_runs(choices,h[-1,0],registration),
                nav_cancel_reasons=dict(Counter(re.findall(r'\[mission\]: Cancel nav: ([a-z0-9_]+)',log))),
                stationary_over_2s=len(stops),longest_stationary_spells=biggest)


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('fixture',type=Path)
    a=p.parse_args()
    print(json.dumps(diagnose(a.root,a.fixture),indent=2))
