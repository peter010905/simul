"""Publish separate benchmark and per-version gates from observed score receipts."""
from protocol import all_gates

def summary(jobs, scores):
    replaced={j['replaces'] for j in jobs if 'replaces' in j}
    versions={}
    for v in sorted({j['version'] for j in jobs}):
        counts={}
        qualified=True
        for phase,required in [('development',8),('confirmation',16),('blind',16)]:
            panel=[j for j in jobs if j['phase']==phase and j['version']==v and j['seed'] not in replaced]
            results=[scores[str(j['seed'])] for j in panel if str(j['seed']) in scores]
            valid=[r for r in results if not r.get('infra_error')]
            n=sum(all_gates(r) for r in valid)
            counts[phase]=dict(planned=len(panel),scored=len(valid),strict=sum(bool(r['strict_pass'] and r['raw_strict_pass']) for r in valid),
                               pass_all=n,unadjudicated=len(results)-len(valid))
            qualified &= n==len(panel)==required
        versions[v]=dict(phases=counts,qualified=qualified)
    return versions


def incident_groups(scores, camera_replays):
    groups={}
    for seed,r in scores.items():
        if r.get('infra_error'):
            continue
        def flag(name):
            groups.setdefault(name,set()).add(int(seed))
        if r.get('bumper_events',0)>0:
            flag('contact')
        if r.get('unexpected_ids'):
            flag('unexpected_ids')
        if r.get('raw_strict_pass') and not r.get('strict_pass'):
            flag('strict_disagreement')
        if r.get('freeze_pct',0)>15:
            flag('freeze')
        if r.get('max_no_navigate_s',0)>5:
            flag('goal_gap')
        info=r.get('bottlenecks',{})
        box_audit=info.get('box_surface_choices',{})
        if box_audit and box_audit['synchronized']==box_audit['interior_goals']:
            for ident, views in box_audit['by_marker'].items():
                if int(ident) not in r.get('saved_ids',()) and not views['before_registration']:
                    flag('missing_box_goal')
                if views['after_registration']:
                    flag('registered_box_goal')
        if info.get('slow_metric_focus'):
            flag('metric_focus_wait')
        if any(not v.get('expected_id',True) for v in info.get('named_views',[])):
            flag('unexpected_relook')
        if info.get('repeated_wall_runs'):
            flag('repeated_walls')
        if info.get('weak_returns_near_registered'):
            flag('known_wall_revisit')
        if sum(info.get('planner_failures',{}).values())>=10:
            flag('repeated_plan_failures')
        cam=camera_replays.get(seed,{})
        for ident in set(r.get('expected_ids',()))-set(r.get('saved_ids',())):
            data=cam.get('targets',{}).get(str(ident))
            if data is None or cam.get('missing_jpegs') or data.get('analyzed_through_s',0)<r['elapsed_sim_s']-.2:
                continue
            if data.get('body_front_2_2m_frames')==0:
                flag('missing_front_view')
            if data.get('supported_cue_frames',0)>0:
                flag('unregistered_cue')
    return {key:sorted(seeds) for key,seeds in groups.items()}
