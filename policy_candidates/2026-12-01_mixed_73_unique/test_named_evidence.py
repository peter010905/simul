import numpy as np

from diagnose import named_views


def test_named_goals_are_scored_in_world_and_registration_has_its_own_witness():
    choices=[dict(elapsed=3.,bearing_advance_id=5,bearing_tier='strong',bearing_face_map=[0.,1.]),
             dict(elapsed=8.,bearing_advance_id=0)]
    decisions={3.:dict(robot=np.array([10.,10.]),heading=0.),8.:dict(robot=np.array([10.,10.]),heading=0.)}
    goals={3.:[11.,10.,np.pi],8.:[10.,10.,0.]}
    h=np.array([[3.,1.,2.,np.pi/2],[6.,1.,3.,-np.pi/2],[8.,1.,3.,-np.pi/2]])
    seen=named_views(choices,goals,decisions,h,{5:dict(x=1.,y=2.,yaw=np.pi/2)},{5:6.4})
    good,bad=seen
    assert good['used_measured_normal'] and good['goal_face_incidence_deg']==0
    assert good['goal_body_bearing_deg']==0 and good['actual_closest_to_goal_m']==0
    assert good['registered_before_next_choice_s']==6.4 and good['goal_marker_distance_m']==1.
    assert not bad['expected_id'] and 'goal_face_incidence_deg' not in bad


def test_delayed_focus_counts_one_outstanding_interval_per_named_target(tmp_path):
    from diagnose import delayed_focus
    choices=[dict(elapsed=t,reason='accepted_marker_followup',marker_id=i)
             for t,i in [(15.,3),(35.,9),(130.,3),(150.,12)]]
    delayed=delayed_focus(tmp_path,choices,{3:145.,9:60.},260.)
    assert [v['id'] for v in delayed]==[3,12]
    assert delayed[0]['outstanding_s']==130 and delayed[0]['followup_dispatches']==2
    assert delayed[1]['registered_s'] is None and delayed[1]['outstanding_s']==110


def test_continuations_require_registration_during_the_same_native_action():
    from diagnose import continued_actions
    log='\n'.join([
        '[1.0] [bt_navigator]: Begin navigating from a to b',
        '[2.0] [mission]: Continuing active bearing goal for ranged marker 159',
        '[5.0] [bt_navigator]: Goal succeeded',
        '[6.0] [bt_navigator]: Begin navigating from b to c',
        '[6.5] [mission]: Continuing active bearing goal for ranged marker 891',
        '[7.0] [bt_navigator]: Begin navigating from b to d',
        '[8.0] [bt_navigator]: Goal canceled',
        '[9.0] [mission]: Continuing active bearing goal for ranged marker 99',
    ])
    first,second=continued_actions(log,lambda t:t,{159:4.5,891:7.5})
    assert first['registered_while_active_s']==4.5 and first['outcome']=='Goal succeeded'
    assert second['outcome']=='preempted' and 'registered_while_active_s' not in second


def test_box_choices_use_observed_pose_unique_box_and_time_of_registration():
    from diagnose import box_surface_choices
    def obstacle(x):
        return dict(x=x,y=0.,sx=.8,sy=.8,yaw=0.)
    boxes={'a':obstacle(2.),'b':obstacle(3.05)}
    targets={0:dict(attached_to='a'),4:dict(attached_to='b'),8:dict(attached_to='wall')}
    # 2.52 lies within 15 cm of two boxes. The last interior goal has no synchronous pose.
    choices=[dict(elapsed=t,kind=kind,surface=[x,0.]) for t,kind,x in
             [(1.,'interior_surface',2.),(2.,'wall_surface',2.),(3.,'interior_surface',2.4),
              (4.,'interior_surface',2.52),(5.,'interior_surface',3.05),(7.,'interior_surface',2.)]]
    poses=np.array([[t,0.,0.,0.] for t in (1.,2.,3.,4.,5.)])
    decisions={row['elapsed']:dict(heading=0.,robot=np.zeros(2)) for row in choices}
    stats=box_surface_choices(choices,decisions,poses,boxes,targets,{0:2.})
    assert (stats['interior_goals'],stats['synchronized'],stats['unique_box_goals'])==(5,4,3)
    assert stats['by_marker']=={'0':dict(before_registration=[1.],after_registration=[3.]),
                                '4':dict(before_registration=[5.],after_registration=[])}


def test_watchdog_report_respects_current_action_and_pose_motion():
    from diagnose import recent_goal_stalls
    log='\n'.join(['[1.0] [bt_navigator]: Begin navigating from old pose',
                   '[11.0] [mission]: Cancel nav: no_progress_10s',
                   '[11.1] [bt_navigator]: Goal canceled',
                   '[12.0] [bt_navigator]: Begin navigating from new pose',
                   '[14.0] [mission]: Cancel nav: no_progress_10s',
                   '[14.01] [bt_navigator]: Goal canceled',
                   '[15.0] [mission]: Cancel nav: no_progress_10s'])
    h=np.array([[s,0.,0.,.4*(s-12.) if s>=12. else 0.] for s in range(16)])
    assert recent_goal_stalls(log,lambda v:v,h)==[dict(nav_begin_s=12.,mission_cancel_s=14.,
        active_s=2.,distance_in_current_action_m=0.,rotation_in_current_action_deg=45.8,ten_second_max_offset_m=0.)]


def test_departure_matches_real_backup_and_first_following_action():
    from diagnose import post_backup_departures
    logged='Planning connected departure before anonymous post-backup survey'
    def trial(start):
        return [f'[{start}.0] [behavior_server]: backup completed successfully',
                f'[{start}.4] [mission]: {logged}',f'[{start}.8] [mission]: {logged}']
    log='\n'.join([f'[1.0] [mission]: {logged}',*trial(10),
                   '[11.0] [behavior_server]: Running spin',
                   '[12.0] [bt_navigator]: Begin navigating a',*trial(13),
                   '[14.0] [bt_navigator]: Begin navigating b'])
    got=post_backup_departures(log,lambda epoch:epoch)
    assert got==[dict(backup_success_s=10.,plan_s=10.4,next_action_s=11.,next_action='spin'),
                 dict(backup_success_s=13.,plan_s=13.4,next_action_s=14.,next_action='navigate')]
