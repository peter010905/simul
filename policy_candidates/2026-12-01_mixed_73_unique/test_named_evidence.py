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
