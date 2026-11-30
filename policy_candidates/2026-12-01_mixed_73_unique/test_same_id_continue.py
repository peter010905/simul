import math
from types import SimpleNamespace as NS

from osp_mission.marker_focus import still_observes_hint


def logged_view():
    goal=dict(bearing_advance_id=359,x=-40.007821015314185,y=22.5540854115474,yaw=-.8024922905525079)
    active=NS(pose=NS(pose=NS(position=NS(x=goal['x'],y=goal['y']))))
    hint=dict(point=[-39.57234418391511,22.11034205846665],observer=[-41.374128872116515,23.770168018887794],stamp=77.)
    return goal,active,hint


def test_recorded_same_id_close_pose_and_precision_upgrade():
    g,a,h=logged_view()
    assert still_observes_hint(g,a,h,359,81.8)
    assert not still_observes_hint(g,a,h,360,81.8)
    assert not still_observes_hint(g,a,h,359,86.)
    assert not still_observes_hint(dict(g,yaw=g['yaw']+math.pi),a,h,359,81.8)
    assert not still_observes_hint(g,a,dict(h,point=[g['x']+3.,g['y']]),359,81.8)
    assert not still_observes_hint(g,a,dict(h,observer=[-38.,21.]),359,81.8)
    a.pose.pose.position.x+=1.
    assert not still_observes_hint(g,a,h,359,81.8)


def test_mission_keeps_named_action_and_can_still_interrupt_for_another_id():
    from osp_mission.mission import Mission
    g,a,h=logged_view()
    requested=[]
    canceled=[]
    messages=[]
    mf=NS(hints={359:h},request_interrupt=lambda ident,*_,**kw:requested.append(ident) or True)
    robot=NS(state='running',kind='nav',goal_handle=object(),pending=False,cancel_reason='',
             targets={},inspection_goal=g,active_goal=a,marker_focus=mf,cancel_action=canceled.append,
             zero=lambda:None,get_logger=lambda:NS(info=messages.append),get_clock=lambda:NS(now=lambda:NS(nanoseconds=81_800_000_000)))
    for deferred in (False,True):
        assert not Mission.interrupt_for_hint(robot,[359],deferred=deferred)
    assert not requested and not canceled and len(messages)==1
    assert Mission.interrupt_for_hint(robot,[359,243],deferred=False)
    assert requested==[243] and canceled==['marker_hint']
