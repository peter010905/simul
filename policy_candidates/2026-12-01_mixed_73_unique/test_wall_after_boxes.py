import math
from osp_mission.unserved_boxes import UnservedBoxes


def setup():
    policy=UnservedBoxes()
    policy.ids={761,951}
    return policy,dict(r32_kind='wall_surface',cluster_m=1.25,distance=2.05000003),{4:{761},7:{951}}


def test_keep_one_nearby_preselected_wall_after_two_distinct_marked_boxes():
    policy,wall,marks=setup()
    assert policy.prefer_near_wall(wall,marks,205.184)
    assert policy.prefer_near_wall(wall,marks,211.)  # a proposal can be dropped before dispatch
    policy.dispatched(dict(wall,wall_before_extra_box=[761,951]),211.)
    assert not policy.prefer_near_wall(wall,marks,221.)
    assert not policy.attempts and not policy.surfaces


def test_wall_requires_unique_box_ownership_and_safe_existing_short_route():
    policy,wall,marks=setup()
    for ambiguous in ({4:{761}}, {4:{761,951}}, {4:{761},7:{761,951}}):
        assert not policy.prefer_near_wall(wall,ambiguous,210.)
    for bad in (dict(wall,distance=3.0001),dict(wall,route_m=math.inf),
                dict(wall,cluster_m=None), dict(wall,r32_kind='interior_surface')):
        assert not policy.prefer_near_wall(bad,marks,210.)
    assert not policy.prefer_near_wall(wall,marks,420.)
    policy.ids={761}
    assert not policy.prefer_near_wall(wall,marks,210.)
