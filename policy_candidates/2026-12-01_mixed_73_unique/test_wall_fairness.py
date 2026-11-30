from osp_mission.wall_coverage_map import WallCoverageMap


def test_only_reached_coverage_walls_count_and_interior_arrival_resets():
    walls=WallCoverageMap()
    walls.arrived(None)
    walls.arrived(dict(r32_kind='wall_lap'))
    assert walls.consecutive_wall_arrivals==0
    def goal(x):
        return dict(r32_kind='wall_surface',surface_map=[x,0.],wall_normal=[0.,1.],cluster_m=1.2)
    walls.arrived(goal(1.))
    walls.arrived(goal(3.))
    assert walls.consecutive_wall_arrivals==2
    walls.arrived(dict(r32_kind='interior_surface'))
    assert walls.consecutive_wall_arrivals==0
    assert len(walls.attempts)==2
