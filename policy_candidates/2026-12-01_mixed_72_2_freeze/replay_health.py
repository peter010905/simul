"""Replay actual cancel -> reissue -> success messages from 3802 against mission callbacks."""
import argparse
import csv
import json
import math
from pathlib import Path
import re
from types import SimpleNamespace as NS
from unittest.mock import Mock

from nav2_msgs.action import NavigateToPose
from osp_mission.mission import Mission
from osp_mission.wall_lap import ContinuousWallLap
from rclpy.time import Time


def replay(root):
    rows=list(csv.DictReader((root/'events-aligned.csv').open()))
    wall=[json.loads(line) for line in (root/'native/center_wall.jsonl').read_text().splitlines()]
    dispatched=[json.loads(line) for line in (root/'native/hybrid_goals.jsonl').read_text().splitlines()]
    lap=ContinuousWallLap()
    clock=0.
    owner=NS(now=lambda:clock, started=0., state='running', kind='nav', nav=object(),
             sensor_interruptions=0, get_logger=lambda:Mock(), goal_handle=Mock(), cancel_reason='',
             hybrid=NS(schedule=NS(wall_lap=lap,region_transit=Mock(),face_result=Mock(),box_recovery=Mock())),
             get_clock=lambda:NS(now=lambda:Time(seconds=clock)))
    sent=[]
    def send(client, goal, kind):
        assert client is owner.nav and kind=='nav'
        owner.cancel_reason=''
        owner.active_goal=goal
        owner.goal_handle=Mock()
        sent.append((goal.pose.pose.position.x, goal.pose.pose.position.y))
    owner.send=send
    recovered=False
    res=[]
    for row in rows:
        clock=float(row['elapsed_sim_s_est'])
        msg=row['message']
        if row['node']=='mission' and msg.startswith('Navigation goal'):
            x,y=map(float,re.search(r'\(([^,]+), ([^)]+)\)',msg).groups())
            i=min(range(len(wall)),key=lambda i:abs(wall[i]['elapsed']-clock))
            if wall[i]['kind']!='wall_lap':
                break
            native=dispatched[i]
            if math.dist((x,y),(native['x'],native['y']))>.02:
                raise ValueError('Mismatched dispatched goal')
            # The state machine only compares odom points. Reconstruct from the
            # recorded surface and measured wall-to-standoff difference.
            surf=wall[i]['lap_surface_odom']
            normal=wall[i]['target_normal']
            offset=[native[k]-p for k,p in zip(('x','y'),wall[i]['surface'])]
            lap.dispatched(dict(wall_lap=True,lap_pose_odom=[a+b for a,b in zip(surf,offset)],
                                lap_surface_odom=surf,lap_normal_odom=math.atan2(normal[1],normal[0])))
            g=NavigateToPose.Goal()
            g.pose.pose.position.x,g.pose.pose.position.y=native['x'],native['y']
            send(owner.nav,g,'nav')
        elif msg=='Cancel nav: nav2_unavailable' and lap.goal:
            Mission.cancel_action(owner,'nav2_unavailable')
        elif msg=='Goal canceled' and lap.goal and owner.cancel_reason=='nav2_unavailable':
            Mission.completed(owner,NS(result=lambda:NS(status=5)))
        elif msg=='Resuming nav after sensor recovery' and lap.goal:
            prior=sent[-1]
            Mission.resume_after_sensors(owner,None)
            assert sent[-1]==prior and lap.active
            recovered=True
        elif msg=='Goal succeeded' and lap.goal and recovered:
            Mission.completed(owner,NS(result=lambda:NS(status=4)))
            res.append(dict(t=clock,x=sent[-1][0],y=sent[-1][1],entered_wall=lap.entry is not None,
                            confirmed_stops=len(lap.normals)))
            assert lap.entry is not None and len(lap.normals)==len(res)
            recovered=False
            if len(res)==3:
                break
    if len(res)<3:
        raise ValueError('Missing recovery witnesses')
    return res


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('audit_3802',type=Path)
    print(json.dumps(replay(p.parse_args().audit_3802),indent=2))
