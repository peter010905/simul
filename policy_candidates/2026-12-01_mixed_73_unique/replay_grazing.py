"""Reconstruct a dispatched strong bearing, then replay the staged selector on recorded grids."""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from osp_mission._r32_navigation_core import Grid, connected_nav_cells
from osp_mission.bearing_advance import BearingAdvance, FORWARD_M
from osp_mission.box_access import box_routes
from osp_mission.box_views import odom_point


def rotation(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s],[s,c]])


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def replay(root, costs, fixture, optical_offset, elapsed):
    choices=rows(root/'native/center_wall.jsonl')
    event=next(r for r in choices if abs(r['elapsed']-elapsed)<.01)
    ident=event['bearing_advance_id']
    assert event['bearing_tier']=='strong'
    memory=rows(root/'native/exploration_memory.jsonl')
    old=np.asarray(next(r['selected'] for r in memory if abs(r['elapsed_seconds']-elapsed)<.01))
    for filename in sorted((root/'native/policy_decisions').glob('*.npz')):
        with np.load(filename) as src:
            if abs(float(src['elapsed'])-elapsed)<.01:
                grid=Grid(src['data'],float(src['resolution']),(*src['origin'],0.))
                pose=(*src['robot'],float(src['heading']))
                break
    else:
        raise ValueError('No policy snapshot for this decision')
    h=np.loadtxt(root/'headings.csv',delimiter=',',skiprows=1)
    nearest=lambda t:h[np.argmin(abs(h[:,0]-t))]
    body=nearest(elapsed)
    map_world=rotation(body[3]-pose[2])
    axis,tangent=rotation(old[2]).T
    origins=[(old[:2]-f*axis-l*tangent,f,l) for f in FORWARD_M for l in (0.,-.25,.25)]
    calibration=json.loads((root/'camera_metrics.json').read_text())['camera_info']['k']
    times=np.loadtxt(root/'frames.csv',delimiter=',',skiprows=1)
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    detector=cv2.aruco if hasattr(cv2.aruco,'detectMarkers') else cv2.aruco.ArucoDetector(dictionary)
    matches=[]
    for index,t in times[(times[:,1]>=elapsed-30)&(times[:,1]<=elapsed)]:
        file=root/'camera'/f'{int(index):05}.jpg'
        if not file.exists():
            continue
        image=cv2.imread(str(file),cv2.IMREAD_GRAYSCALE)
        quads,ids,_=(detector.detectMarkers(image,dictionary) if detector is cv2.aruco else detector.detectMarkers(image))
        for quad,observed in zip(quads,() if ids is None else ids.ravel()):
            if observed!=ident:
                continue
            pts=quad.reshape(4,2)
            size=float(np.linalg.norm(pts-np.roll(pts,1,axis=0),axis=1).min())
            if abs(size-event['bearing_pixels'])>.1:
                continue
            w=nearest(t)
            camera=map_world.T@(w[1:3]+rotation(w[3])@optical_offset-body[1:3])+pose[:2]
            yaw=w[3]-body[3]+pose[2]-math.atan2(pts.mean(axis=0)[0]-calibration[2],calibration[0])
            err,origin,f,l=min(((np.linalg.norm(camera-o),o,f,l) for o,f,l in origins),key=lambda e:e[0])
            if err<=.20 and abs(math.remainder(yaw-old[2],math.tau))<=math.radians(1.):
                matches.append((float(t),int(index),float(err),origin,f,l))
    if len(matches)<2:
        raise ValueError('Insufficient matching native camera bearings')
    stamp,frame,err,origin,forward,lateral=min(matches,key=lambda e:e[2])
    assert all(np.allclose(origin,r[3]) for r in matches)
    with np.load(costs/filename.name) as obs:
        global_cost=Grid(obs['global'],float(obs['global_resolution']),tuple(obs['global_origin']))
        local_cost=Grid(obs['local'],float(obs['local_resolution']),tuple(obs['local_origin']))
        ages={k:round(float(obs['observer_start_s']+elapsed-obs[k+'_stamp']),4) for k in ('global','local')}
    nav=connected_nav_cells(global_cost,pose)
    free,walk=grid.reachable(pose[:2],.32)
    continuity=rows(root/'native/box_continuity.jsonl')
    anchors=[]
    for r in continuity:
        if r['event']=='face_dispatched' and abs(r['elapsed']-elapsed)<=20.:
            trace=next((s for s in choices if s['elapsed']==r['elapsed'] and s.get('surface')),None)
            if trace:
                anchors.append(np.asarray(r['surface'])-trace['surface'])
    offset=np.median(anchors,axis=0)
    selected=[]
    for yaw in (-.025,0.,.025):
        for delta in ((0.,0.),(-.12,0.),(.12,0.),(0.,-.12),(0.,.12)):
            # No historical map->odom TF at this stamp. Rotate about the robot and
            # bracket the displacement measured on nearby paired map/odom dispatches.
            tx,ty=pose[:2]+offset+delta-rotation(yaw)@pose[:2]
            tf=(tx,ty,yaw)
            mask,routes=box_routes(grid,global_cost,nav,free,pose,tf,('odom',local_cost),departure=np.isfinite(walk))
            engine=BearingAdvance()
            engine.fallback=True
            for t, *_ in sorted(matches):
                engine.observe(dict(id=ident,stamp=t,yaw_odom=old[2]+yaw,pixels=event['bearing_pixels'],
                                    origin_odom=odom_point(origin,tf),verified=True),t)
            previous=max(r['elapsed'] for r in choices if r.get('bearing_advance_id')==ident and r.get('bearing_tier')=='archive' and r['elapsed']<elapsed)
            engine.archive_cooldown={k:previous+40. for k in engine.archive}
            goal=engine.choose(grid,global_cost,mask,nav,routes,pose,tf,set(),elapsed,600.-elapsed,lambda _:False)
            selected.append(None if goal is None else dict(map_goal=[goal['x'],goal['y'],goal['yaw']],route_m=round(goal['distance'],3),face=goal.get('bearing_face_map')))
    # Only the evaluation below has access to fixture truth.
    scene=json.loads(fixture.read_text())
    marker=next(a for a in scene['targets'] if a['id']==ident)
    def evaluate(coords):
        robot=map_world@(coords[:2]-np.asarray(pose[:2]))+body[1:3]
        delta=robot-[marker['x'],marker['y']]
        sight=math.atan2(delta[1],delta[0])
        bearing=math.remainder(sight+math.pi-(coords[2]+body[3]-pose[2]),math.tau)
        return dict(world=np.round(robot,3).tolist(),distance_m=round(float(np.linalg.norm(delta)),3),
                    incidence_deg=round(abs(math.degrees(math.remainder(sight-marker['yaw'],math.tau))),2),
                    camera_body_bearing_deg=round(abs(math.degrees(bearing)),2))
    modal=next((g for g in selected if g is not None),None)
    same=sum(g is not None and modal is not None and np.allclose(g['map_goal'],modal['map_goal']) for g in selected)
    return dict(seed=scene['seed'],id=ident,decision_s=elapsed,decision_file=filename.name,
                costmap_age_s=ages,raw_cue_frame=frame,cue_s=stamp,origin_check_error_m=round(err,3),
                matched_frames=[r[1] for r in matches],camera_xy_from_base=optical_offset,
                original_forward_m=forward,original_lateral_m=lateral,old_goal=old.tolist(),
                old_geometry=evaluate(old),tests=len(selected),same_endpoint=int(same),
                local_tf_offset_estimate_m=offset.tolist(),proposal=modal,
                new_geometry=None if modal is None else evaluate(np.array(modal['map_goal'])),
                limitations='Historical map-to-odom TF and navigation-flow veto history unavailable. Reconstructed strong bearing only, 15 local grid alignments, goal selection only. No new registration or arrival is inferred.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('run','costs','scene'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--camera-xy',type=float,nargs=2,required=True)
    parser.add_argument('--elapsed',type=float,required=True)
    a=parser.parse_args()
    print(json.dumps(replay(a.run,a.costs,a.scene,a.camera_xy,a.elapsed),indent=2))
