"""Attribute a delayed registration using recorded onboard JPEGs and independent world poses."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np


def view_geometry(pose, target):
    offset=np.array([target['x'],target['y']])-pose[1:3]
    azimuth=math.atan2(offset[1],offset[0])
    bearing=abs(math.remainder(azimuth-pose[3],math.tau))
    incidence=abs(math.remainder(azimuth+math.pi-target['yaw'],math.tau))
    return float(np.linalg.norm(offset)),math.degrees(bearing),math.degrees(incidence)


def replay(root, fixture, ids, start, end, decoder, cutoffs=None):
    from osp_mission.marker_pair import decode
    poses=np.atleast_2d(np.genfromtxt(root/'headings.csv',delimiter=',',skip_header=1))
    poses=poses[np.isfinite(poses).all(axis=1)]
    if not len(poses) or np.any(np.diff(poses[:,0])<0):
        raise ValueError('Expected ascending, finite observer poses')
    targets={t['id']:t for t in json.loads((fixture/'scene.json').read_text())['targets'] if t['id'] in ids}
    if set(targets)!=set(ids):
        raise ValueError('Requested ID absent from this fixture')
    result={i:dict(body_front_2_2m_frames=0,closest_facing_pose=None,strict_image_frames=0,
                   supported_cue_frames=0,first_strict=None,last_strict=None,first_cue=None) for i in ids}
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
    cv2.setNumThreads(1)
    for ident in ids:
        result[ident]["analyzed_through_s"]=(cutoffs or {}).get(str(ident),end)
    available=missing=with_pose=0
    with (root/'frames.csv').open() as frames:
        for frame in csv.DictReader(frames):
            t=float(frame['elapsed_sim_s'])
            if t<start or t>end:
                continue
            idx=int(frame['frame'])
            image_path=root/'camera'/f'{idx:05d}.jpg'
            image=cv2.imread(str(image_path),cv2.IMREAD_GRAYSCALE) if image_path.exists() else None
            if image is None:
                missing+=1
                continue
            available+=1
            j=min(len(poses)-1,int(np.searchsorted(poses[:,0],t)))
            pose=min((poses[j],poses[max(0,j-1)]),key=lambda p:abs(p[0]-t))
            synced=abs(pose[0]-t)<=.15
            with_pose+=int(synced)
            cues=[]
            _,found=decode(image,dictionary,cue_rows=cues)
            accepted=set() if found is None else set(map(int,found.ravel()))
            supported={int(cue[0]) for cue in cues}
            for ident,target in targets.items():
                r=result[ident]
                if t>r["analyzed_through_s"]:
                    continue
                observed=dict(frame=idx,elapsed_s=round(t,3))
                if synced:
                    distance,bearing,incidence=view_geometry(pose,target)
                    observed.update(body_distance_m=round(distance,3),body_bearing_deg=round(bearing,1),
                                    face_incidence_deg=round(incidence,1))
                    if bearing<=30 and incidence<=50:
                        closest=r['closest_facing_pose']
                        if closest is None or distance<closest['body_distance_m']:
                            r['closest_facing_pose']=observed
                        if distance<=2.2:
                            r['body_front_2_2m_frames']+=1
                if ident in accepted:
                    r['strict_image_frames']+=1
                    r['first_strict']=r['first_strict'] or observed
                    r['last_strict']=observed
                if ident in supported:
                    r['supported_cue_frames']+=1
                    r['first_cue']=r['first_cue'] or observed
    return dict(seed=json.loads((fixture/'scene.json').read_text())['seed'],requested_interval_s=[start,end],
                inspected_jpegs=available,missing_jpegs=missing,pose_synchronized_frames=with_pose,
                decoder=decoder,opencv=cv2.__version__,targets=result)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('fixture',type=Path)
    p.add_argument('workspace',type=Path)
    p.add_argument('ids',nargs='+',type=int)
    p.add_argument('--start',type=float,default=0.)
    p.add_argument('--end',type=float,default=600.)
    p.add_argument('--through-registration',type=Path,help='Stop each marker at its recorded registration')
    a=p.parse_args()
    sys.path.insert(0,str(a.workspace/'src/osp_mission'))
    cutoffs=json.loads(a.through_registration.read_text())['registered_s'] if a.through_registration else {}
    print(json.dumps(replay(a.root,a.fixture,a.ids,a.start,a.end,a.workspace.name,cutoffs),indent=2))
