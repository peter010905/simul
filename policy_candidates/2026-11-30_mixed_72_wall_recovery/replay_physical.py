"""Offline physical-camera replay, plus the SLAM graph trajectory saved by the actual run."""
import bisect,csv,json,math,sys
from collections import Counter,defaultdict
from pathlib import Path
import cv2
import numpy as np
import rosbag2_py as bag
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros import Buffer
from osp_mission.marker_pair import decode
from osp_mission.relook_timing import ExposureRate
from osp_mission.marker_relook import sight_in_odom
from osp_mission.bearing_advance import BearingAdvance

run, out = map(Path,sys.argv[1:])
out.mkdir(exist_ok=True)
reader=bag.SequentialReader()
reader.open(bag.StorageOptions(uri=str(run/'rosbag'),storage_id='mcap'),bag.ConverterOptions('cdr','cdr'))
types={t.name:get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in (
    '/tf','/tf_static','/oakd/rgb/preview/image_raw/compressed','/oakd/rgb/preview/camera_info',
    '/mission/marker_bearing','/mission/marker_observations','/mission/marker_candidates')}
reader.set_filter(bag.StorageFilter(topics=list(types)))
trans=Buffer(cache_time=Duration(seconds=800.))
samples=[]
cal=[]
published=[]
while reader.has_next():
    topic,raw,t=reader.read_next()
    if topic not in types:continue
    m=deserialize_message(raw,types[topic])
    if topic in ('/tf','/tf_static'):
        setter=trans.set_transform_static if topic.endswith('static') else trans.set_transform
        for tf in m.transforms:setter(tf,'recorded')
    elif topic.endswith('camera_info'):
        cal.append((Time.from_msg(m.header.stamp).nanoseconds/1e9,m))
    elif topic.endswith('compressed'):
        samples.append((m.header.stamp,m.header.frame_id,bytes(m.data)))
    else:
        ev=json.loads(m.data)
        published.append(dict(topic=topic,id=ev.get('id'),stamp=ev.get('stamp'),pixels=ev.get('pixels',ev.get('min_edge_pixels'))))
events=[json.loads(l) for l in (run/'artifacts/startup.jsonl').read_text().splitlines()]
start=next(e['wall_epoch_s'] for e in events if e['event']=='mission_started')
end=next(e['wall_epoch_s'] for e in events if e['event']=='stopped')
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_ARUCO_ORIGINAL)
clock=ExposureRate()
state=BearingAdvance()
cv2.setNumThreads(1)
image_count=tf_misses=0
observed=[]
stamps=[t for t,_ in cal]
for raw_stamp,frame,jpg in samples:
    stamp=Time.from_msg(raw_stamp); t=stamp.nanoseconds/1e9
    if not start<=t<=end:continue
    info=cal[max(0,bisect.bisect_right(stamps,t)-1)][1]
    fps=clock.observe(t)
    img=cv2.imdecode(np.frombuffer(jpg,np.uint8),cv2.IMREAD_GRAYSCALE)
    cues=[];archive=[]
    _,_=decode(img,dictionary,cue_rows=cues,archive_tiny=archive)
    cues.extend(archive)
    image_count+=1
    if not cues:continue
    try:tf=trans.lookup_transform('odom',frame,stamp).transform
    except Exception:
        tf_misses+=1
        continue
    for ident,uv,size,verified in cues:
        norm=cv2.undistortPoints(np.float64([[uv]]),np.array(info.k).reshape(3,3),np.array(info.d))[0,0]
        origin,direction=sight_in_odom(tf,np.r_[norm,1.])
        tier=state.observe(dict(id=ident,stamp=t,origin_odom=origin[:2].tolist(),
                                yaw_odom=math.atan2(direction[1],direction[0]),pixels=size,verified=bool(verified),fps=fps,archive_only=size<5.),t)
        observed.append(dict(id=ident,seconds=round(t-start,3),size=round(size,2),pattern=bool(verified),tier=tier,archive_only=size<5.))
        if tier and not (out/f'id-{ident}.jpg').exists():
            (out/f'id-{ident}.jpg').write_bytes(jpg)
dest=next((run/'artifacts').glob('*/graph_scan_poses.csv')).parent
with (dest/'markers.csv').open() as stream:
    original_ids=sorted(int(row['id']) for row in csv.DictReader(stream))
summary=dict(run=run.name,start_epoch=start,stop_epoch=end,strict_ids_original=original_ids,
             rgb_frames=image_count,tf_missing_cue_frames=tf_misses,rate_at_end=clock.fps,archived_ids=sorted(set(k[0] for k in state.archive)),
             raw_id_counts=Counter(o['id'] for o in observed),
             tier_counts=Counter(f"{o['id']}_{o['tier']}" for o in observed if o['tier']),
             recorded_events=published,cues=observed)
(out/'physical.json').write_text(json.dumps(summary,indent=2))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import yaml
with (dest/'graph_scan_poses.csv').open() as f:
    graph=list(csv.DictReader(f))
t=np.asarray([float(row['stamp_sim_s'])-start for row in graph])
xy=np.asarray([[float(row[k]) for k in ('map_x','map_y')] for row in graph])
keep=(t>=0)&(t<=end-start)
t,xy=t[keep],xy[keep]
np.savetxt(out/'trajectory.csv',np.c_[t,xy],delimiter=',',header='mission_seconds,map_x_m,map_y_m',comments='',fmt='%.4f')
mp=yaml.safe_load((dest/'map.yaml').read_text()); im=cv2.imread(str(dest/mp['image']),0)
x,y,a=mp['origin'];res=mp['resolution']
from matplotlib.transforms import Affine2D
fig,ax=plt.subplots(figsize=(8,6.3),layout='constrained')
ax.imshow(im,vmin=0,vmax=255,cmap='gray',origin='upper',extent=(0,im.shape[1]*res,0,im.shape[0]*res),transform=Affine2D().rotate(a).translate(x,y)+ax.transData)
lc=LineCollection(np.stack((xy[:-1],xy[1:]),axis=1),cmap='viridis',linewidth=2.5)
lc.set_array(t[:-1]);ax.add_collection(lc);fig.colorbar(lc,ax=ax,label='Mission time (s)',shrink=.75)
ax.scatter(*xy[0],marker='o',s=50,c='#5aff72',edgecolors='k',label='First recorded scan',zorder=4)
ax.scatter(*xy[-1],marker='X',s=64,c='white',edgecolors='k',label='Last recorded scan',zorder=4)
for row in csv.DictReader((dest/'markers.csv').open()):
    mx,my=float(row['x']),float(row['y'])
    ax.scatter(mx,my,marker='*',s=150,color='#f77136',edgecolors='k',zorder=5)
    ax.annotate(f"Saved ID {row['id']}",(mx,my),xytext=(7,7),textcoords='offset points',fontsize=9,bbox=dict(facecolor='white',alpha=.8,edgecolor='none'))
ax.set(xlim=(xy[:,0].min()-2.2,xy[:,0].max()+2.2),ylim=(xy[:,1].min()-2.2,xy[:,1].max()+2.2),aspect='equal',xlabel='SLAM map x (m)',ylabel='SLAM map y (m)')
ax.legend(loc='upper left',fontsize=8)
ax.set_title('Physical TurtleBot4 · Mixed .67\n28 Nov 2026, 04:06 KST · final SLAM scan poses')
fig.savefig(out/'trajectory.png',dpi=155)
