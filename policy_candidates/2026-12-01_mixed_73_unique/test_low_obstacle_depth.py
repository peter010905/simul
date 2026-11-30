from array import array
from types import SimpleNamespace as NS

import numpy as np
from scipy.spatial.transform import Rotation

from osp_mission._r32_navigation_core import Grid
from osp_mission.depth_obstacles import DepthObstacles, low_returns, read_depth, FloorDepthInput

K=(173.,173.,125.,125.)
CAM=Rotation.from_quat([-.5,.5,-.5,.5]).as_matrix()
OFFSET=np.array([-.0596,0.,.24353])


def depth_image(obstacle=True):
    v,u=np.mgrid[:250,:250]
    rays=np.stack(((u-125)/173.,(v-125)/173.,np.ones_like(u)),axis=-1)@CAM.T
    with np.errstate(divide='ignore',invalid='ignore'):
        floor=np.where(rays[:,:,2]<0,-OFFSET[2]/rays[:,:,2],np.inf)
        if not obstacle:
            return floor.astype(np.float32)
        center=np.array([.85,0.,.04]);half=np.array([.06,.06,.04])
        a=(center-half-OFFSET)/rays;b=(center+half-OFFSET)/rays
        near=np.minimum(a,b).max(axis=2);far=np.maximum(a,b).min(axis=2)
        return np.minimum(floor,np.where((near>0)&(near<=far),near,np.inf)).astype(np.float32)


def test_flat_floor_and_invalid_depth_remain_open():
    assert not len(low_returns(depth_image(False),K,CAM,OFFSET))
    assert not len(low_returns(np.full((250,250),np.nan),K,CAM,OFFSET))


def test_low_floor_object_is_confirmed_in_odom_and_expires():
    points=low_returns(depth_image(),K,CAM,OFFSET)
    assert len(points)>1 and np.max(np.linalg.norm(points-[.85,0],axis=1))<.12
    tracker=DepthObstacles()
    tracker.observe(points,1.);tracker.observe(points,1.)
    assert not tracker.confirmed
    tracker.observe(points,1.2)
    grid=Grid(np.zeros((80,80),np.int8),.05,(-2.,-2.,0.))
    mask=np.zeros(grid.cells.shape,bool);mask[2,2]=True
    tf=lambda:(np.eye(3),np.array([0.,.5,0.]))
    result=tracker.add_mask(mask,grid,tf,1.3)
    assert result[grid.index(.85,.5)] and result[2,2] and not result[grid.index(.85,0.)]
    assert np.array_equal(tracker.add_mask(mask,grid,tf,5.21),mask)


def test_depth_decoding_respects_padding_endianness_and_mm():
    raw=b'\x03\xe8\x07\xd0\x00\x00'
    msg=NS(height=1,width=2,step=6,is_bigendian=True,encoding='16UC1',data=raw)
    assert np.allclose(read_depth(msg),[[1.,2.]])
    msg.data=b''
    assert read_depth(msg) is None


def test_ros_callback_maps_two_synced_frames_to_live_keepout():
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import Image,CameraInfo
    from unittest.mock import Mock
    class Owner:
        state='running'
        now=9.
        def __init__(self):
            self.tf=NS(lookup_transform=self.lookup);self.create_subscription=Mock();self.publish_mask=Mock()
        def p(self,key):return {'odom_frame':'odom','map_frame':'map'}[key]
        def clock_seconds(self):return self.now
        def lookup(self,dst,src,t):
            tr=TransformStamped();tr.transform.rotation.w=1.
            if src=='optical':
                pos=tr.transform.translation;pos.x,pos.y,pos.z=OFFSET
                q=tr.transform.rotation;q.x,q.y,q.z,q.w=(-.5,.5,-.5,.5)
            return tr
    owner=Owner();inp=FloorDepthInput(owner,'depth','info')
    info=CameraInfo();info.width=info.height=250;info.header.frame_id='optical'
    info.k=[173.,0.,125.,0.,173.,125.,0.,0.,1.];inp.calibration(info)
    for i in range(4):
        msg=Image();msg.height=msg.width=250;msg.encoding='32FC1';msg.step=1000
        msg.data=array('B',depth_image().tobytes())
        msg.header.frame_id='optical';msg.header.stamp=Time(sec=9,nanosec=i*200_000_000)
        owner.now=9.+i*.20+.01;inp.capture(msg)
    assert owner.publish_mask.called and inp.memory.confirmed
    grid=Grid(np.zeros((70,70),np.int8),.05,(-1.5,-1.5,0.))
    mask=inp.add_mask(np.zeros(grid.cells.shape,bool),grid,owner.now)
    assert mask[grid.index(.85,0.)] and not mask[grid.index(0.,0.)]
