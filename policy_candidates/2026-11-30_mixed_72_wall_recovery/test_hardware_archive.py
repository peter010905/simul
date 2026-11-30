"""Run against the --hardware installation."""
from unittest.mock import patch

import cv2
import numpy as np

from osp_mission.bearing_advance import BearingAdvance
from osp_mission.marker_pair import decode


def test_resolved_high_resolution_subthreshold_only_enters_archive():
    width=640
    q=np.float32([[[100,100],[111,100],[111,111],[100,111]]])
    archive=[];cues=[]
    with patch.object(cv2.aruco,'detectMarkers',side_effect=[([q],np.array([[7]]),[]),([],None,[])]), patch('osp_mission.marker_pair.printed_pattern_matches',return_value=True):
        corners,ids=decode(np.zeros((480,width),np.uint8),None,cue_rows=cues,archive_tiny=archive)
    assert ids is None and not corners and not cues and len(archive)==1
    ident,uv,size,ok=archive[0]
    assert ident==7 and size<5 and ok
    state=BearingAdvance()
    for t in (1.,1.2,1.4):
        state.observe(dict(id=7,stamp=t,origin_odom=(0.,0.),yaw_odom=0.,verified=True,
                           archive_only=True,pixels=size),t)
    assert len(state.archive)==1 and not state.supported
