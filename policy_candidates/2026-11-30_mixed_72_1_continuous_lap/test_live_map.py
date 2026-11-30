import math
from live_map import camera_sample


def test_camera_arrow_matches_the_rendered_exposure_across_yaw_wrap(tmp_path):
    (tmp_path/'camera').mkdir()
    (tmp_path/'camera/00001.jpg').write_bytes(b'\xff\xd8\xff\xd9')
    (tmp_path/'camera/00002.jpg').write_bytes(b'\xff\xd8')
    (tmp_path/'frames.csv').write_text('frame,elapsed_sim_s\n1,1.5\n2,2.0\n3,3.0\n')
    (tmp_path/'headings.csv').write_text('elapsed_sim_s,x,y,yaw_rad\n1,2,3,3.1\n2,4,3,-3.1\n')
    frame,_,pose=camera_sample(tmp_path)
    assert frame==1 and pose['x']==3. and pose['t']==1.5 and abs(pose['yaw']-math.pi)<1e-6
