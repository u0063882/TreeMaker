import numpy as np
import pytest
import trimesh
from treemaker.lidar.ouster import beam_geometry
from treemaker.lidar.raycast import scan, prepare_scene


def calibration():
    b=np.eye(4)
    b[0,3]=27.116
    t=np.diag([-1.,-1.,1.,1.])
    t[2,3]=38.195
    return dict(beam_intrinsics=dict(beam_to_lidar_transform=b.ravel().tolist(),
        beam_altitude_angles=[0.,30.],beam_azimuth_angles=[0.,10.]),
        lidar_intrinsics=dict(lidar_to_sensor_transform=t.ravel().tolist()))


def test_encoder_and_origin():
    o,d,n=beam_geometry(calibration(),4,np.arange(4))
    np.testing.assert_allclose(d[:4],[[-1,0,0],[0,1,0],[1,0,0],[0,-1,0]],atol=1e-12)
    np.testing.assert_allclose(o[0],[-.027116,0,.038195])
    np.testing.assert_allclose(o[1],[0,.027116,.038195],atol=1e-12)
    assert n==pytest.approx(.027116)
    np.testing.assert_allclose(d[4],[-np.cos(np.pi/6)*np.cos(np.pi/18),
        np.cos(np.pi/6)*np.sin(np.pi/18),.5])


@pytest.mark.parametrize("backend",["numba","embree"])
def test_calibrated_hit(backend):
    if backend=="embree":
        pytest.importorskip("embreex")
    mesh=trimesh.Trimesh(vertices=[[2,-3,-3],[2,3,-3],[2,0,3]],faces=[[0,1,2]],process=False)
    result=scan(mesh,[0,0,0],columns=4,column_window=[2,2],
        calibration=calibration(),prepared=prepare_scene(mesh,backend))
    assert len(result["range"])==2
    np.testing.assert_allclose(result["xyz"][:,0],2,atol=1e-6)
    assert result["range"][0]==pytest.approx(2,abs=1e-6)
    np.testing.assert_allclose(result["xyz_sensor"][0],[2,0,.038195],atol=1e-6)
    assert np.isnan(result["range_image"][:,[0,1,3]]).all()
