import numpy as np
import pytest
import trimesh
from treemaker.lidar.footprint import sample_hits, select_returns
from treemaker.lidar.raycast import prepare_scene


def test_selection_reproducible():
    r=np.tile([2.,2.01,4.,np.inf],(4000,1))
    f=np.tile([0,1,2,-1],(4000,1))
    a=select_returns(r,f,seed=42,frame=0,min_fraction=.2)
    b=select_returns(r,f,seed=42,frame=0,min_fraction=.2)
    for x,y in zip(a,b):
        np.testing.assert_array_equal(x,y)
    assert .45<np.mean(a[1]<2)-np.mean(a[1]<0)<.55
    assert .20<np.mean(a[1]==2)<.30
    assert .20<np.mean(a[1]<0)<.30
    _,face,_=select_returns(r,f,min_fraction=.3)
    assert not np.any(face==2)


def test_zero_divergence():
    pytest.importorskip("embreex")
    mesh=trimesh.Trimesh(vertices=[[2,-3,-3],[2,3,-3],[2,0,3]],
                         faces=[[0,1,2]],process=False)
    r,f=sample_hits(prepare_scene(mesh,"embree"),np.zeros((2,3)),
                    np.array([[1.,0,0],[-1.,0,0]]),divergence_deg=0,samples=4)
    np.testing.assert_allclose(r[0],2)
    assert np.all(f[0]==0)
    assert np.isinf(r[1]).all()
    assert np.all(f[1]==-1)
