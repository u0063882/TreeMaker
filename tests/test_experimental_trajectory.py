import sys
from pathlib import Path
import numpy as np
import pytest
trimesh=pytest.importorskip("trimesh")
pytest.importorskip("numba")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"experimental"))
from trajectory import straight_trajectory,acquire
from lidar import scan,prepare_scene

def test_trajectory():
    t,p=straight_trajectory([0,0,1],[3,0,1],1.5,10)
    assert len(t)==21
    np.testing.assert_allclose(np.diff(p[:,0]),.15)
    np.testing.assert_allclose(p[-1],[3,0,1])
    np.testing.assert_allclose(np.diff(t),.1)

def test_cached_and_labels():
    m=trimesh.creation.box(extents=[1,1,1])
    m.apply_translation([3,0,0])
    a=scan(m,[0,0,0],columns=4,elevations=[0])
    b=scan(m,[0,0,0],columns=4,elevations=[0],prepared=prepare_scene(m))
    np.testing.assert_array_equal(a["range"],b["range"])
    labels={"tree_id":np.zeros(len(m.faces),dtype=int)}
    s=next(acquire(m,labels,[.2],[[0,0,0]],columns=16))
    assert len(s["xyz"])>0
    assert np.all(s["timestamp"]==.2)
    assert np.all(s["tree_id"]==0)
