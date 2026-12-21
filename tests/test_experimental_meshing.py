import sys
from pathlib import Path
import numpy as np
import pytest
pytest.importorskip("trimesh")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"experimental"))
from meshing import sweep, mesh_branches

def test_straight_taper():
    p=np.array([[0,0,0],[0,0,1],[0,0,2]],float)
    r=np.array([.1,.08,.04])
    m=sweep(p,r)
    assert m.is_watertight and m.is_winding_consistent
    assert m.volume>0
    assert len(m.faces)==72
    np.testing.assert_allclose(np.linalg.norm(m.vertices[:36].reshape(3,12,3)-p[:,None,:],axis=2),np.broadcast_to(r[:,None],(3,12)))

def test_curved_and_labels():
    p=np.array([[0,0,0],[0,0,1],[.3,.1,2],[.6,.2,3]])
    b=dict(points=p,radii=np.linspace(.1,.04,4))
    m,labels=mesh_branches([b,b])
    assert np.isfinite(m.vertices).all()
    assert np.all(m.area_faces>0)
    assert m.is_watertight and m.is_winding_consistent
    assert np.array_equal(np.bincount(labels),[96,96])
