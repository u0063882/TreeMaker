import sys
from pathlib import Path
import numpy as np
import pytest
pytest.importorskip("trimesh")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"experimental"))
from orchard import build_orchard,label_scan
from supports import rod

def test_supports():
    cfg=dict(height=2.,fork=.5,wall=.4,targets=[0],productions=[],
             supports=dict(bamboo=[dict(start=[.1,0,0],end=[.1,0,2])],
                           trellis=dict(wires=[dict(z=1.)])))
    m,a,_=build_orchard(cfg,1,2,ground=False)
    n,b,_=build_orchard(cfg,1,2,ground=False,supports=True)
    assert len(n.faces)>len(m.faces)
    assert all(len(v)==len(n.faces) for v in b.values())
    mask=b["organ_type"]=="bamboo"
    assert set(b["support_tree_id"][mask])=={0,1}
    assert np.all(b["tree_id"][mask]==-1)
    assert set(b["support_id"][b["support_id"]>=0])==set(range(5))
    assert np.all(b["branch_id"][b["support_id"]>=0]==-1)
    assert np.all(a["support_id"]==-1)
    s=label_scan({"face_id":np.flatnonzero(mask)},b)
    assert np.all(s["organ_type"]=="bamboo")

def test_rod():
    m=rod([0,0,0],[0,0,2],.01)
    np.testing.assert_allclose(m.bounds[:,2],[0,2],atol=1e-10)
    assert m.is_watertight
