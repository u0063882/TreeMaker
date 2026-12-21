import sys
from pathlib import Path
import numpy as np
import pytest
import yaml
pytest.importorskip("trimesh")
ROOT=Path(__file__).resolve().parents[1]/"experimental"
sys.path.insert(0,str(ROOT))
from growth import generate, mesh_branches

@pytest.mark.parametrize("name,count",[("chandelier",3),("spindle",1),("v_hedge",2)])
def test_architecture(name,count):
    cfg=yaml.safe_load((ROOT/"presets"/f"{name}.yaml").read_text())
    b=generate(cfg,42)
    leaders=[x for x in b if x["role"]=="leader"]
    assert len(leaders)==count
    for i,x in enumerate(b):
        assert np.isfinite(x["points"]).all()
        assert np.all(x["radii"]>0)
        if i:
            assert 0<=x["parent"]<i
            assert np.min(np.linalg.norm(b[x["parent"]]["points"]-x["points"][0],axis=1))<1e-10
    if name=="v_hedge":
        assert leaders[0]["points"][-1,1]<-.4
        assert leaders[1]["points"][-1,1]>.4
    m,labels=mesh_branches(b)
    assert len(labels)==len(m.faces)
    assert set(labels)==set(range(len(b)))

def test_seed():
    cfg=yaml.safe_load((ROOT/"presets"/"spindle.yaml").read_text())
    a=generate(cfg,42); b=generate(cfg,42)
    assert len(a)==len(b)
    for x,y in zip(a,b):
        np.testing.assert_array_equal(x["points"],y["points"])
        np.testing.assert_array_equal(x["radii"],y["radii"])


def test_parent_relative_angle():
    from growth import branch_direction
    t=np.array([1.,2.,3.]); t/=np.linalg.norm(t)
    for angle in [25,60,90,110]:
        d=branch_direction(t,angle,1.3)
        np.testing.assert_allclose(np.linalg.norm(d),1.)
        np.testing.assert_allclose(np.dot(t,d),np.cos(np.deg2rad(angle)),atol=1e-12)
