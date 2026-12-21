import sys
from pathlib import Path
import numpy as np
import pytest
pytest.importorskip("trimesh")
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"experimental"))
from orchard import build_orchard,label_scan

def test_orchard():
    cfg=dict(height=2.,fork=.5,wall=.4,targets=[0],productions=[])
    mesh,labels,instances=build_orchard(cfg,rows=2,trees_per_row=2)
    assert len(instances)==4
    assert len({i["seed"] for i in instances})==4
    assert set(labels["tree_id"])=={-1,0,1,2,3}
    assert all(len(v)==len(mesh.faces) for v in labels.values())
    np.testing.assert_allclose(instances[0]["origin"],[-.75,-1.75,0])
    np.testing.assert_allclose(instances[3]["origin"],[.75,1.75,0])
    idx=np.array([0,len(mesh.faces)-1])
    s=label_scan({"face_id":idx},labels)
    assert list(s["tree_id"])==[0,-1]
    assert list(s["organ_type"])==["trunk","ground"]
