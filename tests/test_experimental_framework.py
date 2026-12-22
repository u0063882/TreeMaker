import sys
from pathlib import Path
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"experimental"))
from growth import generate

def test_chandelier_framework():
    cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/"experimental/presets/chandelier.yaml").read_text())
    a=generate(cfg,42,framework_only=True)
    b=generate(cfg,42,framework_only=True)
    assert [x["role"] for x in a[:4]]==["trunk","leader","leader","leader"]
    assert set(x["role"] for x in a)<={"trunk","leader","scaffold"}
    assert len(a)==len(b)
    # Outer attachments are independent and may coincide with the central fork.
    # The generator rounds fractions to the nearest sampled trunk node.
    trunk=a[0]["points"]
    np.testing.assert_allclose(a[1]["points"][0],trunk[-1])
    for i,axis in enumerate(cfg["architecture"]["framework"][1:],2):
        lo,hi=axis["attach"]
        allowed=trunk[round(lo*(len(trunk)-1)):round(hi*(len(trunk)-1))+1]
        assert np.min(np.linalg.norm(allowed-a[i]["points"][0],axis=1))<1e-10
    orders=set()
    for seed in range(12):
        tree=generate(cfg,seed,framework_only=True)
        orders.add(np.sign(tree[2]["points"][0,2]-tree[3]["points"][0,2]))
    assert {-1,1} <= orders
    for i,x in enumerate(a):
        np.testing.assert_array_equal(x["points"],b[i]["points"])
        assert np.all(x["radii"]>0)
        if i:
            assert 0<=x["parent"]<i
            assert np.min(np.linalg.norm(a[x["parent"]]["points"]-x["points"][0],axis=1))<1e-10
