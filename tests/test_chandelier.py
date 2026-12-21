import numpy as np
import pytest
from treemaker import generate_tree, mesh_tree

@pytest.mark.parametrize("seed",[0,42,99])
def test_skeleton(seed):
    tree = generate_tree(seed=seed)
    assert sum(b.role=="leader" for b in tree.branches)==3
    assert sum(b.parent_id is None for b in tree.branches)==1
    assert any(b.role=="spur" for b in tree.branches)
    for b in tree.branches:
        assert np.isfinite(b.centerline).all()
        assert np.all(b.radii>0)
        assert np.all(np.linalg.norm(np.diff(b.centerline,axis=0),axis=1)>0)
        if b.parent_id is not None:
            assert b.parent_id<b.id
            parent=tree.branches[b.parent_id]
            assert 0<=b.attachment_s<=parent.length
            np.testing.assert_allclose(b.centerline[0],parent.at(b.attachment_s)[0])

def test_seed():
    a,b,c = (generate_tree(seed=s) for s in (42,42,43))
    assert len(a.branches)==len(b.branches)
    for x,y in zip(a.branches,b.branches):
        np.testing.assert_array_equal(x.centerline,y.centerline)
    assert not np.array_equal(a.branches[0].centerline,c.branches[0].centerline)

def test_mesh(tmp_path):
    pv=pytest.importorskip("pyvista")
    tree=generate_tree()
    mesh=mesh_tree(tree)
    assert np.isfinite(mesh.points).all()
    assert set(mesh.cell_data["branch_id"])==set(range(len(tree.branches)))
    path=tmp_path/"tree.vtp"
    mesh.save(path)
    np.testing.assert_array_equal(pv.read(path).cell_data["organ_type"],mesh.cell_data["organ_type"])
