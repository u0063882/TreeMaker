"""Regression checks for the active winter orchard pipeline."""
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
import trimesh
import pyvista as pv
from treemaker.scene.surface import extract_surface

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experimental"))
from statistical_framework import build
from statistical_orchard import build_scene, ROLES
from lidar import prepare_scene, cast_prepared, scan


def test_statistical_tree():
    a, _ = build("chandelier", 42, full=True)
    b, _ = build("chandelier", 42, full=True)
    c, _ = build("chandelier", 43, full=True)
    assert len(a) == len(b)
    assert sum(x["role"] == "leader" for x in a) == 3
    assert any(x["role"] == "fruiting_branch" for x in a)
    assert not np.array_equal(a[0]["points"], c[0]["points"])
    for i, (x, y) in enumerate(zip(a, b)):
        np.testing.assert_array_equal(x["points"], y["points"])
        np.testing.assert_array_equal(x["radii"], y["radii"])
        assert np.isfinite(x["points"]).all()
        assert np.isfinite(x["radii"]).all()
        assert (x["radii"] > 0).all()
        assert len(x["points"]) == len(x["radii"])
        if i:
            assert 0 <= x["parent"] < i
            assert np.min(np.linalg.norm(a[x["parent"]]["points"] - x["points"][0], axis=1)) < 1e-6


def test_orchard_export(tmp_path):
    args = SimpleNamespace(preset="chandelier", rows=1, count=5,
        tree_spacing=1.5, row_spacing=3.5, seed=42, row_jitter=0.,
        plant_jitter_x=0., plant_jitter_y=0., ground_amplitude=.08,
        no_ground=False, no_supports=False, framework_only=True,
        height_variation=.025, bend_probability=.12, preview=True,
        bark=False, post_every=4)
    scene, records = build_scene(args)
    assert len(records) == 5
    assert np.isfinite(scene.points).all()
    assert set(scene.cell_data["tree_id"]) == {-1, 0, 1, 2, 3, 4}
    roles = scene.cell_data["organ_type"]
    ground = extract_surface(scene.extract_cells(np.flatnonzero(roles == ROLES.index("ground"))))
    for i, rec in enumerate(records):
        x, y, z = rec["origin"]
        assert x == i * 1.5 and y == 0.
        hit, _ = ground.ray_trace([x,y,1], [x,y,-1], first_point=True)
        np.testing.assert_allclose(np.asarray(hit).reshape(3)[2], z, atol=1e-6)
    posts = roles == ROLES.index("post")
    ids = scene.cell_data["support_id"]
    assert len(np.unique(ids[posts])) == 3
    centers = []
    for sid in np.unique(ids[posts]):
        part = scene.extract_cells(np.flatnonzero(posts & (ids == sid)))
        centers.append((part.bounds[0] + part.bounds[1]) / 2)
    assert min(abs(x - 5.25) for x in centers) < 1e-5
    assert np.all(scene.cell_data["tree_id"][posts] == -1)
    path = tmp_path / "orchard.vtp"
    scene.save(path)
    restored = pv.read(path)
    np.testing.assert_array_equal(scene.points, restored.points)
    np.testing.assert_array_equal(scene.faces, restored.faces)
    for key in ("tree_id", "branch_id", "organ_type", "support_id"):
        np.testing.assert_array_equal(scene.cell_data[key], restored.cell_data[key])


@pytest.fixture(scope="module")
def target():
    # Two distinct triangles, one behind the other, away from edge ties.
    vertices = [[2,-1,-1],[2,1,-1],[2,0,1],
                [4,-1,-1],[4,1,-1],[4,0,1]]
    return trimesh.Trimesh(vertices=vertices, faces=[[0,1,2],[3,4,5]], process=False)


@pytest.mark.parametrize("backend", ["numba", "embree"])
def test_first_hit_and_window(target, backend):
    if backend == "embree":
        pytest.importorskip("embreex")
    prepared = prepare_scene(target, backend)
    ranges, faces = cast_prepared(prepared, np.zeros(3),
        np.array([[1.,0,0],[-1.,0,0],[0.,1,0]]), 10.)
    np.testing.assert_array_equal(faces, [0,-1,-1])
    assert ranges[0] == pytest.approx(2., abs=1e-6)
    assert np.isinf(ranges[1:]).all()
    opts = dict(columns=16, elevations=[0.], prepared=prepared, column_window=[15,1])
    result = scan(target, [0,0,0], **opts)
    assert 0 in result["column"]
    assert set(result["column"]) <= {15,0,1}
    assert np.isnan(result["range_image"][:,2:15]).all()
    assert not len(scan(target, [0,0,0], min_range=3., **opts)["xyz"])
    assert not len(scan(target, [0,0,0], max_range=1., **opts)["xyz"])
    rotated = scan(target, [0,0,0], columns=16, elevations=[0.],
                   euler_deg=(0,0,90), column_window=[12,12], prepared=prepared)
    np.testing.assert_allclose(rotated["xyz"], [[2,0,0]], atol=1e-6)
    np.testing.assert_allclose(rotated["xyz_sensor"], [[0,-2,0]], atol=1e-6)


def test_backend_agreement(target):
    pytest.importorskip("embreex")
    opts = dict(columns=64, elevations=[-3.,1.,4.], azimuth_offsets=[.3,.7,1.1])
    a = scan(target, [0,0,0], prepared=prepare_scene(target,"numba"), **opts)
    b = scan(target, [0,0,0], prepared=prepare_scene(target,"embree"), **opts)
    assert len(a["xyz"]) > 0
    for key in ("ring","column","face_id"):
        np.testing.assert_array_equal(a[key], b[key])
    for key in ("xyz","true_range","range_image"):
        np.testing.assert_allclose(a[key], b[key], atol=1e-5, rtol=0, equal_nan=True)
