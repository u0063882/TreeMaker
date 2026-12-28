"""Geometry of the stereo comparison on synthetic data with known answers."""
import json
import sys
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from treemaker.analysis.stereo import (Intrinsics, attached, ground_pose, near_row_points,
                                       row_distance, row_is_complete, structure_statistics)

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"experimental"))
from compare_stereo import assign


def test_ground_pose_recovers_tilt_and_height():
    rng = np.random.default_rng(1)
    level = np.column_stack([rng.uniform(-2, 2, 20000), rng.uniform(1.5, 4.5, 20000), rng.normal(0, .008, 20000)-1.43])
    tilt = Rotation.from_euler("xy", [3., -1.5], degrees=True)
    rotation, height = ground_pose(tilt.inv().apply(level))
    assert height == pytest.approx(1.43, abs=.01)
    up = tilt.inv().apply([0, 0, 1])
    assert np.degrees(np.arccos(np.clip(rotation[2]@up, -1, 1))) < .3


def test_depth_to_row_points():
    camera = Intrinsics()
    depth = np.full(camera.shape, np.nan)
    rays = camera.rays()
    column = abs(rays[..., 0]*2.7-.8) < .05   # vertical stem at x=.8, 2.7 m away
    depth[column] = 2.7
    points = rays[column]*2.7+[0, 0, 1.43]
    assert row_distance(points) == pytest.approx(2.7, abs=.03)
    near = near_row_points(depth, camera, np.eye(3), 1.43, 2.7)
    np.testing.assert_allclose(near[:, 0].mean(), .8, atol=.01)
    np.testing.assert_allclose(near[:, 1], 0, atol=1e-9)
    area = structure_statistics(near, 5.2, pixel_area=np.full(len(near), (2.7*2/camera.f)**2))["area"]
    assert np.median(area) == pytest.approx(.1/5.2, rel=.1)


def test_isolated_cloud_is_removed():
    z = np.repeat(np.linspace(3.5, 1.5, 200)[:, None], 100, axis=1)
    mask = np.zeros(z.shape, bool)
    mask[40:, 20:24] = True
    mask[5:15, 70:90] = True
    kept = attached(mask, z)
    assert kept[40:, 20:24].all() and not kept[:, 70:].any()


def test_row_end_detected():
    rng = np.random.default_rng(0)
    points = np.column_stack([rng.uniform(-2.6, 2.6, 5000), np.zeros(5000), rng.uniform(1, 2, 5000)])
    assert row_is_complete(points)
    assert not row_is_complete(points[points[:, 0] > 0])


def test_split_is_permanent(tmp_path):
    path = tmp_path/"private"/"split.json"
    first = dict(assign([f"a{i}.png" for i in range(60)], path))
    assert {"tuning", "held-out"} == set(first.values())
    second = assign([f"a{i}.png" for i in range(80)], path)
    assert all(second[k] == v for k, v in first.items())
    assert json.loads(path.read_text()) == second
