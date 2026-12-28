"""Dataset splits and aggregate silhouette statistics."""
import sys
from pathlib import Path
import numpy as np
import pytest
from treemaker.analysis.silhouette import Camera, silhouette_statistics, sky_mask

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"experimental"))
from generate_dataset import check_disjoint, plan


def test_plan_is_stable_when_extended():
    small = plan(["spindle"], (2, 1, 1), 5)
    large = plan(["chandelier", "spindle"], (4, 2, 1), 5)
    assert len({x["seed"] for x in large}) == len(large)
    assert all(x in large for x in small)
    assert plan(["spindle"], (2, 1, 1), 6) != small


def test_shared_tree_is_rejected():
    items = [dict(name="a", preset="spindle", split="train", tree_seeds=[1, 2]),
             dict(name="b", preset="spindle", split="test", tree_seeds=[3])]
    assert check_disjoint(items) == dict(train=2, val=0, test=1)
    items[1]["tree_seeds"] = [2]
    with pytest.raises(ValueError):
        check_disjoint(items)


def test_silhouette_of_known_bars():
    camera = Camera()
    width = round(.03*camera.scale)
    image = np.full(camera.shape, 200.)
    image *= np.linspace(.6, 1., camera.shape[1])  # bright to dim sky
    for x in range(100, 1900, 200):
        image[:, x:x+width] *= .2
    mask = sky_mask(image)
    result = silhouette_statistics(mask, camera)
    np.testing.assert_allclose(result["cover"], 9*width/1920, rtol=.02)
    # Bars of 3 cm fall in the 2.5-5 cm class.
    assert result["width_share"].argmax() == 2
    assert result["width_share"].sum() == pytest.approx(1)


def test_shape_mismatch():
    with pytest.raises(ValueError):
        silhouette_statistics(np.zeros((10, 10), bool), Camera())
