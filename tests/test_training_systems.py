"""Structural checks for literature-informed spindle and V-hedge presets."""
from types import SimpleNamespace
import numpy as np
import pytest
from treemaker.architecture.statistical import build
from treemaker.architecture.systems import load_preset
from treemaker.scene.orchard import build_scene, ROLES


def connected(branches):
    for i, b in enumerate(branches):
        assert np.isfinite(b["points"]).all() and (b["radii"] > 0).all()
        if i:
            assert 0 <= b["parent"] < i
            gap = np.linalg.norm(branches[b["parent"]]["points"]-b["points"][0], axis=1)
            assert gap.min() < 1e-6


@pytest.mark.parametrize("opening", [None, 1.0])
def test_v_hedge_structure(opening):
    tops = []
    for seed in range(12):
        branches, _ = build("v_hedge", seed, v_opening=opening)
        connected(branches)
        leaders = [b for b in branches if b["role"] == "leader"]
        assert len(leaders) == 4
        assert all(.55 <= b["points"][0, 2] <= .80 for b in leaders)
        ends = np.array([b["points"][-1] for b in leaders])
        base = branches[0]["points"][-1]
        quadrants = {tuple(np.sign(e[:2]-base[:2]).astype(int)) for e in ends}
        assert len(quadrants) == 4
        tops.append(np.r_[np.ptp(ends[:, 1]), ends[:, 2].mean()])
    width, height = np.mean(tops, axis=0)
    assert width == pytest.approx(opening or 1.15, abs=.15)
    assert 2.15 < height < 2.4


def test_tree_heights():
    for preset, lo, hi in [("v_hedge", 2.45, 2.85), ("spindle", 3.1, 3.5), ("chandelier", 3.0, 3.4)]:
        z = [max(b["points"][:, 2].max() for b in build(preset, s, True)[0]) for s in range(10)]
        assert lo < np.mean(z) < hi


def test_spindle_structure():
    counts, along, across, low, high = set(), [], [], [], []
    for seed in range(20):
        branches, _ = build("spindle", seed, full=True)
        connected(branches)
        assert sum(b["role"] == "leader" for b in branches) == 1
        scaffolds = [b for b in branches if b["role"] == "scaffold"]
        counts.add(len(scaffolds))
        for b in scaffolds:
            assert .45 <= b["points"][0, 2] <= .92
            reach = np.abs(b["points"][-1]-b["points"][0])
            along.append(reach[0])
            across.append(reach[1])
        laterals = [b for b in branches if b.get("carrier")]
        size = lambda b: np.linalg.norm(b["points"][-1]-b["points"][0])
        low += [size(b) for b in laterals if b["points"][0, 2] < 1.6]
        high += [size(b) for b in laterals if b["points"][0, 2] > 2.5]
    assert counts == {3, 4}
    assert np.mean(along) > np.mean(across)
    assert np.mean(low) > np.mean(high)
    assert np.mean(np.hypot(along, across)) > np.mean(low)
    assert sum(b["role"] == "scaffold" for b in build("spindle", 1, scaffolds=[2, 2])[0]) == 2


def test_invalid_overrides():
    for preset, options in [("spindle", dict(v_opening=1.4)), ("v_hedge", dict(scaffolds=[3, 4])),
                            ("v_hedge", dict(v_opening=5)), ("spindle", dict(scaffolds=[5, 3])),
                            ("spindle", dict(leader_height=.2))]:
        with pytest.raises(ValueError):
            load_preset(preset, **options)


@pytest.mark.parametrize("preset,posts,wires", [("v_hedge", 9, 4), ("spindle", 5, 0)])
def test_supports(preset, posts, wires):
    """Three V frames (two posts, one beam) or one wooden stake per tree."""
    args = SimpleNamespace(preset=preset, rows=1, count=5, tree_spacing=1.25, row_spacing=3.5,
        seed=42, row_jitter=0., plant_jitter_x=0., plant_jitter_y=0., ground_amplitude=0.,
        no_ground=False, no_supports=False, framework_only=True, height_variation=.025,
        bend_probability=.12, preview=True, bark=False, post_every=4)
    scene, _ = build_scene(args)
    role, ids = scene.cell_data["organ_type"], scene.cell_data["support_id"]
    count = lambda name: len(np.unique(ids[role == ROLES.index(name)]))
    assert count("post") == posts and count("wire") == wires
    assert count("bamboo") == (20 if preset == "v_hedge" else 0)


def test_tied_poles_follow_leaders():
    from treemaker.geometry.supports import tied_pole
    for seed in range(5):
        leaders = [b for b in build("chandelier", seed)[0] if b["role"] == "leader"]
        for pole in load_preset("chandelier")["supports"]["bamboo"]:
            assert pole["tied"]
            start, end = tied_pole(pole, leaders)
            assert start[2] == pole["start"][2] and end[2] == pole["end"][2]
            gap = []
            for b in leaders:
                k = b["points"][:, 2] > 1.2
                f = (b["points"][k, 2]-start[2])/(end[2]-start[2])
                gap.append(np.median(np.linalg.norm(start+f[:, None]*(end-start)-b["points"][k], axis=1)))
            assert min(gap) < .10


def test_v_diameters_follow_measurements():
    axes = [a for s in range(150) for a in build("v_hedge", s)[1]["axes"]]
    near = np.array([a["near_10cm"] for a in axes])
    mid = np.array([a["diameter_1_6m"] for a in axes])
    assert near.mean() == pytest.approx(.0455, abs=.002)
    assert mid.mean() == pytest.approx(.0378, abs=.002)
    assert .7 < np.corrcoef(near, mid)[0, 1] < .97


def test_knuckles_keep_diameter_at_measuring_height():
    for seed in range(5):
        branches, record = build("v_hedge", seed, full=True)
        leaders = [b for b in branches if b["role"] == "leader"]
        for b, axis in zip(leaders, record["axes"]):
            k = np.argmin(abs(b["points"][:, 2]-1.6))
            assert 2*b["radii"][k] == pytest.approx(axis["diameter_1_6m"], rel=.06)
