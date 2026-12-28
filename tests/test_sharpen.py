import numpy as np
from treemaker.slam.sharpen import sharpen


def across(points):
    return np.linalg.norm(points[:, 1:], axis=1)


def test_twig_becomes_thinner_and_keeps_its_length_and_neighbour():
    rng = np.random.default_rng(0)
    twig = np.c_[rng.uniform(0, 1, 1500), rng.normal(0, .008, (1500, 2))]
    other = twig[::-1]+[0, .08, 0]  # a second twig 8 cm away
    points = np.r_[twig, other]
    shift = sharpen(points)
    sharp = points+shift
    assert np.median(across(sharp[:1500])) < .5*np.median(across(twig))
    assert np.median(across(sharp[1500:]-[0, .08, 0])) < .5*np.median(across(twig))
    assert np.abs(shift[:, 0]).max() < .02
    assert np.ptp(sharp[:1500, 0]) > .95


def test_trunk_keeps_its_radius():
    rng = np.random.default_rng(1)
    angle, radius = rng.uniform(0, 2*np.pi, 40000), .06+rng.normal(0, .004, 40000)
    trunk = np.c_[rng.uniform(0, .6, 40000), radius*np.cos(angle), radius*np.sin(angle)]
    r = across(trunk+sharpen(trunk))
    assert abs(np.median(r)-.06) < .003 and r.std() < .7*radius.std()


def test_lonely_points_stay():
    points = np.arange(30.).reshape(10, 3)
    assert not sharpen(points).any() and not sharpen(points[:2]).any()
