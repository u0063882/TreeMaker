import importlib.util
from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("ouster.sdk.core")
from treemaker.slam.checks import HiddenPoints
from treemaker.slam.refine import SweepPoints, refine


def drive(n=160, drift=.03, seed=0):
    """Past posts and back again, 10 frames a second; the path slowly drifts away from the truth."""
    rng = np.random.default_rng(seed)
    posts = np.c_[rng.uniform(-3, 11, 60), rng.choice([-1, 1], 60)*rng.uniform(1.5, 4, 60)]
    sweeps, hidden, truth = SweepPoints(), HiddenPoints(), []
    for k in range(n):
        true = np.eye(4)
        true[:3, 3] = 8*(1-abs(1-2*k/(n-1))), 0, 1.5
        wrong = true.copy()
        wrong[:3, :3] = Rotation.from_rotvec([0, 0, np.radians(.4)*np.sin(k/25)]).as_matrix()
        wrong[:3, 3] += drift*np.array([np.sin(k/30), np.cos(k/40)-1, .3*np.sin(k/20)])
        parts = []
        for _ in range(2):  # used and hidden returns
            post = posts[rng.integers(len(posts), size=1200)]
            angle = rng.uniform(0, 2*np.pi, len(post))
            wood = np.c_[post+.03*np.c_[np.cos(angle), np.sin(angle)], rng.uniform(.3, 3, len(post))]
            ground = np.c_[rng.uniform(-4, 12, 300), rng.uniform(-4, 4, 300), np.zeros(300)]
            p = np.concatenate([wood, ground])+rng.normal(0, .004, (1500, 3))
            parts.append((p-true[:3, 3])@wrong[:3, :3].T+wrong[:3, 3])
        sweeps.points.append(parts[0])
        hidden.frames.append(parts[1].astype(np.float32))
        sweeps.pose.append(wrong)
        sweeps.time.append(k*100_000_000)
        truth.append(true)
    return sweeps, hidden, np.array(truth)


def path_error(pose, truth):
    a, b = pose[:, :3, 3], truth[:, :3, 3]
    r = Rotation.align_vectors(b-b.mean(0), a-a.mean(0))[0]
    return np.linalg.norm(r.apply(a-a.mean(0))+b.mean(0)-b, axis=1).mean()


def test_second_round_removes_drift_and_hidden_points_agree():
    sweeps, hidden, truth = drive()
    before = np.array(sweeps.pose)
    change = refine(sweeps)
    after = change@before
    assert path_error(after, truth) < .5*path_error(before, truth)
    assert hidden.move(change).revisit()["median_m"] < hidden.revisit()["median_m"]
    assert np.allclose(before, np.array(sweeps.pose))  # input untouched


def test_second_round_leaves_a_good_path_alone():
    sweeps, _, truth = drive(drift=0.)
    sweeps.points = [(p-w[:3, 3])@w[:3, :3]+t[:3, 3] for p, w, t in zip(sweeps.points, sweeps.pose, truth)]
    sweeps.pose = list(truth)
    change = refine(sweeps)
    assert np.linalg.norm((change@truth)[:, :3, 3]-truth[:, :3, 3], axis=1).max() < .005


def test_second_round_without_revisits_changes_nothing():
    sweeps, hidden, _ = drive(n=40)  # 4 s, nothing is 6 s apart
    assert np.allclose(refine(sweeps), np.eye(4))
    assert hidden.revisit() is None


def test_gps_file_is_found_by_name_only(tmp_path):
    spec = importlib.util.spec_from_file_location("slam_cli", Path(__file__).parents[1]/"experimental/slam.py")
    cli = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cli)
    (tmp_path/"other.h5").touch()
    assert cli.beside(tmp_path/"drive-000.pcap") is None
    (tmp_path/"drive.h5").touch()
    assert cli.beside(tmp_path/"drive-000.pcap") == tmp_path/"drive.h5"
    assert cli.beside(tmp_path/"drive.pcap") == tmp_path/"drive.h5"
    assert cli.beside(tmp_path) is None
    (tmp_path/"gnss.npz").touch()
    assert cli.beside(tmp_path) == tmp_path/"gnss.npz"
