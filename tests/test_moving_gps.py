from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("ouster.sdk.core")
from treemaker.slam.gps import GpsTrack, align, antenna_path, correct, moved, read_gps, to_local
from treemaker.slam.moving import MovingObjects
from treemaker.slam.trajectory import Trajectory, matrices


def walls_and_person(position, person):
    """Returns of a level sensor between two walls on flat ground, with an optional person."""
    az, el = np.meshgrid(np.radians(np.arange(0, 360, .5)), np.radians(np.arange(-44, 45, .7)))
    d = np.stack([np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)], -1).reshape(-1, 3)
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.minimum(np.where(d[:, 1] > 0, (2-position[1])/d[:, 1], (-2-position[1])/d[:, 1]),
                       np.where(d[:, 2] < 0, -position[2]/d[:, 2], np.inf))
        hit = np.zeros(len(d), dtype=bool)
        if person is not None:
            a, e = np.sum(d[:, :2]**2, 1), position[:2]-person
            b = d[:, :2]@e
            t = (-b-np.sqrt(b*b-a*(e@e-.25**2)))/a
            z = position[2]+t*d[:, 2]
            hit = (t > .1) & (t < s) & (z > 0) & (z < 1.75)
            s = np.where(hit, t, s)
    ok = (s < 15) & (s > .5) & (position[2]+s*d[:, 2] < 3)
    return position+d[ok]*s[ok, None], hit[ok]


@pytest.mark.parametrize("present", [True, False])
def test_walking_person_is_removed_and_walls_stay(present):
    finder, points, person = MovingObjects(every=1), [], []
    for i in range(40):
        position = np.array([i*.12, 0, 1.8])
        xyz, hit = walls_and_person(position, position[:2]+[-1.5, .4] if present else None)
        pose = np.eye(4)
        pose[:3, 3] = position
        scan = SimpleNamespace(status=np.ones(1, dtype=int), body_to_world=pose[None])
        finder(scan, xyz, np.ones(len(xyz), dtype=bool), None)
        points.append(xyz[::3]), person.append(hit[::3])
    points, person = np.concatenate(points), np.concatenate(person)
    gone, standing = finder.moving(points), points[:, 2] > .3
    assert gone[~person].mean() < .002
    if present:
        assert gone[person & standing].mean() > .85
    else:
        assert not gone.any()


def drive(turn_deg_m=0., slip=0.):
    """Out along one alley and back along the next, 0.1 s per frame."""
    step = np.r_[np.zeros(80), np.full(30, np.pi/30), np.zeros(80)]
    yaw = np.cumsum(step)
    yaw = yaw+np.radians(turn_deg_m)*.1*np.arange(len(yaw))
    xy = np.cumsum(.1*(1+slip)*np.c_[np.cos(yaw), np.sin(yaw)], axis=0)
    poses = matrices(np.c_[xy, np.full(len(xy), 1.8)], Rotation.from_euler("z", yaw[:, None]))
    return Trajectory(np.arange(len(yaw)), [np.array([int(i*1e8)]) for i in range(len(yaw))], [p[None] for p in poses])


ANTENNA = (.2, 0, .4)
PLACE = matrices(np.array([[30., -12, 50]]), Rotation.from_euler("z", [[2.]]))[0]


def gps_for(trajectory, clock=.7, noise=.02, outliers=0):
    t, path = antenna_path(moved(trajectory, PLACE), ANTENNA)
    time = np.arange(0, t[-1]+clock, .1)
    use = time >= clock
    position = np.column_stack([np.interp(time-clock, t, v) for v in path.T])
    rng = np.random.default_rng(0)
    position += rng.normal(0, noise, position.shape)
    position[rng.choice(np.flatnonzero(use), outliers, replace=False)] += [3, 3, 0]
    return GpsTrack(time+1000, position)


def test_align_finds_place_and_clock_despite_outliers():
    truth = drive()
    pose, report = align(truth, gps_for(truth, outliers=15), antenna=ANTENNA)
    assert report["clock_shift_s"] == pytest.approx(.7, abs=.05)
    assert np.allclose(pose, PLACE, atol=.03)
    assert report["distance_to_gps"]["median_m"] < .04


def test_clock_from_speed_ignores_gps_wander():
    truth = drive()
    keep = np.r_[np.zeros(15, int), np.arange(0, 60), np.full(20, 60), np.arange(60, len(truth))]  # stops twice
    path = Trajectory(np.arange(len(keep)), [np.array([int(i*1e8)]) for i in range(len(keep))], [truth.column_pose[k] for k in keep])
    gps = gps_for(path, noise=.005)
    gps.position[:, 0] += .4*np.sin(gps.time/9)
    report = align(path, gps, antenna=ANTENNA)[1]
    assert report["speed_match"] > .9 and report["clock_shift_s"] == pytest.approx(.7, abs=.06)


def test_correct_removes_drift_without_following_noise():
    truth, drifted = drive(), drive(turn_deg_m=.2, slip=.01)
    gps = gps_for(truth, outliers=10)
    placed_truth = moved(truth, PLACE).position[:, :2]

    def gap(path):
        pose, report = align(path, gps, antenna=ANTENNA)
        placed = moved(path, pose)
        bend, info = correct(placed, gps, report["clock_shift_s"], antenna=ANTENNA)
        return [np.linalg.norm(x.position[:, :2]-placed_truth, axis=1).max() for x in (placed, moved(placed, bend))], info
    (before, after), info = gap(drifted)
    assert before > .1 and after < .5*before
    (_, clean), info = gap(truth)
    assert clean < .03 and info["largest_correction_m"] < .03


def test_align_refuses_standstill_and_missing_overlap():
    still = drive()
    still.column_pose = [still.column_pose[0]]*len(still)
    with pytest.raises(ValueError, match="standing still"):
        align(still, gps_for(still), clock=.7)
    with pytest.raises(ValueError, match="overlap"):
        align(drive(), gps_for(drive()), clock=500.)


def test_gps_files(tmp_path):
    lat, lon = 50.8+np.arange(5)*1e-5, np.full(5, 5.1)
    rows = np.c_[np.arange(5.)[::-1], lat, lon]
    rows = np.r_[rows, [[9., 0, 0], [10., np.nan, 5.1]]]  # no fix
    np.savetxt(tmp_path/"a.csv", rows, delimiter=",", header="time,lat,lon", comments="", fmt="%.9f")
    track = read_gps(tmp_path/"a.csv")
    assert np.array_equal(track.time, np.arange(5.)) and np.isnan(track.position[:, 2]).all()
    # One degree of latitude is 111.25 km here.
    assert np.allclose(np.diff(track.position[:, 1]), -1.1125, atol=.001) and np.allclose(track.position[:, 0], 0)
    assert to_local([50.8, 50.8, 50.8], [5.1, 5.1, 5.1001])[0][2, 0] == pytest.approx(7.05, abs=.01)
    h5py = pytest.importorskip("h5py")
    with h5py.File(tmp_path/"a.h5", "w") as f:
        for name, values in zip(("time", "lat", "lon"), rows.T):
            f[name] = values
    assert np.allclose(read_gps(tmp_path/"a.h5").position[:, :2], track.position[:, :2])
    np.savez(tmp_path/"gnss.npz", timestamp=np.arange(3.), position=np.array([[[0, 0, 1], [0, 1, 1]]]*3, float))
    assert np.allclose(read_gps(tmp_path/"gnss.npz").position, [0, .5, 1])
    (tmp_path/"b.csv").write_text("time,x\n1,2\n2,3\n")
    with pytest.raises(ValueError, match="needs time, lat and lon"):
        read_gps(tmp_path/"b.csv")
