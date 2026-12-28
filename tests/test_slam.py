import json
from pathlib import Path
import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation

core = pytest.importorskip("ouster.sdk.core")
from treemaker.lidar.mounting import MountedMotion
from treemaker.lidar.moving import acquire_frame
from treemaker.lidar.navigation import imu, sample_times
from treemaker.lidar.raycast import prepare_scene
from treemaker.lidar.segment_motion import SegmentMotion
from treemaker.slam import checks
from treemaker.slam.engine import SlamSettings, level_pose, run_slam
from treemaker.slam.mapping import MapBuilder, thin
from treemaker.slam.recording import ImuSamples
from treemaker.slam.render import animation, height_above_ground, map_image
from treemaker.slam.simulated import SimulatedRecording
from treemaker.slam.trajectory import Trajectory, errors, matrices

CALIBRATION = json.loads((Path(__file__).parents[1]/"experimental/default_os0.json").read_text())
FRAMES, HZ = 24, 10.


@pytest.fixture(scope="module")
def scan(tmp_path_factory):
    """Stand still, then drive past irregular posts with a sensor that sways in yaw."""
    folder = tmp_path_factory.mktemp("scan")
    rng = np.random.default_rng(3)
    parts = [trimesh.creation.box((60, 40, .1), trimesh.transformations.translation_matrix((0, 0, -.05)))]
    for x, y in np.c_[rng.uniform(-9, 11, 120), rng.choice([-1, 1], 120)*rng.uniform(1.6, 6, 120)]:
        size = (*rng.uniform(.05, .4, 2), 3)
        parts.append(trimesh.creation.box(size, trimesh.transformations.translation_matrix((x, y, 1.5))))
    mesh = trimesh.util.concatenate(parts)
    path = SegmentMotion([0, 0, 0], 0, [dict(type="stop", duration=.6), dict(type="straight", length=1.5, speed=1.2)],
                         translation_amplitude=[0, 0, 0], rotation_amplitude_deg=[.2, .2, 2.], frequency_hz=[1.7]*3, seed=1)
    motion = MountedMotion(path, [0, 0, 1.8], [0, 0, 90])
    prepared, fmt = prepare_scene(mesh, "embree"), CALIBRATION["lidar_data_format"]
    for i in range(FRAMES):
        out = acquire_frame(prepared, {}, motion, CALIBRATION, i/HZ, columns=2048, hz=HZ, window=fmt["column_window"])
        out["frame_id"] = i
        np.savez(folder/f"frame_{i:04d}.npz", **out)
    np.savez(folder/"imu.npz", **imu(motion, sample_times(FRAMES/HZ, 100), seed=1))
    (folder/"metadata.json").write_text(json.dumps(dict(lidar_hz=HZ, calibration_geometry=CALIBRATION)))
    return folder


def test_simulated_frames_reproduce_simulator_points(scan):
    source = SimulatedRecording(scan)
    frame = next(iter(source))[0]
    xyz = core.XYZLut(source.info)(frame.field("RANGE"))
    with np.load(scan/"frame_0000.npz") as d:
        # Ideal ranges are not rounded, the sensor format stores whole millimetres.
        assert np.abs(xyz[d["ring"], d["column"]]-d["xyz_sensor"]).max() < .001
        assert np.array_equal(np.flatnonzero(frame.status), d["active_columns"])


def run(scan, deskew, **options):
    source = SimulatedRecording(scan)
    trajectory, log = run_slam(source, SlamSettings(deskew=deskew), initial_pose=level_pose(source.imu()), **options)
    assert log["stopped"] is None and len(trajectory) == FRAMES
    return errors(trajectory, source.truth(), distance=.5)


def test_slam_recovers_simulated_motion(scan):
    points, hidden = MapBuilder(), checks.HiddenPoints()
    result = run(scan, "gyro", withhold=checks.fifth_of_pixels, consumers=[points, hidden])
    assert result["true_path_m"] > 1 and result["max_error_m"] < .05 and result["drift_deg"] < .5
    assert hidden.result()["within_10cm"] > .8
    assert points.cloud().n_points > 1000


def test_gyroscope_beats_constant_velocity_on_swaying_sensor(scan):
    assert run(scan, "gyro")["max_error_m"] < .7*run(scan, "constant_velocity")["max_error_m"]


def test_gyroscope_needs_imu(scan, tmp_path):
    (tmp_path/"metadata.json").write_text((scan/"metadata.json").read_text())
    (tmp_path/"frame_0000.npz").write_bytes((scan/"frame_0000.npz").read_bytes())
    with pytest.raises(ValueError, match="no usable IMU"):
        run_slam(SimulatedRecording(tmp_path))


def test_simulated_recording_selects_time_range(scan):
    source = SimulatedRecording(scan, start=.3, seconds=.5)
    assert [f[0].frame_id for f in source] == [3, 4, 5, 6, 7]
    assert list(source.truth().frame_id) == [3, 4, 5, 6, 7]


def test_implausible_jump_stops_run(scan):
    trajectory, log = run_slam(SimulatedRecording(scan), SlamSettings(max_step=.01))
    assert "implausible jump" in log["stopped"] and len(trajectory) < FRAMES


def curve(n=60, turn=0., slip=0.):
    s = np.arange(n)*.1
    r = Rotation.from_euler("z", (turn*s)[:, None])
    poses = matrices(np.c_[s*(1+slip), 0*s, 0*s], r)
    return Trajectory(np.arange(n), [np.array([int(t*1e9)]) for t in s], [p[None] for p in poses])


def test_errors_ignore_map_frame_and_measure_slip():
    truth, moved = curve(), curve()
    shift = matrices(np.array([[3., 2, 1]]), Rotation.from_euler("z", [[.7]]))[0]
    moved.column_pose = [shift@p for p in moved.column_pose]
    assert errors(moved, truth)["max_error_m"] == pytest.approx(0, abs=1e-9)
    slip = errors(curve(slip=.02), truth, distance=2.)
    assert slip["drift_percent"] == pytest.approx(2) and slip["relative_m"] == pytest.approx(.04, abs=.003)


def test_gyro_check_removes_offset_and_finds_wrong_rotation():
    t = np.arange(0, 6, .01)
    samples = ImuSamples((t*1e9).astype(np.int64), np.tile([0, 0, 9.81], (len(t), 1)), np.tile([.01, 0, .2+.03], (len(t), 1)))
    good = checks.gyro_check(curve(turn=.2), samples)
    assert good["rms_deg"] < .05 and good["gyro_offset_deg_s"][2] == pytest.approx(np.degrees(.03), abs=.05)
    bent = curve(turn=.2)
    turned = matrices(np.zeros((1, 3)), Rotation.from_euler("z", [[5]], degrees=True))[0]
    bent.column_pose = [p if i < 30 else p@turned for i, p in enumerate(bent.column_pose)]
    assert checks.gyro_check(bent, samples)["max_deg"] > 4


def test_level_pose_points_gravity_up():
    up = np.array([.1, -.2, .97])/np.linalg.norm([.1, -.2, .97])
    pose = level_pose(ImuSamples(np.arange(5), np.tile(up*9.81, (5, 1)), np.zeros((5, 3))))
    assert np.allclose(pose[:3, :3]@up, [0, 0, 1]) and np.linalg.det(pose[:3, :3]) == pytest.approx(1)
    assert np.array_equal(level_pose(None), np.eye(4))


def test_thinning_keeps_measured_points():
    p = np.random.default_rng(0).uniform(0, 1, (500, 3))
    k = thin(p, .25)
    assert len(k) == 64 and len(np.unique(k)) == 64


def test_map_keeps_detail_on_near_trees_only():
    rng = np.random.default_rng(0)
    ground = np.c_[rng.uniform(0, 4, (40000, 2)), np.zeros(40000)]
    twigs = np.c_[np.repeat([[1., 1.], [1.03, 1.]], 2000, axis=0), rng.uniform(.5, 2, 4000)]  # 3 cm apart
    points, ranges = np.r_[ground, twigs, twigs+[0, 2, 0]], np.r_[np.full(44000, 3000), np.full(4000, 12000)]
    frame = type("Frame", (), dict(field=lambda self, name: ranges[None], has_field=lambda self, name: False))()
    builder = MapBuilder()
    for _ in range(3):
        builder(frame, points[None], np.ones((1, len(points)), dtype=bool), None)
    cloud = builder.cloud()
    p, tall = np.asarray(cloud.points), np.asarray(cloud.points)[:, 2] > .3
    near, far = tall & (p[:, 1] < 2), tall & (p[:, 1] > 2)
    assert near.sum() > 280 and far.sum() < 90  # 2 x 150 fine places against at most 2 x 39 coarse ones
    assert (~tall).sum() <= 101**2 and cloud["hits"].sum() == 3*len(points)
    assert len(np.unique(p[near][:, 0].round(2))) == 2


def test_height_follows_slope_and_images_are_written(tmp_path):
    rng = np.random.default_rng(0)
    ground = np.c_[rng.uniform(0, 10, 20000), rng.uniform(0, 4, 20000), np.zeros(20000)]
    post = np.c_[np.full((200, 2), [5., 2.]), np.linspace(0, 2, 200)]
    points = np.r_[ground, post]
    points[:, 2] += .1*points[:, 0]
    height = height_above_ground(points)
    assert abs(np.median(height[:20000])) < .1 and height[-1] == pytest.approx(2, abs=.12)
    path = curve(n=50)
    map_image(points, path.position, tmp_path/"map.png")
    animation(points, (points[:, 0]*5).astype(int), path, tmp_path/"map.gif", images=3, size=(400, 200))
    from PIL import Image
    with Image.open(tmp_path/"map.gif") as gif:
        assert gif.n_frames == 3 and gif.size == (400, 200)
    assert (tmp_path/"map.png").stat().st_size > 1000
