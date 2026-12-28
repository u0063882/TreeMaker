"""Analytical and strapdown checks of moving acquisition; no optical claims."""
import sys
from pathlib import Path
import numpy as np
import pytest
import trimesh
from scipy.spatial.transform import Rotation
from treemaker.lidar.motion import Motion
from treemaker.lidar.mounting import MountedMotion
from treemaker.lidar.moving import acquire_frame
from treemaker.lidar.navigation import imu, sample_times
from treemaker.lidar.ouster import frame_rate
from treemaker.lidar.raycast import prepare_scene
from treemaker.lidar.segment_motion import SegmentMotion
from treemaker.lidar.terrain_motion import TerrainMotion
from treemaker.scene.orchard import tree_seed
from test_ouster_geometry import calibration

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experimental"))

G = np.array([0, 0, 9.80665])
TURN = [dict(type="straight", length=2., speed=1.5),
        dict(type="arc", radius=1.75, angle_deg=180, speed=1.),
        dict(type="straight", length=2., speed=1.5),
        dict(type="stop", duration=.5)]


def turn(**kwargs):
    return SegmentMotion([1, 2, 0], 0, TURN, **kwargs)


def hills(xy):
    return .08*np.sin(2*xy[:, 0])+.05*np.cos(1.5*xy[:, 1])


@pytest.mark.parametrize("segments", [TURN, TURN[:1], TURN[1:2]])
def test_segment_endpoints_and_acceleration(segments):
    m = SegmentMotion([1, 2, 0], 0, segments)
    raw, _ = m._raw_pose([0, m.duration])
    p, _ = m.pose([0, m.duration])
    np.testing.assert_allclose(p, raw, atol=1e-9)
    t = np.linspace(0, m.duration, 5001)
    # Previously about 50 m/s^2 at t=0. Commanded ramps stay below 6 m/s^2.
    assert np.linalg.norm(m.acceleration(t), axis=1).max() < 6
    assert np.linalg.norm(m.acceleration([0, m.duration]), axis=1).max() < .5
    np.testing.assert_array_equal(m.acceleration([-1, m.duration+1]), 0)


def test_segment_speed_and_heading():
    m = turn()
    t = np.linspace(0, m.duration, 5001)
    v = m.profile(t, 1)
    speed = np.linalg.norm(v[:, :2], axis=1)
    assert speed.max() <= 1.5+1e-3
    moving = speed > .1
    slip = np.arctan2(v[:, 1], v[:, 0])-m.profile(t)[:, 3]
    slip = np.degrees(np.angle(np.exp(1j*slip)))
    assert np.abs(slip[moving]).max() < .5


def test_steady_arc_imu():
    m = turn()
    a, b = m.segments[1][:2]
    d = imu(m, np.linspace(a+2, b-2, 20), accel_noise=0, gyro_noise=0)
    np.testing.assert_allclose(d["accel"], np.tile([0, 1/1.75, G[2]], (20, 1)), atol=2e-3)
    np.testing.assert_allclose(d["gyro"], np.tile([0, 0, 1/1.75], (20, 1)), atol=2e-3)


@pytest.mark.parametrize("terrain", [False, True])
def test_strapdown_reconstructs_trajectory(terrain):
    """Integrating noise-free IMU must reproduce pose, including lever arms."""
    vehicle = turn(translation_amplitude=[.002, .002, .005],
                   rotation_amplitude_deg=[.2, .3, .1])
    duration = vehicle.duration
    if terrain:
        vehicle = TerrainMotion(vehicle, hills, duration)
    m = MountedMotion(vehicle, [.3, .1, 2.], [0, 0, 90])
    lever = np.array([.1, .2, .05])
    dt = 1/1000
    t = np.arange(0, duration, dt)
    d = imu(m, t, offset=lever, accel_noise=0, gyro_noise=0)
    def point(x):
        p, r = m.pose([x])
        return (p+r.apply(lever))[0]
    v = (point(1e-5)-point(-1e-5))/2e-5
    p = d["position"][0].copy()
    r = Rotation.from_quat(d["quaternion_xyzw"][0])
    for i in range(len(t)-1):
        after = r*Rotation.from_rotvec((d["true_gyro"][i]+d["true_gyro"][i+1])*dt/2)
        a0 = r.apply(d["true_accel"][i])-G
        a1 = after.apply(d["true_accel"][i+1])-G
        p += v*dt+(2*a0+a1)*dt*dt/6
        v += (a0+a1)*dt/2
        r = after
    np.testing.assert_allclose(p, d["position"][-1], atol=5e-3)
    end = Rotation.from_quat(d["quaternion_xyzw"][-1])
    assert np.degrees((r.inv()*end).magnitude()) < 1e-3


def test_moving_points_lie_on_static_wall():
    """Per-column poses: a wall stays flat although the sensor turns."""
    pytest.importorskip("embreex")
    wall = trimesh.Trimesh(vertices=[[6, -90, -90], [6, 90, -90], [6, 0, 180]],
                           faces=[[0, 1, 2]], process=False)
    m = turn()
    out = acquire_frame(prepare_scene(wall, "embree"), dict(tree_id=np.array([7])), m,
                        calibration(), 3., columns=512, hz=10.)
    assert len(out["xyz"]) > 100
    np.testing.assert_allclose(out["xyz"][:, 0], 6, atol=1e-5)
    assert (out["tree_id"] == 7).all()
    p, r = m.pose([3.])
    np.testing.assert_allclose(r[0].apply(out["xyz_deskewed"])+p[0], out["xyz"], atol=1e-9)


def test_sample_times_exclude_endpoint():
    for duration in (.1, 1.1, 2., 2.3):
        assert len(sample_times(duration, 100)) == round(duration*100)


def test_frame_rate():
    assert frame_rate(dict(lidar_data_format=dict(fps=10))) == 10
    assert frame_rate(dict(config_params=dict(lidar_mode="1024x20"))) == 20
    with pytest.raises(ValueError):
        frame_rate({})


def test_tree_seeds():
    assert tree_seed(42, 1) == tree_seed(43, 0) == 43
    seeds = [tree_seed(s, i, True) for s in range(40, 60) for i in range(64)]
    assert len(set(seeds)) == len(seeds)


def test_viewer_colors():
    from scan_viewer import color_values
    frame = dict(xyz=np.array([[0, 0, 1.], [0, 0, 2.]]), organ_type=np.array([0, 12]),
                 material_reflectance=np.array([.3, .5]), relative_signal=np.array([.01, .1]))
    np.testing.assert_array_equal(color_values(frame, "height"), [1, 2])
    assert color_values(frame, "semantic").shape == (2, 3)
    np.testing.assert_allclose(color_values(frame, "signal"), [-2, -1])
