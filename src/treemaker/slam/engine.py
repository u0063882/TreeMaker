"""Run SLAM over a recording, with the SDK engine or with gyroscope compensation."""
from dataclasses import asdict, dataclass
import numpy as np
from ouster.sdk import core, mapping
from .gyro import GyroOdometry
from .trajectory import Trajectory, rotation_angle_deg


@dataclass(frozen=True)
class SlamSettings:
    voxel_size: float = .15  # m, used for matching only
    min_range: float = 1.
    max_range: float = 25.
    max_iterations: int = 50
    deskew: str = "gyro"  # or an SDK method: constant_velocity, none, imu_deskew (firmware 3.2+)
    map_points: int = 20  # per matching voxel, gyro only
    ground_share: float = .2  # largest share of ground points in matching, gyro only
    max_step: float = 1.  # m between frames; more stops the run
    max_turn: float = 25.  # degrees between frames

    def sdk(self, initial_pose):
        c = mapping.SlamConfig.create("lio")
        c.voxel_size, c.min_range, c.max_range = self.voxel_size, self.min_range, self.max_range
        c.max_iterations, c.deskew_method, c.initial_pose = self.max_iterations, self.deskew, initial_pose
        return c


def level_pose(imu, seconds=1.):
    """Initial pose with map Z along median measured gravity and yaw from body X.

    Approximate when the vehicle is moving. It only turns the map as a whole.
    """
    if imu is None or len(imu.time_ns) < 3:
        return np.eye(4)
    up = np.median(imu.accel[imu.time_ns <= imu.time_ns[0]+seconds*1e9], axis=0)
    up /= np.linalg.norm(up)
    forward = np.eye(3)[0 if abs(up[0]) < .9 else 1]
    forward = forward-up*(forward@up)
    forward /= np.linalg.norm(forward)
    pose = np.eye(4)
    pose[:3, :3] = [forward, np.cross(up, forward), up]
    return pose


def run_slam(recording, settings=SlamSettings(), *, imu=None, initial_pose=None, withhold=None, consumers=()):
    """Return the trajectory and a short run log.

    withhold(h, w) gives a mask of pixels hidden from the SDK, for independent
    checks. Each consumer is called with (scan, xyz, valid, hidden): the frame,
    map coordinates of all pixels, the usable returns and the hidden pixels.
    """
    info = recording.info
    initial_pose = np.eye(4) if initial_pose is None else initial_pose
    if settings.deskew == "gyro":
        imu = recording.imu() if imu is None else imu
        if imu is None:
            raise ValueError("no usable IMU data; choose deskew constant_velocity")
        engine = GyroOdometry(info, settings, initial_pose, imu)
    else:
        engine = mapping.SlamEngine.create([info], settings.sdk(initial_pose))
    lookup = core.XYZLut(info)
    ids, times, poses, stopped = [], [], [], None
    for frames in recording:
        scan = frames[0]
        h, w = scan.h, scan.w
        columns = np.flatnonzero(np.asarray(scan.status) & 1)
        ranges = scan.field("RANGE").copy()
        hidden = np.zeros((h, w), dtype=bool) if withhold is None else withhold(h, w)
        fields = [k for k in ("RANGE", "RANGE2") if scan.has_field(k)]
        originals = {k: scan.field(k).copy() for k in fields}
        xyz = lookup(ranges)
        for k in fields:
            scan.field(k)[hidden] = 0
        updated = engine.update(frames)[0]
        for k in fields:
            updated.field(k)[:] = originals[k]
        pose = np.asarray(updated.body_to_world).copy()
        centre = pose[columns[len(columns)//2]]
        if not np.isfinite(pose[columns]).all():
            stopped = f"frame {len(ids)}: pose is not finite"
            break
        if poses:
            step = np.linalg.inv(poses[-1][len(poses[-1])//2])@centre
            move, turn = np.linalg.norm(step[:3, 3]), rotation_angle_deg(step[None])[0]
            if move > settings.max_step or turn > settings.max_turn:
                stopped = f"frame {len(ids)}: implausible jump of {move:.2f} m and {turn:.1f} degrees"
                break
        ids.append(int(updated.frame_id))
        times.append(np.asarray(updated.timestamp)[columns].astype(np.int64))
        poses.append(pose[columns])
        if consumers:
            world = core.dewarp(xyz, pose)
            valid = (ranges >= settings.min_range*1000) & (ranges <= settings.max_range*1000)
            valid[:, np.setdiff1d(np.arange(w), columns)] = False
            for consume in consumers:
                consume(updated, world, valid, hidden)
    if not ids:
        raise RuntimeError("no complete frames")
    return Trajectory(ids, times, poses), dict(settings=asdict(settings), stopped=stopped,
                                               incomplete_frames=recording.incomplete)
