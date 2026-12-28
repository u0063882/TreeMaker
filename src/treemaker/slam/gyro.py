"""LiDAR odometry with gyroscope motion compensation, from Ouster SDK parts.

The SDK compensates motion with the IMU only for firmware 3.2 and later. On
older recordings it assumes that each sweep turns like the previous one, which
fails when the sensor sways. Here the gyroscope gives the rotation within and
between sweeps. Matching a sweep to the local map, the map itself and the
adaptive matching distance are the SDK's (the KISS-ICP scheme).
"""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from ouster.sdk import core, mapping
from .mapping import height_above_ground, thin


class Gyro:
    """Relative rotations from gyroscope samples, with a slowly corrected offset."""

    def __init__(self, imu, standstill=1., gain=.02):
        self.time, self.rate, self.gain = (imu.time_ns-imu.time_ns[0])*1e-9, imu.gyro, gain
        self.origin = imu.time_ns[0]
        first = self.rate[self.time <= standstill]
        # Spread below 1 degree/s means that the sensor stood still.
        still = len(first) > 10 and first.std(0).max() < np.radians(1)
        self.offset = np.median(first, axis=0) if still else np.zeros(3)

    def seconds(self, time_ns):
        return (np.asarray(time_ns, dtype=np.int64)-self.origin)*1e-9

    def turns(self, reference, times):
        """Rotation of the body at each time, expressed in the body at reference."""
        lo, hi = min(reference, times.min()), max(reference, times.max())
        inside = self.time[(self.time > lo) & (self.time < hi)]
        knots = np.r_[lo, inside, hi]
        middle = (knots[1:]+knots[:-1])/2
        rate = np.column_stack([np.interp(middle, self.time, c) for c in self.rate.T])-self.offset
        steps = Rotation.from_rotvec(rate*np.diff(knots)[:, None])
        track = [Rotation.identity()]
        for step in steps:
            track.append(track[-1]*step)
        track = Slerp(knots, Rotation.concatenate(track))
        return track(reference).inv()*track(times)

    def learn(self, missed, seconds):
        """Shift the offset a little when matching disagrees with the gyroscope."""
        self.offset = self.offset-self.gain*missed.as_rotvec()/seconds


class GyroOdometry:
    """Same update() as the SDK SlamEngine: writes a pose for every column."""

    def __init__(self, info, settings, initial_pose, imu):
        self.settings, self.gyro, self.lookup = settings, Gyro(imu), core.XYZLut(info)
        self.map = core.VoxelHashMap.create(settings.voxel_size, max_points_per_voxel=settings.map_points,
                                            strategy=core.VoxelDownsampleStrategy.FIRST_N_POINT, max_distance=2*settings.max_range)
        self.matcher = mapping.ICPRegistration(max_num_iterations=settings.max_iterations)
        self.threshold = mapping.AdaptiveThreshold(settings.max_range, initial_threshold=.5)
        self.rotation = Rotation.from_matrix(initial_pose[:3, :3])
        self.position, self.velocity, self.time = initial_pose[:3, 3].copy(), np.zeros(3), None

    def _balance(self, points):
        """Keep at most ground_share of the matching points on the ground.

        Beam rings on smooth ground look alike wherever the sensor is, so many
        of them hold the estimated motion back. A few suffice for height and tilt.
        """
        share = self.settings.ground_share
        if share >= 1:
            return points
        ground = height_above_ground(points, cell=1.) < .2
        allowed = int(share/(1-share)*(~ground).sum())
        index = np.flatnonzero(ground)
        if len(index) > allowed:
            ground[index[np.linspace(0, len(index)-1, allowed).astype(int)]] = False
            points = points[~ground]
        return points

    def update(self, frames):
        scan, s = frames[0], self.settings
        columns = np.flatnonzero(np.asarray(scan.status) & 1)
        seconds = self.gyro.seconds(np.asarray(scan.timestamp)[columns].astype(np.int64))
        centre = seconds[len(seconds)//2]
        gap = 0. if self.time is None else centre-self.time
        rotation = self.rotation*self.gyro.turns(self.time, np.array([centre]))[0] if gap else self.rotation
        position = self.position+self.velocity*gap
        within = self.gyro.turns(centre, seconds)
        ranges = scan.field("RANGE")
        row, col = np.nonzero((ranges >= s.min_range*1000) & (ranges <= s.max_range*1000))
        points, use = self.lookup(ranges)[row, col], np.searchsorted(columns, col)
        ok = (use < len(columns)) & (columns[np.minimum(use, len(columns)-1)] == col)
        points, use = points[ok], use[ok]
        # Points as the sensor would have measured them at the central instant.
        local = np.einsum("nij,nj->ni", within.as_matrix()[use], points)+rotation.inv().apply(self.velocity)*(seconds[use]-centre)[:, None]
        local = local[thin(local, s.voxel_size/3)]
        if not self.map.empty:
            guess = self._balance(rotation.apply(local[thin(local, s.voxel_size)]))+position
            reach = self.threshold.compute_threshold()
            shift = np.asarray(self.matcher.align_points_to_map(guess, self.map, 3*reach, reach))
            turned = Rotation.from_matrix(shift[:3, :3])
            fitted, moved = turned*rotation, shift[:3, :3]@position+shift[:3, 3]
            correction = np.eye(4)
            correction[:3, :3] = (rotation.inv()*fitted).as_matrix()
            correction[:3, 3] = moved-position
            self.threshold.update_model_deviation(correction)
            self.gyro.learn(rotation.inv()*fitted, gap)
            self.velocity = (moved-self.position)/gap
            rotation, position = fitted, moved
        self.map.update(rotation.apply(local)+position, position)
        self.rotation, self.position, self.time = rotation, position, centre
        pose = np.tile(np.eye(4), (scan.w, 1, 1))
        pose[columns, :3, :3] = (rotation*within).as_matrix()
        pose[columns, :3, 3] = position+self.velocity*(seconds-centre)[:, None]
        scan.body_to_world[:] = pose
        return frames
