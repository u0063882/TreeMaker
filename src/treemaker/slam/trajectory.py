"""Estimated or true sensor poses, with export and error measures."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def matrices(position, rotation):
    """Rows of 4x4 transforms from positions and scipy rotations."""
    out = np.tile(np.eye(4), (len(position), 1, 1))
    out[:, :3, :3] = rotation.as_matrix()
    out[:, :3, 3] = position
    return out


def rotation_angle_deg(poses):
    return np.degrees(Rotation.from_matrix(poses[:, :3, :3]).magnitude())


class Trajectory:
    """One body-to-map transform per valid column, grouped by frame.

    map_point = pose @ body_point. Centre-column poses summarise a frame; use
    the column poses to place points, as the sensor moves during a frame.
    """

    def __init__(self, frame_id, column_time_ns, column_pose):
        if not len(frame_id) == len(column_time_ns) == len(column_pose):
            raise ValueError("frame counts differ")
        self.frame_id = np.asarray(frame_id)
        self.column_time_ns, self.column_pose = list(column_time_ns), list(column_pose)

    def __len__(self):
        return len(self.frame_id)

    @property
    def time_ns(self):
        return np.array([t[len(t)//2] for t in self.column_time_ns], dtype=np.int64)

    @property
    def pose(self):
        return np.array([p[len(p)//2] for p in self.column_pose])

    @property
    def position(self):
        return self.pose[:, :3, 3]

    def summary(self):
        step = np.linalg.norm(np.diff(self.position, axis=0), axis=1)
        dt = np.diff(self.time_ns)*1e-9
        pose = self.pose
        turn = rotation_angle_deg(np.linalg.inv(pose[:-1])@pose[1:])
        return dict(frames=len(self), duration_s=float(dt.sum()), path_m=float(step.sum()),
                    start_to_end_m=float(np.linalg.norm(self.position[-1]-self.position[0])),
                    median_speed_m_s=float(np.median(step/dt)), max_speed_m_s=float((step/dt).max()),
                    max_step_m=float(step.max()), max_frame_rotation_deg=float(turn.max()),
                    height_range_m=float(np.ptp(self.position[:, 2])))

    def save(self, folder):
        """trajectory.tum (seconds, xyz, quaternion xyzw) and every column pose."""
        folder = Path(folder)
        t = (self.time_ns-self.time_ns[0])*1e-9
        q = Rotation.from_matrix(self.pose[:, :3, :3]).as_quat()
        np.savetxt(folder/"trajectory.tum", np.c_[t, self.position, q], fmt="%.9f",
                   header="time_s x y z qx qy qz qw; frame-centre pose, metres")
        np.savez_compressed(folder/"column_poses.npz", frame_id=np.repeat(self.frame_id, [len(t) for t in self.column_time_ns]),
                            timestamp_ns=np.concatenate(self.column_time_ns), body_to_map=np.concatenate(self.column_pose))


def errors(estimate, truth, distance=5.):
    """Compare frame-centre poses after matching the first pose only.

    drift_* is the error at the end of the run. relative_* is the error made
    over each stretch of the given length, so it does not depend on the start.
    """
    common, a, b = np.intersect1d(estimate.frame_id, truth.frame_id, return_indices=True)
    if len(common) < 2:
        raise ValueError("fewer than two common frames")
    est, ref = estimate.pose[a], truth.pose[b]
    est = ref[0]@np.linalg.inv(est[0])@est
    gap = np.linalg.norm(est[:, :3, 3]-ref[:, :3, 3], axis=1)
    path = np.r_[0, np.cumsum(np.linalg.norm(np.diff(ref[:, :3, 3], axis=0), axis=1))]
    out = dict(frames=len(common), true_path_m=float(path[-1]), drift_m=float(gap[-1]), max_error_m=float(gap.max()),
               drift_percent=float(100*gap[-1]/path[-1]) if path[-1] > 0 else None,
               drift_deg=float(rotation_angle_deg((np.linalg.inv(ref[-1])@est[-1])[None])[0]))
    i = np.flatnonzero(path+distance <= path[-1])
    if len(i):
        j = np.searchsorted(path, path[i]+distance)
        j = np.minimum(j, len(path)-1)
        delta = np.linalg.inv(np.linalg.inv(ref[i])@ref[j])@(np.linalg.inv(est[i])@est[j])
        out.update(relative_distance_m=distance, relative_m=float(np.sqrt(np.mean(np.sum(delta[:, :3, 3]**2, axis=1)))),
                   relative_deg=float(np.sqrt(np.mean(rotation_angle_deg(delta)**2))))
    return out
