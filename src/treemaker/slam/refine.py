"""Second alignment round: fit every sweep to the scans of other moments.

SLAM fits a sweep only to what came before, so small errors stay. With the
whole drive known, each sweep is matched to points seen some seconds earlier
or later. The surroundings of a matched point decide what counts: across a
branch or the ground, not along it (the idea of generalized ICP).
"""
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .mapping import height_above_ground, thin


@dataclass(frozen=True)
class RefineSettings:
    rounds: int = 6
    apart: float = 6.  # s between a sweep and the scans it is matched to
    reach: tuple = (.1, .04)  # m, largest match distance in the first and last round
    noise: float = .015  # m
    smooth: float = 3.  # frames that share one correction, as drift is slow
    per_frame: int = 1000  # points matched per sweep
    prior: tuple = (.05, 1.)  # m and degrees, keeps poorly matched sweeps in place


class SweepPoints:
    """Consumer for run_slam that keeps a sample of every sweep, without the hidden pixels."""

    def __init__(self, max_range=12., standing=4000, ground=600, seed=0):
        self.max_range, self.sizes, self.rng = max_range, (standing, ground), np.random.default_rng(seed)
        self.points, self.pose, self.time = [], [], []

    def __call__(self, scan, xyz, valid, hidden):
        columns = np.flatnonzero(np.asarray(scan.status) & 1)
        middle = columns[len(columns)//2]
        p = xyz[valid & ~hidden & (scan.field("RANGE") < self.max_range*1000)]
        height = height_above_ground(p, cell=1.) if len(p) else np.zeros(0)
        parts = []
        for mask, size, count in ((height > .25, .03, self.sizes[0]), (height < .1, .3, self.sizes[1])):
            q = p[mask]
            q = q[thin(q, size)] if len(q) else q
            parts.append(self.rng.permutation(q)[:count])
        self.points.append(np.concatenate(parts))
        self.pose.append(np.asarray(scan.body_to_world)[middle].copy())
        self.time.append(int(scan.timestamp[middle]))

    def world(self):
        return np.concatenate(self.points), np.repeat(np.arange(len(self.points)), [len(p) for p in self.points])


def refine(sweeps, keep=None, settings=RefineSettings(), workers=4):
    """One map transform per frame. keep: mask of sweeps.world() points to use (no people)."""
    s, rng = settings, np.random.default_rng(0)
    points, frame = sweeps.world()
    if keep is not None:
        points, frame = points[keep], frame[keep]
    pose, n = np.array(sweeps.pose), len(sweeps.pose)
    centre = pose[:, :3, 3].copy()
    local = points-centre[frame]
    turn, position = np.tile(np.eye(3), (n, 1, 1)), centre.copy()
    seconds = (np.array(sweeps.time)-sweeps.time[0])*1e-9
    at = np.searchsorted(frame, np.arange(n+1))
    prior = np.diag(1/np.r_[np.full(3, s.prior[0]), np.full(3, np.radians(s.prior[1]))]**2)
    for i in range(s.rounds):
        world = np.einsum("nij,nj->ni", turn[frame], local)+position[frame]
        tree = cKDTree(world)
        reach = s.reach[0]*(s.reach[1]/s.reach[0])**(i/max(s.rounds-1, 1))
        query = np.concatenate([a+rng.choice(b-a, min(s.per_frame, b-a), replace=False) for a, b in zip(at, at[1:])])
        distance, found = tree.query(world[query], k=60, distance_upper_bound=reach, workers=workers)
        inside = np.isfinite(distance)
        found = np.where(inside, found, 0)
        usable = inside & (np.abs(seconds[frame[found]]-seconds[frame[query]][:, None]) > s.apart)
        some = usable.any(1)
        if not some.any():
            break
        query, match = query[some], found[some, usable[some].argmax(1)]
        match, inverse = np.unique(match, return_inverse=True)
        around = world[tree.query(world[match], k=min(16, len(world)), workers=workers)[1]]
        middle = around.mean(1)
        spread = around-middle[:, None]
        spread = np.einsum("nki,nkj->nij", spread, spread)/around.shape[1]
        weight = np.linalg.inv(spread+s.noise**2*np.eye(3))[inverse]
        f, p = frame[query], world[query]
        gap, arm = middle[inverse]-p, p-position[f]
        size = np.einsum("ni,nij,nj->n", gap, weight, gap)
        weight = weight/((1+size/4)**2)[:, None, None]  # wrong matches lose their pull
        jacobian = np.zeros((len(p), 3, 6))
        jacobian[:, :, :3] = np.eye(3)
        x, y, z = arm.T
        jacobian[:, 0, 4], jacobian[:, 0, 5], jacobian[:, 1, 3] = z, -y, -z
        jacobian[:, 1, 5], jacobian[:, 2, 3], jacobian[:, 2, 4] = x, y, -x
        half = np.einsum("nki,nkl->nil", jacobian, weight)
        a, b = np.zeros((n, 6, 6)), np.zeros((n, 6))
        np.add.at(a, f, half@jacobian)
        np.add.at(b, f, np.einsum("nil,nl->ni", half, gap))
        if s.smooth:
            a, b = (gaussian_filter1d(v, s.smooth, axis=0, mode="nearest") for v in (a, b))
        step = np.linalg.solve(a+prior, b[..., None])[..., 0]
        turn = Rotation.from_rotvec(step[:, 3:]).as_matrix()@turn
        position = position+step[:, :3]
    out = np.tile(np.eye(4), (n, 1, 1))
    out[:, :3, :3], out[:, :3, 3] = turn, position-np.einsum("nij,nj->ni", turn, centre)
    return out
