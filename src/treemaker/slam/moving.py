"""Find people and other moving things in a finished map.

Free-space test, the idea behind OctoMap and DUFOMap: where a scan looks
straight through a place, nothing solid stands there. Twigs are also looked
through now and then, so a place must be empty in most scans that could see
it, and such places must form a body-sized group before anything is removed.
"""
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import label, minimum_filter, uniform_filter
from .mapping import height_above_ground

ROWS, COLS = 128, 720  # range image over 96 x 360 degrees
TOP = np.radians(48)


@dataclass(frozen=True)
class MovingSettings:
    voxel: float = .1  # m
    reach: float = 8.  # m, beyond this the beams are too sparse to judge
    margin: float = .25  # m that a beam must pass behind a place
    min_through: int = 4  # scans that look through it
    share: float = .85  # of all scans that could see it
    group: float = .3  # m, block used to join places into bodies
    min_volume: float = .03  # m3 of emptied voxels in one body
    min_height: float = .25  # m above ground


def _pixels(vectors):
    r = np.linalg.norm(vectors, axis=1)
    row = np.floor((TOP-np.arcsin(np.clip(vectors[:, 2]/np.maximum(r, 1e-6), -1, 1)))/(2*TOP)*ROWS).astype(int)
    col = np.floor((np.arctan2(vectors[:, 1], vectors[:, 0])/(2*np.pi)+.5)*COLS).astype(int) % COLS
    return r, row, col, (row >= 0) & (row < ROWS)


class MovingObjects:
    """Consumer for run_slam; call moving(points) after the run."""

    def __init__(self, settings=MovingSettings(), every=3):
        self.settings, self.every, self.count = settings, every, 0
        self.images, self.views, self.hits = [], [], []

    def __call__(self, scan, xyz, valid, hidden):
        self.count += 1
        if (self.count-1) % self.every:
            return
        columns = np.flatnonzero(np.asarray(scan.status) & 1)
        pose = np.asarray(scan.body_to_world)[columns[len(columns)//2]]
        points = xyz[valid]
        r, row, col, ok = _pixels((points-pose[:3, 3])@pose[:3, :3])
        image = np.full((ROWS, COLS), np.inf, dtype=np.float32)
        np.minimum.at(image, (row[ok], col[ok]), r[ok])
        # Nearest return around each direction; unknown where nothing came back.
        nearest = minimum_filter(image, 3, mode=("nearest", "wrap"))
        nearest[~np.isfinite(image)] = np.nan
        self.images.append(nearest.astype(np.float16))
        self.views.append(pose)
        near = r < self.settings.reach+1
        self.hits.append(np.unique(np.floor(points[near]/self.settings.voxel).astype(np.int32), axis=0))

    def move(self, transforms):
        """Follow a correction of the path; it must be small against `voxel`."""
        self.views = [m@v for m, v in zip(transforms[::self.every], self.views)]

    def moving(self, points):
        """Mask of the map points that belong to moving things."""
        s, points = self.settings, np.asarray(points, dtype=float)
        out = np.zeros(len(points), dtype=bool)
        if not self.images:
            return out
        path = np.array([v[:3, 3] for v in self.views])
        above = np.flatnonzero(height_above_ground(points) > s.min_height)
        low, high = path.min(0)-s.reach, path.max(0)+s.reach
        above = above[np.all((points[above] > low) & (points[above] < high), axis=1)]
        if not len(above):
            return out
        origin = np.floor(low/s.voxel).astype(int)-1
        shape = np.ceil(high/s.voxel).astype(int)-origin+2

        def code(v):
            return np.ravel_multi_index((v-origin).T, shape)
        voxel, inverse = np.unique(code(np.floor(points[above]/s.voxel).astype(int)), return_inverse=True)
        centre = (np.column_stack(np.unravel_index(voxel, shape))+origin+.5)*s.voxel
        through, hit = np.zeros(len(voxel), dtype=int), np.zeros(len(voxel), dtype=int)
        for image, pose, cells in zip(self.images, self.views, self.hits):
            cells = cells[np.all((cells >= origin) & (cells < origin+shape), axis=1)]
            seen = np.isin(voxel, code(cells), assume_unique=True)
            hit += seen
            near = np.flatnonzero(np.sum((centre-pose[:3, 3])**2, axis=1) < s.reach**2)
            r, row, col, ok = _pixels((centre[near]-pose[:3, 3])@pose[:3, :3])
            near, r, row, col = near[ok], r[ok], row[ok], col[ok]
            through[near[image[row, col] > r+s.margin]] += 1
        empty = (through >= s.min_through) & (through >= s.share*(through+hit))
        # Bodies: blocks where emptied places are both plenty and the majority.
        blocks = np.floor(centre/s.group).astype(int)
        blocks -= blocks.min(0)
        size = tuple(blocks.max(0)+1)
        total, gone = np.zeros(size), np.zeros(size)
        np.add.at(total, tuple(blocks.T), 1)
        np.add.at(gone, tuple(blocks.T), empty)
        total, gone = uniform_filter(total, 3, mode="constant"), uniform_filter(gone, 3, mode="constant")
        parts, n = label((gone > .5*total) & (gone > 0), np.ones((3, 3, 3)))
        part = parts[tuple(blocks.T)]
        volume = np.bincount(part, weights=empty, minlength=n+1)*s.voxel**3
        volume[0] = 0
        body = volume[part] >= s.min_volume
        out[above] = (body & (through >= hit))[inverse]
        return out
