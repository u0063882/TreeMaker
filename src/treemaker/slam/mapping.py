"""Point-cloud map from measured returns, thinned but never averaged."""
import numpy as np
import pyvista as pv
from scipy.ndimage import distance_transform_edt, minimum_filter
from scipy.stats import binned_statistic_2d

CHANNELS = ("REFLECTIVITY", "SIGNAL", "NEAR_IR")


def thin(points, size):
    """Indices of one measured point per voxel."""
    _, index = np.unique(np.floor(np.asarray(points)/size).astype(np.int64), axis=0, return_index=True)
    return index


def height_above_ground(points, cell=.5):
    """Height over the low points nearby; follows slopes, not small bumps."""
    xy, z = points[:, :2], points[:, 2]
    low = xy.min(0)
    shape = np.maximum(np.ceil((np.ptp(xy, axis=0)+1e-6)/cell).astype(int), 1)
    edges = [low[i]+cell*np.arange(shape[i]+1) for i in (0, 1)]
    def ground(v):
        return np.percentile(v, 5) if len(v) >= 5 else np.nan
    grid = binned_statistic_2d(*xy.T, z, ground, bins=edges).statistic
    empty = np.isnan(grid)
    if empty.all():
        return z-z.min()
    grid = grid[tuple(distance_transform_edt(empty, return_distances=False, return_indices=True))]
    grid = minimum_filter(grid, 3)
    i, j = np.minimum(((xy-low)/cell).astype(int), shape-1).T
    return z-grid[i, j]


class MapBuilder:
    """Consumer for run_slam that keeps first returns with their sensor channels.

    Standing things scanned from within `near` metres keep one point per
    `detail` voxel, so that small branches survive; ground and far points keep
    one per `voxel`. `hits` counts the returns that a kept point stands for.
    """

    def __init__(self, voxel=.04, detail=.01, near=8., ground=.2):
        self.voxel, self.detail, self.near, self.ground = voxel, min(detail or voxel, voxel), near, ground
        self.blocks, self.count = [], 0

    def __call__(self, scan, xyz, valid, hidden):
        pixels = np.flatnonzero(valid)
        points = xyz.reshape(-1, 3)[pixels]
        close = scan.field("RANGE").ravel()[pixels] < self.near*1000
        keep, hits = self._select(points, close, np.ones(len(points), dtype=np.uint32))
        block = dict(xyz=points[keep].astype(np.float32), frame=np.full(len(keep), self.count, dtype=np.uint32),
                     hits=hits, close=close[keep])
        for name in CHANNELS:
            if scan.has_field(name):
                block[name.lower()] = scan.field(name).ravel()[pixels[keep]]
        self.blocks.append(block)
        self.count += 1

    def move(self, transforms):
        """Apply one map transform per frame, before cloud()."""
        for block, m in zip(self.blocks, transforms):
            block["xyz"] = (block["xyz"].astype(float)@m[:3, :3].T+m[:3, 3]).astype(np.float32)

    def _select(self, points, fine, weight):
        keep, hits = [], []
        for part, size in ((np.flatnonzero(fine), self.detail), (np.flatnonzero(~fine), self.voxel)):
            if len(part):
                _, first, inverse = np.unique(np.floor(points[part]/size).astype(np.int64), axis=0, return_index=True, return_inverse=True)
                keep.append(part[first])
                hits.append(np.bincount(inverse.ravel(), weights=weight[part]).astype(np.uint32))
        return (np.concatenate(keep), np.concatenate(hits)) if keep else (np.zeros(0, dtype=int), np.zeros(0, dtype=np.uint32))

    def cloud(self):
        data = {k: np.concatenate([b[k] for b in self.blocks]) for k in self.blocks[0]}
        points = data.pop("xyz")
        fine = data.pop("close") & (height_above_ground(points.astype(float)) > self.ground)
        keep, hits = self._select(points, fine, data.pop("hits"))
        cloud = pv.PolyData(points[keep])
        for name, values in data.items():
            cloud[name] = values[keep]
        cloud["hits"] = hits
        return cloud
