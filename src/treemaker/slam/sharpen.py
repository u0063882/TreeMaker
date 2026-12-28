"""Pull the points of a map together across branches, for a sharper picture.

Every point moves towards the weighted middle of its neighbours, but only in
directions in which these lie about as close together as the measuring noise:
towards the axis of a twig, onto the surface of a trunk, never along either
(anisotropic mean shift). Thickness is not preserved: do not measure diameters
on sharpened points.
"""
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from scipy.spatial import cKDTree


def sharpen(points, weight=None, *, noise=.012, reach=.04, rounds=2, neighbours=100, workers=4, block=20_000):
    """Displacement (N, 3) in metres. weight: returns that each point stands for."""
    start = np.asarray(points, dtype=float)
    weight = np.ones(len(start)) if weight is None else np.asarray(weight, dtype=float)
    now = start.copy()
    k = min(neighbours, len(start))
    if k < 5:
        return np.zeros_like(start)

    def pull(tree, now, a):
        p = now[a:a+block]
        distance, index = tree.query(p, k=k, distance_upper_bound=reach)
        near = np.isfinite(distance)
        index = np.where(near, index, 0)
        w = np.where(near, weight[index]*np.exp(-2*(np.where(near, distance, 0)/reach)**2), 0)
        total = w.sum(1)
        offset = now[index]-p[:, None]
        middle = np.einsum("nk,nkj->nj", w, offset)/total[:, None]
        offset -= middle[:, None]
        spread = np.einsum("nki,nkj->nij", offset*w[..., None], offset)/total[:, None, None]
        size, axes = np.linalg.eigh(spread)
        share = np.minimum(noise**2/np.maximum(size, 1e-12), 1)
        share[:, 2] = 0  # never along the branch
        share[near.sum(1) < 5] = 0
        along = np.einsum("nji,nj->ni", axes, middle)
        return p+np.einsum("nij,nj->ni", axes, share*along)

    with ThreadPoolExecutor(workers) as pool:
        for _ in range(rounds):
            tree = cKDTree(now)
            now = np.concatenate(list(pool.map(lambda a: pull(tree, now, a), range(0, len(now), block))))
    return now-start
