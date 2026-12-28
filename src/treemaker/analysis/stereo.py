"""Pooled row statistics from paired RGB and depth images, or synthetic views.

Coordinates per view: X right along the row, Y forward from the camera, Z up
from the ground. Depth separates the nearest row from rows behind it. Results
are distributions over many trees; individual trees are neither stored nor
reconstructed.
"""
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt, label, median_filter
from .silhouette import sky_mask


@dataclass(frozen=True)
class Intrinsics:
    """Rectified left ZED X image, derived from exported point clouds."""
    f: float = 770.3
    cx: float = 965.
    cy: float = 625.
    shape: tuple = (1200, 1920)

    def rays(self):
        """Camera-frame directions with unit forward component (X right, Y forward, Z up)."""
        v, u = np.indices(self.shape)
        return np.stack([(u-self.cx)/self.f, np.ones(self.shape), (self.cy-v)/self.f], axis=-1)


def ground_pose(points, seed=0, tolerance=.03, iterations=300):
    """Rotation to a gravity-like level frame and camera height from the ground plane.

    points are camera-frame coordinates (X right, Y forward, Z up). Assumes level
    ground; orchard slope appears as camera tilt.
    """
    rng = np.random.default_rng(seed)
    q = points[(points[:, 2] < -.9) & (points[:, 1] < 5)]
    if len(q) < 1000:
        raise ValueError("too little visible ground")
    q = q[rng.choice(len(q), min(20000, len(q)), replace=False)]
    best = (0, None, None)
    for _ in range(iterations):
        t = q[rng.choice(len(q), 3, replace=False)]
        m = np.cross(t[1]-t[0], t[2]-t[0])
        size = np.linalg.norm(m)
        if size < 1e-6 or abs(m[2]) < .9*size:
            continue
        m = m/size*np.sign(m[2])
        count = np.count_nonzero(abs(q@m-t[0]@m) < tolerance)
        if count > best[0]:
            best = (count, m, t[0]@m)
    if best[1] is None:
        raise ValueError("no ground plane")
    inliers = q[abs(q@best[1]-best[2]) < tolerance]
    centre = inliers.mean(axis=0)
    up = np.linalg.svd(inliers-centre, full_matrices=False)[2][2]
    up *= np.sign(up[2])
    forward = np.array([0, 1., 0])-up[1]*up
    forward /= np.linalg.norm(forward)
    return np.stack([np.cross(forward, up), forward, up]), float(-centre@up)


def row_distance(level, spacing=.05):
    """Distance to the nearest row, from vertical wood between 0.25 and 0.55 m.

    Trunks and pole feet stand on the row line in all three training systems.
    """
    keep = (level[:, 2] > .25) & (level[:, 2] < .55) & (np.abs(level[:, 0]) < 3) & (level[:, 1] > 1.2) & (level[:, 1] < 4.2)
    count, edges = np.histogram(level[keep, 1], np.arange(1.2, 4.25, spacing))
    smooth = np.convolve(count, np.ones(5), "same")
    if not smooth.max():
        raise ValueError("no trunks found")
    near = edges[:-1][smooth > .6*smooth.max()][0]
    window = keep & (np.abs(level[:, 1]-near-.15) < .35)
    return float(np.median(level[window, 1]))


def attached(mask, z, base=2.1, gap=5):
    """Mask parts connected to wood below a height, bridging small gaps.

    Removes dark clouds and other isolated detections above the canopy.
    """
    parts, _ = label(binary_dilation(mask, iterations=gap))
    keep = np.unique(parts[mask & (z < base) & (z > base-.4)])
    return np.isin(parts, keep[keep > 0])


def structure_statistics(points, width, bins=np.arange(.3, 2.51, .1), pixel_area=None):
    """Depth-based projected area and across-row position by height.

    points come from near_row_points, with Y relative to the row line. Returns
    projected wood area per metre of row and height (m2/m2), and the median
    offset of wood on the camera side and far side of the row line.
    """
    index = np.digitize(points[:, 2], bins)-1
    weight = np.ones(len(points)) if pixel_area is None else pixel_area
    area, front, back = (np.full(len(bins)-1, np.nan) for _ in range(3))
    for i in range(len(bins)-1):
        k = index == i
        area[i] = weight[k].sum()/(width*(bins[i+1]-bins[i]))
        y = points[k, 1]
        for out, side in ((front, y[y < -.10]), (back, y[y > .10])):
            if len(side) > 50:
                out[i] = np.median(side)
    return dict(area=area, front=front, back=back)


def summarize(view, intrinsics, half_width=2.6, step=2):
    """All statistics of one photographic or synthetic view."""
    points = near_row_points(view["depth"], intrinsics, view["rotation"], view["height"], view["distance"],
                             half_width=half_width, step=step)
    pixel_area = ((points[:, 1]+view["distance"])*step/intrinsics.f)**2
    return {**view_statistics(intrinsics=intrinsics, half_width=half_width, **view),
            **structure_statistics(points, 2*half_width, pixel_area=pixel_area),
            "complete": row_is_complete(points, half_width), "camera_height": view["height"], "row_distance": view["distance"]}


def row_is_complete(points, half_width=2.6, windows=3):
    """False when part of the view has no row, for example beyond a row end.

    Windows are wider than the largest tree spacing (1.5 m).
    """
    k = (points[:, 2] > 1) & (points[:, 2] < 2)
    count, _ = np.histogram(points[k, 0], np.linspace(-half_width, half_width, windows+1))
    return bool((count > .25*np.median(count)).all() and np.median(count) > 0)


def view_statistics(wood, depth, intrinsics, rotation, height, distance,
                    half_depth=1.1, half_width=2.6, bins=np.arange(1.9, 3.61, .1),
                    widths=(.012, .025, .05), top_window=1.):
    """Statistics of the nearest row above eye level.

    wood is a silhouette mask, depth is forward distance in metres with NaN
    where unknown. Wood without depth is assigned to the nearest row, because
    stereo loses thin twigs in front of the sky.
    """
    rays = intrinsics.rays()@rotation.T
    smooth = median_filter(np.nan_to_num(depth, nan=0.), size=5)
    known = smooth > 0
    forward = np.where(known, smooth*rays[..., 1], distance)
    other = known & (np.abs(forward-distance) > half_depth) & (forward < 14)
    forward = np.where(np.abs(forward-distance) > half_depth, distance, forward)
    scale = forward/rays[..., 1]
    z = height+scale*rays[..., 2]
    x = scale*rays[..., 0]
    zone = np.abs(distance*rays[..., 0]/rays[..., 1]) < half_width
    near = wood & ~other & zone
    near &= attached(near, z)
    band_z = height+distance*rays[..., 2]/rays[..., 1]
    cover = []
    for a, b in zip(bins[:-1], bins[1:]):
        size = np.count_nonzero(zone & (band_z >= a) & (band_z < b))
        cover.append(np.count_nonzero(near & (z >= a) & (z < b))/max(size, 1))
    top = []
    for a in np.arange(-half_width, half_width-top_window+1e-9, top_window):
        k = near & (x >= a) & (x < a+top_window) & (z > 1.9)
        if np.count_nonzero(k) > 200:
            # 30 px: ignore isolated mask noise above the tree.
            top.append(np.sort(z[k])[-30])
    band = near & (z > 2.2)
    area = max(np.count_nonzero(band), 1)
    pixels = intrinsics.f/distance
    inside = distance_transform_edt(band)
    remain = []
    for width in widths:
        radius = width*pixels/2
        core = inside > radius
        remain.append(np.count_nonzero((distance_transform_edt(~core) <= radius) & band)/area if core.any() else 0.)
    edges = np.count_nonzero(np.diff(band, axis=0))+np.count_nonzero(np.diff(band, axis=1))
    return dict(cover=np.array(cover), top=np.array(top), width_share=-np.diff(np.r_[1., remain, 0.]),
                edge_density=edges*np.pi/4/area*pixels)


def near_row_points(depth, intrinsics, rotation, height, distance, half_depth=1.1, half_width=2.6, step=2):
    """Level-frame points of the nearest row, relative to the row line."""
    rays = intrinsics.rays()[::step, ::step]
    d = depth[::step, ::step]
    keep = np.isfinite(d)
    p = (rays[keep]*d[keep][:, None])@rotation.T
    p[:, 2] += height
    p[:, 1] -= distance
    return p[(np.abs(p[:, 1]) < half_depth) & (np.abs(p[:, 0]) < half_width) & (p[:, 2] > .12)]


def read_pair(rgb_path, depth_path):
    """RGB image and depth in metres from Depth Viewer PNG exports (uint16 mm)."""
    from PIL import Image
    rgb = np.asarray(Image.open(rgb_path).convert("RGB"))
    raw = np.asarray(Image.open(depth_path)).astype(float)
    raw[(raw <= 0) | (raw >= 65535)] = np.nan
    return rgb, raw/1000


def photo_view(rgb, depth, intrinsics, seed=0):
    """Pose, row distance and wood mask for one photograph."""
    rays = intrinsics.rays()
    keep = np.isfinite(depth)
    rotation, height = ground_pose(rays[keep]*depth[keep][:, None], seed)
    level = (rays[keep]*depth[keep][:, None])@rotation.T
    level[:, 2] += height
    return dict(wood=sky_mask(rgb), depth=depth, rotation=rotation, height=height, distance=row_distance(level))


def synthetic_view(scene, intrinsics, x, y_row, height, distance, exclude=(), half_depth=1.1):
    """Mask and depth of one synthetic row, seen by a level camera like the photographs.

    Rows behind are left out, as depth removes them from the photographs. The
    result fits view_statistics and near_row_points. Stereo noise is not simulated.
    """
    import pyvista as pv
    centers = scene.cell_centers().points
    keep = ~np.isin(scene.cell_data["organ_type"], list(exclude)) & (np.abs(centers[:, 1]-y_row) < half_depth)
    rows, columns = intrinsics.shape
    plot = pv.Plotter(off_screen=True, window_size=(columns, rows), lighting="none")
    plot.enable_anti_aliasing("ssaa")
    plot.set_background("white")
    plot.add_mesh(scene.extract_cells(np.flatnonzero(keep)), color="black", lighting=False)
    view = plot.camera
    view.position = (x, y_row-distance, height)
    view.focal_point = (x, y_row, height)
    view.up = (0, 0, 1)
    view.view_angle = np.degrees(2*np.arctan(rows/2/intrinsics.f))
    view.SetWindowCenter((columns/2-intrinsics.cx)/(columns/2), (intrinsics.cy-rows/2)/(rows/2))
    view.clipping_range = (.3, 12)
    image = plot.screenshot(return_img=True)[..., :3]
    depth = -np.asarray(plot.get_image_depth(fill_value=np.nan), dtype=float)
    plot.close()
    # Locate the row exactly as in photographs (visible trunk surfaces).
    keep = np.isfinite(depth)
    level = intrinsics.rays()[keep]*depth[keep][:, None]
    level[:, 2] += height
    return dict(wood=sky_mask(image), depth=depth, rotation=np.eye(3), height=height, distance=row_distance(level))
