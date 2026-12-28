"""Map image and build-up animation of a finished SLAM run."""
from pathlib import Path
import numpy as np
from .mapping import height_above_ground


def map_image(points, positions, path, *, band=(.3, 3.5), pixel=.04, title="SLAM map"):
    """Top view of everything standing above the ground, with the driven path."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    height = height_above_ground(points)
    p = points[(height > band[0]) & (height < band[1])]
    if not len(p):
        raise ValueError("no points in the height band")
    lo, hi = np.percentile(p[:, :2], [.2, 99.8], axis=0)
    lo, hi = np.minimum(lo, positions[:, :2].min(0))-1, np.maximum(hi, positions[:, :2].max(0))+1
    bins = np.maximum(((hi-lo)/pixel).astype(int), 1)
    count = np.histogram2d(p[:, 0], p[:, 1], bins=bins, range=np.c_[lo, hi])[0]
    size = hi-lo
    fig, ax = plt.subplots(figsize=(12, float(np.clip(12*size[1]/size[0], 4, 12))+.8))
    ax.imshow(np.log1p(count).T, origin="lower", extent=[lo[0], hi[0], lo[1], hi[1]], cmap="Greys", aspect="equal")
    ax.plot(*positions[:, :2].T, color="tab:red", lw=1.5, label="sensor path")
    ax.plot(*positions[0, :2], "o", color="tab:green", label="start")
    ax.plot(*positions[-1, :2], "s", color="tab:red", label="end")
    ax.set(xlabel="x (m)", ylabel="y (m)", title=f"{title}: points {band[0]}-{band[1]} m above ground")
    ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def animation(points, frame, trajectory, path, *, images=60, fps=10, max_points=300_000, reach=12., size=(1200, 540), seed=0):
    """GIF of the map growing along the path: angled view left, top view right.

    Shows points within `reach` metres of the path; ground is grey and the
    rest is coloured by height.
    """
    import pyvista as pv
    from PIL import Image
    from scipy.spatial import cKDTree
    if images < 2 or fps <= 0:
        raise ValueError("animation needs at least two images and a positive rate")
    position = trajectory.position
    height = height_above_ground(points)
    near = cKDTree(position[:, :2]).query(points[:, :2])[0] < reach
    rng = np.random.default_rng(seed)
    layers = []
    for select, limit in (((height > -.5) & (height <= .2), max_points//5), ((height > .2) & (height < 6), max_points)):
        keep = np.flatnonzero(select & near)
        if len(keep) > limit:
            keep = rng.choice(keep, limit, replace=False)
        keep = keep[np.argsort(np.asarray(frame)[keep], kind="stable")]
        layers.append((points[keep], height[keep], np.asarray(frame)[keep]))
    shown = np.concatenate([position]+[p for p, _, _ in layers])
    centre, span = (shown.min(0)+shown.max(0))/2, np.ptp(shown[:, :2], axis=0)
    wide = span[0] >= span[1]
    side = np.array([.35, -1, 0]) if wide else np.array([1, .35, 0])
    last = np.unique(np.linspace(1, len(trajectory)-1, images).astype(int))
    plot = pv.Plotter(off_screen=True, shape=(1, 2), window_size=size, border=False)
    pictures = []
    try:
        for column in (0, 1):
            plot.subplot(0, column)
            plot.set_background("white")
        for k in last:
            for column in (0, 1):
                plot.subplot(0, column)
                for name, (p, h, f) in zip(("ground", "trees"), layers):
                    n = np.searchsorted(f, k, side="right")
                    if not n:
                        continue
                    cloud = pv.PolyData(p[:n])
                    look = dict(color="lightgrey", point_size=1) if name == "ground" else dict(
                        scalars="height", cmap="viridis", clim=(0, 3), point_size=2, show_scalar_bar=False)
                    if name == "trees":
                        cloud["height"] = h[:n]
                    plot.add_mesh(cloud, name=name, render=False, reset_camera=False, **look)
                plot.add_mesh(pv.lines_from_points(position[:k+1]), color="red", line_width=3, name="path", render=False, reset_camera=False)
                plot.add_mesh(pv.Sphere(radius=.2, center=position[k]), color="red", name="sensor", render=False, reset_camera=False)
            plot.subplot(0, 0)
            plot.camera_position = [centre+side*max(span)*.8+[0, 0, max(span)*.55], centre, (0, 0, 1)]
            plot.subplot(0, 1)
            plot.camera_position = [centre+[0, 0, 100], centre, (0, 1, 0) if wide else (-1, 0, 0)]
            plot.enable_parallel_projection()
            plot.camera.parallel_scale = max(min(span)/2, max(span)/2*size[1]/(size[0]/2))*1.05
            plot.render()
            pictures.append(Image.fromarray(plot.screenshot(return_img=True)).quantize(64))
    finally:
        plot.close()
    pictures[0].save(Path(path), save_all=True, append_images=pictures[1:], duration=int(1000/fps), loop=0, optimize=False)
