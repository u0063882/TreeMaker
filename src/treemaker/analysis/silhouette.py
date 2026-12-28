"""Aggregate wood-against-sky statistics for photographs and synthetic views.

Only pooled statistics are produced: silhouette cover by height, wood width
classes and edge density. Nothing here traces or stores individual trees.
"""
from dataclasses import dataclass
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter, grey_closing, zoom


@dataclass(frozen=True)
class Camera:
    """Level pinhole camera facing a row. Pixels for the full image, metres."""
    focal: float = 740.      # assumed for a ZED X 2.2 mm lens at 1920 px width
    distance: float = 2.6    # camera to row centre plane
    height: float = 1.7
    horizon: float = 582.    # image row of the horizon
    shape: tuple = (1200, 1920)

    @property
    def scale(self):
        """Pixels per metre at the row centre plane."""
        return self.focal/self.distance

    def rows(self, z):
        """Image row of height z at the row centre plane."""
        return self.horizon-(np.asarray(z, dtype=float)-self.height)*self.scale


def sky_mask(image, contrast=.62, background_px=121):
    """Boolean wood mask: clearly darker than the locally brightest sky.

    Local background handles clouds and gradients. Valid only above the canopy
    clutter of distant rows, with sky behind. Very thin twigs may be missed.
    """
    image = np.asarray(image, dtype=float)
    gray = image[..., :3].mean(axis=-1) if image.ndim == 3 else image
    if gray.ndim != 2 or not np.isfinite(gray).all():
        raise ValueError("expected a finite greyscale or RGB image")
    small = gray[::8, ::8]
    size = max(3, int(round(background_px/8)) | 1)
    background = gaussian_filter(grey_closing(small, size=(size, size)), 1.5)
    background = zoom(background, np.array(gray.shape)/background.shape, order=1)
    return gray < contrast*np.maximum(background, 1e-9)


def silhouette_statistics(mask, camera, heights=(2.2, 3.5), bins=13,
                          widths=(.012, .025, .05)):
    """Pooled silhouette statistics between two heights at the row plane.

    Returns cover per height bin, share of silhouette area by apparent width
    class (morphological opening) and edge length per silhouette area (1/m).
    """
    if mask.shape != tuple(camera.shape):
        raise ValueError("mask does not match camera shape")
    edges = np.linspace(*heights, bins+1)
    rows = np.round(camera.rows(edges)).astype(int)
    if rows[-1] < 0 or rows[0] > mask.shape[0]:
        raise ValueError("height range outside image")
    cover = np.array([mask[b:a].mean() for a, b in zip(rows[:-1], rows[1:])])
    band = mask[rows[-1]:rows[0]]
    area = band.sum()
    inside = distance_transform_edt(np.pad(band, 1))[1:-1, 1:-1]
    remaining = []
    for width in widths:
        # Opening with a disc of the given apparent diameter, in pixels.
        radius = width*camera.scale/2
        core = inside > radius
        opened = distance_transform_edt(~core) <= radius if core.any() else core
        remaining.append((opened & band).sum()/max(area, 1))
    shares = -np.diff(np.r_[1., remaining, 0.])
    perimeter = np.count_nonzero(np.diff(band, axis=0))+np.count_nonzero(np.diff(band, axis=1))
    return dict(height=(edges[:-1]+edges[1:])/2, cover=cover, width_share=shares,
                edge_density=float(perimeter*np.pi/4/max(area, 1)*camera.scale))


def pool(statistics):
    """Mean and standard deviation across images."""
    if not statistics:
        raise ValueError("no images")
    keys = ("cover", "width_share", "edge_density")
    return {k: (np.mean([s[k] for s in statistics], axis=0),
                np.std([s[k] for s in statistics], axis=0)) for k in keys}


def render_silhouette(scene, camera, x, y_row, exclude=()):
    """Greyscale view of a labelled orchard, looking along +Y at one row.

    exclude lists organ_type indices left out, normally ground and grass.
    """
    import pyvista as pv
    keep = ~np.isin(scene.cell_data["organ_type"], list(exclude))
    keep &= scene.cell_centers().points[:, 1] > y_row-.5*camera.distance
    part = scene.extract_cells(np.flatnonzero(keep))
    height, width = camera.shape
    plot = pv.Plotter(off_screen=True, window_size=(width, height), lighting="none")
    plot.enable_anti_aliasing("ssaa")
    plot.set_background("white")
    plot.add_mesh(part, color="black", lighting=False)
    view = plot.camera
    view.position = (x, y_row-camera.distance, camera.height)
    view.focal_point = (x, y_row, camera.height)
    view.up = (0, 0, 1)
    view.view_angle = np.degrees(2*np.arctan(height/2/camera.focal))
    # Principal point is assumed at the image centre; the horizon offset is a
    # vertical window shift, equivalent to a slightly tilted rectified view.
    view.SetWindowCenter(0, (camera.horizon-height/2)/(height/2))
    view.clipping_range = (.05, 200)
    image = plot.screenshot(return_img=True)
    plot.close()
    return image[..., :3].mean(axis=-1)
