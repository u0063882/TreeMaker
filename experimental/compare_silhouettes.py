"""Compare pooled wood silhouettes in row photographs and synthetic orchards."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
import pyvista as pv
from matplotlib.image import imread
from treemaker.analysis.silhouette import Camera, pool, render_silhouette, silhouette_statistics, sky_mask
from treemaker.scene.orchard import ROLES

WIDTHS = (.012, .025, .05)
LABELS = ["<1.2", "1.2-2.5", "2.5-5", ">5"]


def views(path, camera, count):
    """Camera positions along the first row, away from the row ends."""
    layout = json.loads(path.with_suffix(".json").read_text())
    length = (layout["count"]-1)*layout["tree_spacing"]
    inset = min(length/2, 1.5*layout["tree_spacing"])
    return np.linspace(inset, length-inset, count)


def score(a, b):
    """Two scale-free differences; 0 means identical pooled statistics."""
    cover = np.abs(a["cover"][0]-b["cover"][0]).sum()/a["cover"][0].sum()
    width = np.abs(a["width_share"][0]-b["width_share"][0]).sum()/2
    return float(cover), float(width)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--photos", nargs="+", type=Path, required=True, help="Folders or image files; wood must stand against sky")
    p.add_argument("--pattern", default="DepthViewer_Left_*.png")
    p.add_argument("--scene", nargs="+", type=Path, required=True, help="Orchard VTP files with JSON sidecars")
    p.add_argument("--views", type=int, default=3, help="Synthetic views per orchard")
    p.add_argument("--focal", type=float, default=740., help="Focal length in pixels (assumed ZED X 2.2 mm)")
    p.add_argument("--distance", type=float, default=2.6, help="Camera to row distance (m)")
    p.add_argument("--camera-height", type=float, default=1.7)
    p.add_argument("--horizon", type=float, default=582., help="Image row of the horizon")
    p.add_argument("--heights", type=float, nargs=2, default=(2.2, 3.5), help="Evaluated range (m), above distant rows")
    p.add_argument("--output", type=Path, default=Path("silhouette_comparison"), help="Stem for CSV and PNG")
    p.add_argument("--no-plot", action="store_true")
    args = p.parse_args()
    files = []
    for item in args.photos:
        files += sorted(item.glob(args.pattern)) if item.is_dir() else [item]
    if not files:
        p.error("no photographs found")
    shape = imread(files[0]).shape[:2]
    camera = Camera(args.focal, args.distance, args.camera_height, args.horizon, shape)
    measure = lambda mask: silhouette_statistics(mask, camera, args.heights, widths=WIDTHS)
    photo = [measure(sky_mask(imread(f))) for f in files]
    synthetic = []
    for path in args.scene:
        scene = pv.read(path)
        for x in views(path, camera, args.views):
            image = render_silhouette(scene, camera, float(x), 0., (ROLES.index("ground"), ROLES.index("grass")))
            synthetic.append(measure(sky_mask(image)))
    a, b = pool(photo), pool(synthetic)
    cover, width = score(a, b)
    height = photo[0]["height"]
    print(f"{len(photo)} photographs, {len(synthetic)} synthetic views")
    print("height (m)   photo   synthetic   (share of view covered by wood)")
    for row in zip(height, a["cover"][0], b["cover"][0]):
        print("%8.2f %9.3f %9.3f" % row)
    print("apparent width (cm):", ", ".join(LABELS))
    print("  photo    ", a["width_share"][0].round(2))
    print("  synthetic", b["width_share"][0].round(2))
    print("edge density (m per m2): photo %.0f, synthetic %.0f" % (a["edge_density"][0], b["edge_density"][0]))
    print(f"difference: cover profile {cover:.2f}, width classes {width:.2f} (0 = identical)")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with open(args.output.with_suffix(".csv"), "w", newline="") as handle:
        out = csv.writer(handle)
        out.writerow(["statistic", "bin", "photo_mean", "photo_sd", "synthetic_mean", "synthetic_sd"])
        for key, names in (("cover", [f"{h:.2f} m" for h in height]), ("width_share", [f"{x} cm" for x in LABELS])):
            for i, name in enumerate(names):
                out.writerow([key, name, *(f"{v:.5f}" for v in (a[key][0][i], a[key][1][i], b[key][0][i], b[key][1][i]))])
        out.writerow(["edge_density", "1/m", *(f"{float(v):.3f}" for v in (*a["edge_density"], *b["edge_density"]))])
    if not args.no_plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 2, figsize=(9, 4), layout="constrained")
        for data, color, name in ((a, "#0072B2", "Photographs"), (b, "#D55E00", "Synthetic")):
            mean, sd = data["cover"]
            axes[0].plot(mean, height, color=color, label=name)
            axes[0].fill_betweenx(height, np.maximum(mean-sd, 0), mean+sd, color=color, alpha=.2, lw=0)
        axes[0].set(xlabel="Share of view covered by wood", ylabel="Height at row plane (m)")
        axes[0].legend(frameon=False)
        for k, (data, color) in enumerate(((a, "#0072B2"), (b, "#D55E00"))):
            axes[1].bar(np.arange(4)+(k-.5)*.38, data["width_share"][0], .36, yerr=data["width_share"][1], color=color, capsize=2)
        axes[1].set_xticks(range(4), LABELS)
        axes[1].set(xlabel="Apparent wood width at row plane (cm)", ylabel="Share of silhouette area")
        for ax in axes:
            ax.spines[["top", "right"]].set_visible(False)
        fig.savefig(args.output.with_suffix(".png"), dpi=200)


if __name__ == "__main__":
    main()
