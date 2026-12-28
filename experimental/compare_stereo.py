"""Compare real rows (paired RGB and depth) with synthetic orchards.

Every photograph belongs permanently to a tuning or a held-out set, stored in a
split file. Adjust presets on the tuning set only; use --set held-out rarely, to
report a result. Both sides pass through identical processing.
"""
import argparse
import csv
import hashlib
import json
import re
from pathlib import Path
import numpy as np
import pyvista as pv
from treemaker.analysis.stereo import Intrinsics, photo_view, read_pair, summarize, synthetic_view
from treemaker.scene.orchard import ROLES

HEIGHTS = np.arange(1.95, 3.6, .1)
WIDTHS = ("<1.2 cm", "1.2-2.5 cm", "2.5-5 cm", ">5 cm")


def seconds(path):
    h, m, s = map(int, re.search(r"(\d\d)-(\d\d)-(\d\d)$", path.stem).groups())
    return 3600*h+60*m+s


def pairs(folder, tolerance=15):
    """Match Depth Viewer RGB exports with the depth map closest in time."""
    depth = sorted(folder.glob("depth_*.png"))
    out = []
    for rgb in sorted(folder.glob("DepthViewer_Left_*.png")):
        best = min(depth, key=lambda d: abs(seconds(d)-seconds(rgb)), default=None)
        if best is not None and abs(seconds(best)-seconds(rgb)) <= tolerance:
            out.append((rgb, best))
    return out


def assign(names, path, fraction=1/3):
    """Read or extend the split file. Existing assignments never change."""
    split = json.loads(path.read_text()) if path.exists() else {}
    new = [n for n in names if n not in split]
    for name in new:
        value = int(hashlib.sha256(name.encode()).hexdigest()[:8], 16)/2**32
        split[name] = "held-out" if value < fraction else "tuning"
    if new:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(split, indent=1, sort_keys=True))
    return split


def pooled(views):
    keys = ("cover", "width_share", "edge_density", "area", "front", "back")
    out = {k: np.array([v[k] for v in views], dtype=float) for k in keys}
    top = np.concatenate([v["top"] for v in views])
    return out, top[top > 2.2]


def report(photo, synthetic):
    (a, ta), (b, tb) = pooled(photo), pooled(synthetic)
    mean = lambda x: np.nanmean(x, axis=0) if np.isfinite(x).any() else x[0]
    rows = [("height_%.2f_m" % z, "cover", *q) for z, *q in zip(HEIGHTS, mean(a["cover"]), a["cover"].std(0), mean(b["cover"]), b["cover"].std(0))]
    rows += [(w, "width_share", *q) for w, *q in zip(WIDTHS, mean(a["width_share"]), a["width_share"].std(0), mean(b["width_share"]), b["width_share"].std(0))]
    rows += [("edge_per_area_1/m", "texture", a["edge_density"].mean(), a["edge_density"].std(), b["edge_density"].mean(), b["edge_density"].std()),
             ("top_height_m", "height", np.median(ta), ta.std(), np.median(tb), tb.std())]
    cover = np.abs(mean(a["cover"])-mean(b["cover"])).sum()/mean(a["cover"]).sum()
    width = np.abs(mean(a["width_share"])-mean(b["width_share"])).sum()/2
    return rows, float(cover), float(width)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("folder", type=Path, help="Folder with DepthViewer_Left_*.png and depth_*.png of one training system")
    p.add_argument("--scene", nargs="+", type=Path, required=True, help="Synthetic orchards with JSON sidecars; flat single rows are sufficient")
    p.add_argument("--split", type=Path, default=Path("private/stereo_split.json"))
    p.add_argument("--set", choices=["tuning", "held-out"], default="tuning")
    p.add_argument("--camera-height", type=float, nargs=2, default=(1.33, 1.53), metavar=("MIN", "MAX"), help="Reject photographs with an implausible ground fit")
    p.add_argument("--views", type=int, default=3)
    p.add_argument("--output", type=Path, help="Optional CSV of pooled statistics")
    args = p.parse_args()
    files = pairs(args.folder)
    if not files:
        p.error("no paired photographs found")
    split = assign([rgb.name for rgb, _ in files], args.split)
    camera, photo, rejected = Intrinsics(), [], 0
    for rgb, depth in files:
        if split[rgb.name] != args.set:
            continue
        try:
            view = photo_view(*read_pair(rgb, depth), camera)
            good = args.camera_height[0] <= view["height"] <= args.camera_height[1]
            values = summarize(view, camera) if good else None
        except ValueError:
            values = None
        if values and values["complete"]:
            photo.append(values)
        else:
            rejected += 1
    if not photo:
        p.error(f"no usable photographs in the {args.set} set")
    height = float(np.median([v["camera_height"] for v in photo]))
    distance = float(np.median([v["row_distance"] for v in photo]))
    synthetic = []
    for path in args.scene:
        layout = json.loads(path.with_suffix(".json").read_text())
        row = np.array([t["origin"] for t in layout["trees"] if t["row"] == 0])
        if np.ptp(row[:, 0]) < 5.6:
            p.error(f"{path.name}: the first row must be at least 5.6 m long")
        scene = pv.read(path)
        for x in np.linspace(row[:, 0].min()+2.8, row[:, 0].max()-2.8, args.views):
            view = synthetic_view(scene, camera, float(x), row[:, 1].mean(), height+row[:, 2].mean(), distance,
                                  (ROLES.index("ground"), ROLES.index("grass")))
            view["height"] = height
            synthetic.append(summarize(view, camera))
    rows, cover, width = report(photo, synthetic)
    print(f"{args.set}: {len(photo)} photographs ({rejected} rejected), {len(synthetic)} synthetic views; camera {height:.2f} m high, {distance:.2f} m from the row")
    print("%-20s %8s %6s %10s %6s" % ("statistic", "photo", "sd", "synthetic", "sd"))
    for name, _, *q in rows:
        print("%-20s %8.3f %6.3f %10.3f %6.3f" % (name, *q))
    print(f"difference: wood cover {cover:.2f}, wood width {width:.2f} (0 = identical)")
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with open(args.output, "w", newline="") as handle:
            out = csv.writer(handle)
            out.writerow(["statistic", "group", "photo", "photo_sd", "synthetic", "synthetic_sd"])
            out.writerows(rows)


if __name__ == "__main__":
    main()
