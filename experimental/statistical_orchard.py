"""Native orchard viewer and labelled scene export in metres."""
import argparse
import json
from pathlib import Path
import numpy as np
import pyvista as pv
from treemaker.scene.orchard import build_scene, poly, ROLES, COLORS, STATS

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--preset",choices=STATS,default="chandelier")
    p.add_argument("--rows",type=int,default=8)
    p.add_argument("--count",type=int,default=8)
    p.add_argument("--tree-spacing",type=float,default=1.5)
    p.add_argument("--row-spacing",type=float,default=3.5)
    p.add_argument("--plant-jitter-x",type=float,default=.10,help="Maximum along-row planting deviation in metres")
    p.add_argument("--plant-jitter-y",type=float,default=.05,help="Maximum across-row planting deviation in metres")
    p.add_argument("--row-jitter",type=float,default=.04,help="Maximum shared row offset in metres")
    p.add_argument("--ground-amplitude",type=float,default=.08,help="Maximum terrain elevation deviation in metres")
    p.add_argument("--bare-strip-width",type=float,default=1.,help="Total bare soil width centred on each row (m)")
    p.add_argument("--no-grass",action="store_true")
    p.add_argument("--post-every",type=int,default=4,help="Number of trees between trellis posts")
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--height-variation",type=float,default=.025)
    p.add_argument("--bend-probability",type=float,default=.12)
    for flag in ["bark","preview","framework-only","no-supports","no-ground","no-show"]:
        p.add_argument("--"+flag,action="store_true")
    p.add_argument("--output",type=Path,default=Path("orchard_8x8.vtp"))
    p.add_argument("--load",type=Path,help="Open an existing VTP without regenerating")
    args=p.parse_args()
    if args.load:
        scene=pv.read(args.load)
    else:
        if args.post_every<1: p.error("post interval must be positive")
        if min(args.rows,args.count)<1 or min(args.tree_spacing,args.row_spacing)<=0: p.error("positive counts and spacing required")
        if not 0<=args.plant_jitter_x<args.tree_spacing/2 or not 0<=args.plant_jitter_y or not 0<=args.row_jitter or args.plant_jitter_y+args.row_jitter>=args.row_spacing/2: p.error("invalid planting jitter")
        if not np.isfinite(args.ground_amplitude) or args.ground_amplitude<0: p.error("invalid ground amplitude")
        if not 0<=args.height_variation<=.15 or not 0<=args.bend_probability<=1: p.error("invalid variation or probability")
        if args.output.suffix.lower()!=".vtp": p.error("output must end in .vtp")
        scene,records=build_scene(args)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        scene.save(args.output,binary=True)
        meta={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
        meta.update(units="m",organ_types=ROLES,trees=records)
        args.output.with_suffix(".json").write_text(json.dumps(meta,indent=2))
        print(f"Saved {args.output} ({args.output.stat().st_size/1e6:.1f} MB)")
    print(f"{scene.n_points:,} vertices; {scene.n_cells:,} cells")
    if not args.no_show:
        plot=pv.Plotter()
        plot.add_mesh(scene,scalars="rgb",rgb=True,preference="cell",show_scalar_bar=False)
        plot.add_axes()
        plot.show_grid()
        plot.view_isometric()
        plot.show()

if __name__=="__main__":
    main()
