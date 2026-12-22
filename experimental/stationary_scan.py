"""Stationary idealized OS0 scan of a labelled VTP orchard."""
import argparse
from pathlib import Path
import time
import numpy as np
import pyvista as pv
import trimesh
from lidar import scan
from statistical_orchard import ROLES, COLORS

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--scene",type=Path,default=Path("orchard_8x8.vtp"))
    p.add_argument("--xy",type=float,nargs=2,help="Sensor world X Y in metres")
    p.add_argument("--height",type=float,default=2.)
    p.add_argument("--columns",type=int,choices=[512,1024,2048],default=1024)
    p.add_argument("--max-range",type=float,default=50.)
    p.add_argument("--calibration",type=Path,help="Ouster metadata JSON containing beam_altitude_angles and beam_azimuth_angles")
    p.add_argument("--output",type=Path,default=Path("stationary_scan"))
    p.add_argument("--no-show",action="store_true")
    args=p.parse_args()
    if args.height<=0 or args.max_range<=.3: p.error("invalid height or range")
    scene=pv.read(args.scene).triangulate()
    for key in ["tree_id","branch_id","organ_type","support_id"]:
        if key not in scene.cell_data: p.error("missing scene label "+key)
    if args.xy is None:
        import json
        meta=json.loads(args.scene.with_suffix(".json").read_text())
        if meta["rows"]<2: p.error("specify --xy for a single row")
        middle=(meta["rows"]-2)//2
        xy=[(meta["count"]-1)*meta["tree_spacing"]/2,(middle+.5)*meta["row_spacing"]]
    else:
        xy=args.xy
    ground=scene.extract_cells(np.flatnonzero(scene.cell_data["organ_type"]==ROLES.index("ground"))).extract_surface()
    if not ground.n_cells: p.error("scene must include ground")
    hits,_=ground.ray_trace([*xy,scene.bounds[5]+10],[*xy,scene.bounds[4]-10],first_point=True)
    if np.asarray(hits).size!=3: p.error("sensor XY outside ground")
    position=np.array([*xy,float(np.asarray(hits).reshape(3)[2])+args.height])
    faces=scene.faces.reshape(-1,4)[:,1:]
    mesh=trimesh.Trimesh(vertices=scene.points,faces=faces,process=False)
    options={}
    if args.calibration:
        import json
        meta=json.loads(args.calibration.read_text())
        intr=meta.get("beam_intrinsics",meta)
        el=np.asarray(intr["beam_altitude_angles"],dtype=float)
        az=np.asarray(intr["beam_azimuth_angles"],dtype=float)
        if el.shape!=(128,) or az.shape!=(128,) or not np.isfinite(el).all() or not np.isfinite(az).all():
            p.error("expected 128 finite beam angles")
        # Ouster beam azimuth corrections use the opposite sign to our CCW convention.
        options=dict(elevations=el,azimuth_offsets=-az)
    print("Sensor position:",position,flush=True)
    print(f"Tracing {128*args.columns:,} rays against {len(faces):,} triangles...",flush=True)
    t=time.perf_counter()
    result=scan(mesh,position,columns=args.columns,max_range=args.max_range,**options)
    for key in ["tree_id","branch_id","organ_type","support_id"]:
        result[key]=np.asarray(scene.cell_data[key])[result["face_id"]]
    result["ground_z"]=position[2]-args.height
    result["calibrated_beam_angles"]=bool(args.calibration)
    cloud=pv.PolyData(result["xyz"])
    for key in ["range","true_range","face_id","ring","column","tree_id","branch_id","organ_type","support_id"]:
        cloud.point_data[key]=result[key]
    cloud.point_data["rgb"]=COLORS[result["organ_type"]]
    args.output.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(args.output.with_suffix(".npz"),**result)
    cloud.save(args.output.with_suffix(".vtp"))
    print(f"{cloud.n_points:,} returns in {time.perf_counter()-t:.1f} s")
    for i,role in enumerate(ROLES):
        n=np.count_nonzero(result["organ_type"]==i)
        if n: print(f"  {role}: {n:,}")
    if not args.no_show:
        plot=pv.Plotter(shape=(1,2))
        plot.subplot(0,0)
        plot.add_text("Orchard geometry")
        plot.add_mesh(scene,scalars="rgb",rgb=True,preference="cell",show_scalar_bar=False)
        plot.add_mesh(pv.Sphere(radius=.10,center=position),color="red")
        plot.add_axes()
        plot.subplot(0,1)
        plot.add_text("OS0 first returns")
        if cloud.n_points:
            plot.add_mesh(cloud,scalars="rgb",rgb=True,point_size=3,show_scalar_bar=False)
        plot.add_mesh(pv.Sphere(radius=.10,center=position),color="red")
        plot.add_axes()
        plot.link_views()
        plot.view_isometric()
        plot.show()

if __name__=="__main__":
    main()
