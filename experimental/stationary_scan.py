"""Stationary idealized OS0 scan of a labelled VTP orchard."""
import argparse
from pathlib import Path
import time
import numpy as np
import pyvista as pv
from treemaker.scene.surface import extract_surface
import trimesh
from lidar import scan, prepare_scene
from statistical_orchard import ROLES, COLORS

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--backend",choices=["embree","numba"],default="embree")
    p.add_argument("--scene",type=Path,default=Path("orchard_8x8.vtp"))
    p.add_argument("--xy",type=float,nargs=2,help="Sensor world X Y in metres")
    p.add_argument("--yaw",type=float,default=90.,help="Sensor yaw in degrees; default window faces across row")
    p.add_argument("--height",type=float,default=2.)
    p.add_argument("--columns",type=int,choices=[512,1024,2048],default=None)
    p.add_argument("--max-range",type=float,default=50.)
    p.add_argument("--calibration",type=Path,default=Path(__file__).with_name("default_os0.json"),help="Editable synthetic default or local factory metadata")
    p.add_argument("--idealized",action="store_true",help="Use legacy uniform radial geometry")
    p.add_argument("--full-azimuth",action="store_true",help="Ignore metadata acquisition window")
    p.add_argument("--output",type=Path,default=Path("stationary_scan"))
    p.add_argument("--no-show",action="store_true")
    args=p.parse_args()
    if args.idealized: args.calibration=None
    if args.height<=0 or args.max_range<=.3: p.error("invalid height or range")
    total_start=time.perf_counter()
    print('Loading orchard...',flush=True)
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
    ground=extract_surface(scene.extract_cells(np.flatnonzero(np.isin(scene.cell_data["organ_type"],[ROLES.index("ground"),ROLES.index("grass")]))))
    if not ground.n_cells: p.error("scene must include ground")
    hits,_=ground.ray_trace([*xy,scene.bounds[5]+10],[*xy,scene.bounds[4]-10],first_point=True)
    if np.asarray(hits).size!=3: p.error("sensor XY outside ground")
    position=np.array([*xy,float(np.asarray(hits).reshape(3)[2])+args.height])
    faces=scene.faces.reshape(-1,4)[:,1:]
    mesh=trimesh.Trimesh(vertices=scene.points,faces=faces,process=False)
    options={}
    columns=args.columns or 1024
    window=None
    if args.calibration:
        import json
        meta=json.loads(args.calibration.read_text())
        fmt=meta.get("lidar_data_format",{})
        native_columns=int(fmt.get("columns_per_frame",2048))
        columns=args.columns or native_columns
        if not args.full_azimuth and "column_window" in fmt:
            if columns!=native_columns: p.error("metadata window requires native column count or --full-azimuth")
            window=fmt["column_window"]
        intr=meta.get("beam_intrinsics",meta)
        el=np.asarray(intr["beam_altitude_angles"],dtype=float)
        az=np.asarray(intr["beam_azimuth_angles"],dtype=float)
        if el.shape!=(128,) or az.shape!=(128,) or not np.isfinite(el).all() or not np.isfinite(az).all():
            p.error("expected 128 finite beam angles")
        options=dict(calibration=meta)
    print("Sensor position:",position,flush=True)
    active_count=columns if window is None else (window[1]-window[0])%columns+1
    print(f"Scene loading and setup: {time.perf_counter()-total_start:.2f} s",flush=True)
    print(f"Tracing {128*active_count:,} rays against {len(faces):,} triangles...",flush=True)
    t=time.perf_counter()
    print('Backend:',args.backend,flush=True)
    prepared=prepare_scene(mesh,backend=args.backend)
    build_seconds=time.perf_counter()-t
    print(f"Acceleration structure: {build_seconds:.2f} s",flush=True)
    tscan=time.perf_counter()
    result=scan(mesh,position,euler_deg=(0,0,args.yaw),columns=columns,max_range=args.max_range,prepared=prepared,column_window=window,**options)
    cold_seconds=time.perf_counter()-tscan
    print(f"First scan (including initialization): {cold_seconds:.2f} s",flush=True)
    tscan=time.perf_counter()
    result=scan(mesh,position,euler_deg=(0,0,args.yaw),columns=columns,max_range=args.max_range,prepared=prepared,column_window=window,**options)
    warm_seconds=time.perf_counter()-tscan
    print(f"Warm scan: {warm_seconds:.2f} s",flush=True)
    print(f"Throughput: {128*active_count/max(warm_seconds,1e-9):,.0f} rays/s",flush=True)
    if window is not None:
        start,end=window
        col=result["column"]
        keep=(col>=start)&(col<=end) if start<=end else (col>=start)|(col<=end)
        for key in ["xyz","xyz_sensor","range","true_range","face_id","ring","column"]:
            result[key]=result[key][keep]
        active=np.arange(columns)
        active=(active>=start)&(active<=end) if start<=end else (active>=start)|(active<=end)
        result["range_image"][:,~active]=np.nan
    result["columns_per_frame"]=columns
    result["column_window"]=np.asarray(window if window is not None else [0,columns-1])
    for key in ["tree_id","branch_id","organ_type","support_id"]:
        result[key]=np.asarray(scene.cell_data[key])[result["face_id"]]
    result["ground_z"]=position[2]-args.height
    result["calibrated_beam_angles"]=bool(args.calibration)
    result["coordinate_model"]="ouster_sensor" if args.calibration else "idealized"
    result["range_convention"]="ouster_reported_m" if args.calibration else "radial_m"
    cloud=pv.PolyData(result["xyz"])
    for key in ["range","true_range","face_id","ring","column","tree_id","branch_id","organ_type","support_id"]:
        cloud.point_data[key]=result[key]
    cloud.point_data["height"]=result["xyz"][:,2]
    result["height"]=result["xyz"][:,2]
    result["backend"]=args.backend
    result["build_seconds"]=build_seconds
    result["cold_scan_seconds"]=cold_seconds
    result["warm_scan_seconds"]=warm_seconds
    args.output.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(args.output.with_suffix(".npz"),**result)
    cloud.save(args.output.with_suffix(".vtp"))
    print(f"{cloud.n_points:,} returns; total elapsed (including loading, both scans and export): {time.perf_counter()-total_start:.2f} s",flush=True)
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
        plot.add_text(f"OS0 first returns | warm scan: {warm_seconds:.2f} s")
        if cloud.n_points:
            plot.add_mesh(cloud,scalars="height",cmap="viridis",point_size=3,scalar_bar_args={"title":"Z (m)"})
        plot.add_mesh(pv.Sphere(radius=.10,center=position),color="red")
        plot.add_axes()
        plot.link_views()
        plot.view_isometric()
        plot.show()

if __name__=="__main__":
    main()
