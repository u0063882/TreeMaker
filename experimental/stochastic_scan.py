"""Animate independent measurement noise on a calibrated stationary reference."""
import argparse
import json
from pathlib import Path
import numpy as np
import pyvista as pv
from scipy.spatial.transform import Rotation
from treemaker.lidar.ouster import beam_geometry
from treemaker.lidar.stochastic import PROFILES, perturb


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--reference",type=Path,default=Path("stationary_calibrated.npz"))
    p.add_argument("--calibration",type=Path,default=Path(__file__).with_name("default_os0.json"),help="Editable synthetic default or local factory metadata")
    p.add_argument("--profile",choices=PROFILES,default="rev7")
    p.add_argument("--frames",type=int,default=20)
    p.add_argument("--fps",type=int,default=10)
    p.add_argument("--jitter-mm",type=float)
    p.add_argument("--dropout",type=float)
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--output",type=Path,default=Path("stochastic_output"))
    p.add_argument("--focus",type=float,nargs=3,help="World XYZ centre of detail view")
    p.add_argument("--radius",type=float,default=.75,help="Detail crop radius in metres")
    p.add_argument("--min-range",type=float,default=.5)
    p.add_argument("--max-range",type=float,default=50.)
    args=p.parse_args()
    if args.frames<1 or args.fps<1 or args.radius<=0:
        p.error("invalid animation settings")
    with np.load(args.reference,allow_pickle=False) as data:
        ref={k:data[k] for k in data.files}
    if str(ref.get("coordinate_model"))!="ouster_sensor":
        p.error("reference must be a calibrated stationary scan")
    if not np.allclose(ref["range"],ref["true_range"],rtol=0,atol=1e-10):
        p.error("reference must be noiseless")
    meta=json.loads(args.calibration.read_text())
    columns=ref["range_image"].shape[1]
    origins,directions,offset=beam_geometry(meta,columns,np.arange(columns))
    ids=ref["ring"]*columns+ref["column"]
    rotation=Rotation.from_euler("xyz",ref["euler_deg"],degrees=True)
    expected=origins[ids]+directions[ids]*(ref["range"]-offset)[:,None]
    if not np.allclose(expected,ref["xyz_sensor"],atol=1e-6,rtol=0):
        p.error("calibration does not match reference projection")
    dirs=rotation.apply(directions[ids])
    jitter=PROFILES[args.profile]["jitter_mm"] if args.jitter_mm is None else args.jitter_mm
    dropout=(0. if args.profile=="ideal" else .02) if args.dropout is None else args.dropout
    quantization=0. if args.profile=="ideal" else 1.
    if args.output.exists() and any(args.output.iterdir()):
        p.error("output directory must be empty")
    args.output.mkdir(parents=True,exist_ok=True)
    select=np.ones(len(ids),dtype=bool)
    if args.focus is not None:
        select=np.linalg.norm(ref["xyz"]-args.focus,axis=1)<=args.radius
    if not select.any():
        p.error("no points in selected view")
    z=ref["xyz"][select,2]
    clim=(float(z.min()),float(z.max()+1e-9))
    plot=pv.Plotter(off_screen=True,window_size=(1100,800))
    cloud=pv.PolyData(ref["xyz"][select])
    cloud["height"]=z
    plot.add_mesh(cloud,scalars="height",cmap="viridis",clim=clim,point_size=3)
    plot.view_isometric()
    plot.reset_camera()
    camera=plot.camera_position
    plot.open_gif(str(args.output/"scan.gif"),fps=args.fps)
    count=np.zeros(len(ids),dtype=int)
    sums=np.zeros(len(ids))
    squares=np.zeros(len(ids))
    try:
        for i in range(args.frames):
            frame=perturb(ref,dirs,jitter_mm=jitter,dropout=dropout,seed=args.seed,frame=i,
                          quantization_mm=quantization,min_range=args.min_range,max_range=args.max_range)
            idx=frame["reference_index"]
            frame["xyz_sensor"]=rotation.inv().apply(frame["xyz"]-ref["position"])
            np.savez_compressed(args.output/f"frame_{i:04d}.npz",**frame)
            count[idx]+=1
            delta=frame["range"]-frame["true_range"]
            sums[idx]+=delta
            squares[idx]+=delta**2
            mask=select[idx]
            points=pv.PolyData(frame["xyz"][mask])
            points["height"]=frame["xyz"][mask,2]
            plot.remove_actor("returns",reset_camera=False)
            if i==0:
                plot.clear()
            if points.n_points:
                plot.add_mesh(points,name="returns",scalars="height",cmap="viridis",
                              clim=clim,point_size=3,reset_camera=False)
            plot.camera_position=camera
            plot.write_frame()
    finally:
        plot.close()
    mean=np.divide(sums,count,out=np.zeros_like(sums),where=count>0)
    variance=np.divide(squares,count,out=np.zeros_like(squares),where=count>0)-mean**2
    std=np.where(count>1,np.sqrt(np.maximum(variance,0)),np.nan)
    np.savez_compressed(args.output/"statistics.npz",ring=ref["ring"],column=ref["column"],
                        persistence=count/args.frames,range_std=std)
    np.savez_compressed(args.output/"reference.npz",**ref)
    (args.output/"metadata.json").write_text(json.dumps(dict(profile=args.profile,
        jitter_mm=jitter,dropout=dropout,quantization_mm=quantization,seed=args.seed,
        frames=args.frames,fps=args.fps,reference=str(args.reference),
        calibration_name=args.calibration.name,focus=args.focus,radius=args.radius,
        model="independent radial jitter and uniform dropout; calibration geometry from reference",
        min_range=args.min_range,max_range=args.max_range),indent=2))
    print("GIF and labelled frames:",args.output)


if __name__=="__main__":
    main()
