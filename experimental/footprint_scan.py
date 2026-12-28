"""Finite angular footprint experiment using a calibrated stationary reference."""
import argparse
import json
from pathlib import Path
import numpy as np
import pyvista as pv
import trimesh
from scipy.spatial.transform import Rotation
from treemaker.lidar.ouster import beam_geometry
from treemaker.lidar.raycast import prepare_scene
from treemaker.lidar.footprint import MIN_FRACTION, sample_hits, select_returns, strongest_returns
from treemaker.lidar.stochastic import NOISE_MODELS, range_sigma
from treemaker.lidar.materials import REFLECTANCE, detect
from treemaker.scene.orchard import ROLES


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--reference",type=Path,default=Path("stationary_calibrated.npz"))
    p.add_argument("--scene",type=Path,default=Path("orchard_8x8.vtp"))
    p.add_argument("--calibration",type=Path,default=Path(__file__).with_name("default_os0.json"),help="Editable synthetic default or local factory metadata")
    p.add_argument("--output",type=Path,default=Path("footprint_output"))
    p.add_argument("--samples",type=int,default=32)
    p.add_argument("--frames",type=int,default=20)
    p.add_argument("--fps",type=int,default=10)
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--divergence",type=float,default=.35)
    p.add_argument("--jitter-mm",type=float,default=10.)
    p.add_argument("--noise",choices=NOISE_MODELS,default="constant",help="Range noise: constant uses --jitter-mm; measured grows with range and ignores it")
    p.add_argument("--min-fraction",type=float,help="Smallest beam share that counts as a target; default 0.1 random, 0.03 strongest")
    p.add_argument("--returns",choices=["random","strongest"],default="random",help="Target chosen within each footprint; strongest ignores --signal-threshold")
    p.add_argument("--cluster-width",type=float,default=.05)
    p.add_argument("--focus",type=float,nargs=3)
    p.add_argument("--radius",type=float,default=.75)
    p.add_argument("--materials",action="store_true",help="Enable experimental diffuse optical response")
    p.add_argument("--signal-threshold",type=float,default=.001)
    p.add_argument("--material-json",type=Path,help="Override provisional reflectance by organ name")
    args=p.parse_args()
    if min(args.frames,args.fps,args.samples)<1 or args.radius<=0 or args.jitter_mm<0:
        p.error("invalid experiment settings")
    if args.min_fraction is None: args.min_fraction=MIN_FRACTION[args.returns]
    if args.output.exists() and any(args.output.iterdir()):
        p.error("output directory must be empty")
    with np.load(args.reference,allow_pickle=False) as data:
        ref={k:data[k] for k in data.files}
    if str(ref.get("coordinate_model"))!="ouster_sensor":
        p.error("calibrated reference required")
    meta=json.loads(args.calibration.read_text())
    rings,columns=ref["range_image"].shape
    a,b=ref["column_window"]
    active=np.arange(columns)
    active=active[((active>=a)&(active<=b)) if a<=b else ((active>=a)|(active<=b))]
    optical,local,offset=beam_geometry(meta,columns,active)
    rotation=Rotation.from_euler("xyz",ref["euler_deg"],degrees=True)
    origins=ref["position"]+rotation.apply(optical)
    dirs=rotation.apply(local)
    ring=np.repeat(np.arange(rings),len(active))
    column=np.tile(active,rings)
    idx=ref["ring"]*len(active)+np.searchsorted(active,ref["column"])
    expected=optical[idx]+local[idx]*(ref["range"]-offset)[:,None]
    if not np.allclose(expected,ref["xyz_sensor"],atol=1e-6,rtol=0):
        p.error("calibration does not match reference")
    scene=pv.read(args.scene).triangulate()
    labels={k:np.asarray(scene.cell_data[k]) for k in ("tree_id","branch_id","organ_type","support_id")}
    mesh=trimesh.Trimesh(vertices=scene.points,faces=scene.faces.reshape(-1,4)[:,1:],process=False)
    prepared=prepare_scene(mesh,backend="embree")
    print(f"Tracing {len(dirs)*args.samples:,} sub-rays...",flush=True)
    options={}
    reflectance=dict(REFLECTANCE)
    if args.materials:
        if args.material_json:
            overrides=json.loads(args.material_json.read_text())
            if set(overrides)-set(reflectance):
                p.error("unknown material name")
            reflectance.update(overrides)
        values=np.array([reflectance[name] for name in ROLES],dtype=float)
        if not np.isfinite(values).all() or np.any((values<0)|(values>1)):
            p.error("reflectance must be between zero and one")
        options=dict(normals=mesh.face_normals,reflectance=values[labels["organ_type"]])
    hits=sample_hits(prepared,origins,dirs,divergence_deg=args.divergence,
        samples=args.samples,max_range=50.-offset,seed=args.seed,**options)
    ranges,faces=hits[:2]
    args.output.mkdir(parents=True,exist_ok=True)
    base=ref["xyz"]
    if args.focus is not None:
        base=base[np.linalg.norm(base-args.focus,axis=1)<=args.radius]
    if not len(base):
        p.error("empty reference view")
    clim=(float(base[:,2].min()),float(base[:,2].max()+1e-9))
    plot=pv.Plotter(off_screen=True,window_size=(1100,800))
    plot.add_mesh(pv.PolyData(base),name="returns",color="white",point_size=3)
    plot.view_isometric()
    plot.reset_camera()
    camera=plot.camera_position
    plot.open_gif(str(args.output/"scan.gif"),fps=args.fps)
    try:
        for i in range(args.frames):
            if args.returns=="strongest":
                r,f,fraction,strength=strongest_returns(*hits,
                    min_fraction=args.min_fraction,cluster_width=args.cluster_width)
                probability=(f>=0).astype(float)
            elif args.materials:
                r,f,fraction,strength,probability=detect(ranges,faces,hits[2],
                    seed=args.seed,frame=i,threshold=args.signal_threshold,
                    min_fraction=args.min_fraction,cluster_width=args.cluster_width)
            else:
                r,f,fraction=select_returns(ranges,faces,seed=args.seed,frame=i,
                    min_fraction=args.min_fraction,cluster_width=args.cluster_width)
            rng=np.random.default_rng(np.random.SeedSequence([args.seed,i,123]))
            measured=np.round((r+offset+rng.normal(0,range_sigma(np.where(f>=0,r+offset,0),args.noise,args.jitter_mm),len(r)))*1000)/1000
            keep=(f>=0)&(measured>=.5)&(measured<=50.)
            xyz_sensor=optical[keep]+local[keep]*(measured[keep]-offset)[:,None]
            xyz=ref["position"]+rotation.apply(xyz_sensor)
            image=np.full((rings,columns),np.nan)
            image[ring[keep],column[keep]]=measured[keep]
            out=dict(xyz=xyz,xyz_sensor=xyz_sensor,range=measured[keep],
                true_range=r[keep]+offset,face_id=f[keep],ring=ring[keep],column=column[keep],
                range_image=image,intercepted_fraction=fraction[keep],frame_id=i)
            out.update({k:v[f[keep]] for k,v in labels.items()})
            if args.materials:
                out.update(relative_signal=strength[keep], detection_probability=probability[keep],
                           material_reflectance=options["reflectance"][f[keep]])
            np.savez_compressed(args.output/f"frame_{i:04d}.npz",**out)
            if args.focus is not None:
                xyz=xyz[np.linalg.norm(xyz-args.focus,axis=1)<=args.radius]
            plot.remove_actor("returns",reset_camera=False)
            if len(xyz):
                cloud=pv.PolyData(xyz)
                cloud["height"]=xyz[:,2]
                plot.add_mesh(cloud,name="returns",scalars="height",cmap="viridis",
                    clim=clim,point_size=3,reset_camera=False)
            plot.camera_position=camera
            plot.write_frame()
            print(f"Frame {i+1}: {keep.sum():,} returns",flush=True)
    finally:
        plot.close()
    settings={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
    settings["model"]="Gaussian angular samples, "+("strongest" if args.returns=="strongest" else "probabilistic")+" range-cluster selection, nominal-ray projection"
    if args.materials:
        settings["reflectance"]=reflectance
        settings["model"]+="; uncalibrated diffuse signal and probabilistic detection"
    (args.output/"metadata.json").write_text(json.dumps(settings,indent=2))


if __name__=="__main__":
    main()
