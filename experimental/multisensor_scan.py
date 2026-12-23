"""Moving calibrated geometric LiDAR with synchronized synthetic navigation."""
import argparse
import json
from pathlib import Path
import numpy as np
import pyvista as pv
import trimesh
from treemaker.lidar.motion import Motion
from treemaker.lidar.moving import acquire_frame
from treemaker.lidar.navigation import imu,gnss
from treemaker.lidar.raycast import prepare_scene
from treemaker.scene.orchard import ROLES


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene",type=Path,default=Path("orchard_grass.vtp"))
    p.add_argument("--calibration",type=Path,default=Path(__file__).with_name("default_os0.json"),help="Editable synthetic default or local factory metadata")
    p.add_argument("--output",type=Path,default=Path("multisensor_output"))
    p.add_argument("--start",type=float,nargs=3,help="World XYZ of OS0 in metres")
    p.add_argument("--speed",type=float,default=1.5)
    p.add_argument("--duration",type=float,default=2.)
    p.add_argument("--yaw",type=float,default=90.)
    p.add_argument("--full-azimuth",action="store_true",help="Acquire all columns, ignoring the metadata window")
    p.add_argument("--imu-hz",type=float,default=100.)
    p.add_argument("--gnss-hz",type=float,default=10.)
    p.add_argument("--gnss-mode",choices=["single","dual","disabled"],default="dual")
    p.add_argument("--gnss-offset",type=float,nargs=3,default=[0,0,.3])
    p.add_argument("--baseline-length",type=float,default=1.)
    p.add_argument("--baseline-direction",type=float,nargs=3,default=[1,0,0],help="Baseline direction in OS0 frame; transverse at default yaw")
    p.add_argument("--translation-amplitude",type=float,nargs=3,default=[0,0,0])
    p.add_argument("--rotation-amplitude",type=float,nargs=3,default=[0,0,0])
    p.add_argument("--seed",type=int,default=42)
    args=p.parse_args()
    if min(args.duration,args.imu_hz,args.gnss_hz)<=0:
        p.error("duration and rates must be positive")
    if args.output.exists() and any(args.output.iterdir()):
        p.error("output must be empty; choose a new --output directory (existing data preserved)")
    scene=pv.read(args.scene).triangulate()
    labels={k:np.asarray(scene.cell_data[k]) for k in ("tree_id","branch_id","organ_type","support_id")}
    start=args.start
    if start is None:
        layout=json.loads(args.scene.with_suffix(".json").read_text())
        if layout["rows"]<2:
            p.error("specify --start for single row")
        xy=[0.,((layout["rows"]-2)//2+.5)*layout["row_spacing"]]
        terrain=scene.extract_cells(np.flatnonzero(np.isin(labels["organ_type"],
            [ROLES.index("ground"),ROLES.index("grass")]))).extract_surface()
        hit,_=terrain.ray_trace([*xy,scene.bounds[5]+10],[*xy,scene.bounds[4]-10],first_point=True)
        if np.asarray(hit).size!=3:
            p.error("start outside terrain")
        start=[*xy,float(np.asarray(hit).reshape(3)[2])+2.]
    motion=Motion(start,[args.speed,0,0],[0,0,args.yaw],
        args.translation_amplitude,args.rotation_amplitude,seed=args.seed)
    meta=json.loads(args.calibration.read_text())
    fmt=meta["lidar_data_format"]
    columns=int(fmt["columns_per_frame"])
    hz=float(fmt.get("fps",10))
    window=None if args.full_azimuth else fmt.get("column_window")
    mesh=trimesh.Trimesh(vertices=scene.points,faces=scene.faces.reshape(-1,4)[:,1:],process=False)
    prepared=prepare_scene(mesh,"embree")
    args.output.mkdir(parents=True,exist_ok=True)
    for i in range(int(np.floor(args.duration*hz+1e-9))):
        out=acquire_frame(prepared,labels,motion,meta,i/hz,columns=columns,hz=hz,window=window)
        out["frame_id"]=i
        np.savez_compressed(args.output/f"frame_{i:04d}.npz",**out)
        print(f"Frame {i}: {len(out['xyz']):,} returns",flush=True)
    def times(rate):
        return np.arange(int(np.ceil(args.duration*rate)))/rate
    np.savez_compressed(args.output/"imu.npz",**imu(motion,times(args.imu_hz),seed=args.seed))
    if args.gnss_mode!="disabled":
        np.savez_compressed(args.output/"gnss.npz",**gnss(motion,times(args.gnss_hz),
            mode=args.gnss_mode,offset=args.gnss_offset,baseline_length=args.baseline_length,
            baseline_direction=args.baseline_direction,seed=args.seed+1))
    t=times(max(args.imu_hz,args.gnss_hz,columns*hz))
    pos,rot=motion.pose(t)
    np.savez_compressed(args.output/"trajectory.npz",timestamp=t,position=pos,quaternion_xyzw=rot.as_quat())
    settings={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
    settings.update(calibration_geometry={k:meta[k] for k in ("beam_intrinsics","lidar_intrinsics","lidar_data_format") if k in meta} if meta.get("description","").startswith("Synthetic OS0") else None,start=start,lidar_hz=hz,columns=columns,column_window=window,
        world_frame="local X east Y north Z up",time_units="seconds",gyro_units="rad/s",
        acceleration_units="m/s^2",position_units="m",quaternion_order="xyzw",
        model="geometric first hit; provisional navigation noise; local GNSS only")
    (args.output/"metadata.json").write_text(json.dumps(settings,indent=2))


if __name__=="__main__":
    main()
