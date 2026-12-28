"""Moving calibrated geometric LiDAR with synchronized synthetic navigation."""
import argparse
import json
from pathlib import Path
import numpy as np
import pyvista as pv
import trimesh
import yaml
from scipy.spatial.transform import Rotation
from treemaker.lidar.mounting import MountedMotion
from treemaker.lidar.motion import Motion
from treemaker.lidar.segment_motion import SegmentMotion
from treemaker.lidar.terrain_motion import TerrainMotion
from treemaker.scene.surface import extract_surface
from treemaker.lidar.moving import acquire_frame
from treemaker.lidar.footprint import MIN_FRACTION
from treemaker.lidar.stochastic import NOISE_MODELS
from treemaker.lidar.materials import REFLECTANCE
from treemaker.lidar.navigation import imu,gnss,sample_times
from treemaker.lidar.ouster import frame_rate
from treemaker.lidar.raycast import prepare_scene
from treemaker.scene.orchard import ROLES


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scene",type=Path,default=Path("orchard_grass.vtp"))
    p.add_argument("--calibration",type=Path,default=Path(__file__).with_name("default_os0.json"),help="Editable synthetic default or local factory metadata")
    p.add_argument("--output",type=Path,default=Path("multisensor_output"))
    p.add_argument("--vehicle",type=Path,default=Path(__file__).with_name("vehicle.yaml"))
    p.add_argument("--trajectory",type=Path,help="YAML straight/arc/stop segments; overrides duration and speed")
    p.add_argument("--vehicle-yaw",type=float,default=0.)
    p.add_argument("--start",type=float,nargs=3,help="World XYZ of nominal OS0 in metres")
    p.add_argument("--speed",type=float,default=1.5)
    p.add_argument("--duration",type=float,default=2.)
    p.add_argument("--yaw",type=float,help="Override OS0 mounting yaw relative to vehicle")
    p.add_argument("--terrain-following",action="store_true",help="Follow smoothed four-wheel ground profile")
    p.add_argument("--mode",choices=["ideal","footprint","optical"],default="ideal")
    p.add_argument("--samples",type=int,default=16)
    p.add_argument("--divergence",type=float,default=.35)
    p.add_argument("--jitter-mm",type=float,default=10.)
    p.add_argument("--noise",choices=NOISE_MODELS,default="constant",help="Range noise: constant uses --jitter-mm; measured grows with range, signal also with less returned light (--mode optical); both ignore it")
    p.add_argument("--beam-offset-mm",type=float,default=0.,help="Spread of constant range offsets between beams; a real OS0 showed 1.2")
    p.add_argument("--merge-depth",type=float,default=0.,help="With --returns strongest: surfaces closer together than this (m) in one beam blend into one point between them, less so the further apart; 0.9 fits real OS0 scans")
    p.add_argument("--signal-threshold",type=float,default=.001)
    p.add_argument("--returns",choices=["random","strongest"],default="random",help="Target chosen within each footprint; strongest ignores --signal-threshold")
    p.add_argument("--min-fraction",type=float,help="Smallest beam share that counts as a target; default 0.1 random, 0.03 strongest")
    p.add_argument("--material-json",type=Path)
    p.add_argument("--full-azimuth",action="store_true",help="Acquire all columns, ignoring the metadata window")
    p.add_argument("--imu-hz",type=float,default=None)
    p.add_argument("--gnss-hz",type=float,default=None)
    p.add_argument("--gnss-mode",choices=["single","dual","disabled"],default=None)
    p.add_argument("--gnss-offset",type=float,nargs=3,default=None,help="Legacy OS0-frame GNSS offset override")
    p.add_argument("--baseline-length",type=float,default=None)
    p.add_argument("--baseline-direction",type=float,nargs=3,default=None,help="Legacy OS0-frame baseline override")
    p.add_argument("--translation-amplitude",type=float,nargs=3,default=None)
    p.add_argument("--rotation-amplitude",type=float,nargs=3,default=None)
    p.add_argument("--seed",type=int,default=42)
    args=p.parse_args()
    cfg=yaml.safe_load(args.vehicle.read_text())
    lc,ic,gc,mc=(cfg[k] for k in ("lidar","imu","gnss","motion"))
    mount_euler=list(lc["euler_deg"])
    if args.yaw is not None: mount_euler[2]=args.yaw
    mount=Rotation.from_euler("xyz",mount_euler,degrees=True)
    lidar_offset=np.asarray(lc["offset"],dtype=float)
    gps_offset=np.asarray(gc["offset"],dtype=float) if args.gnss_offset is None else lidar_offset+mount.apply(args.gnss_offset)
    gps_direction=gc["baseline_direction"] if args.baseline_direction is None else mount.apply(args.baseline_direction)
    args.imu_hz=ic["rate_hz"] if args.imu_hz is None else args.imu_hz
    args.gnss_hz=gc["rate_hz"] if args.gnss_hz is None else args.gnss_hz
    args.gnss_mode=gc["mode"] if args.gnss_mode is None else args.gnss_mode
    args.baseline_length=gc["baseline_length"] if args.baseline_length is None else args.baseline_length
    args.translation_amplitude=mc["translation_amplitude"] if args.translation_amplitude is None else args.translation_amplitude
    args.rotation_amplitude=mc["rotation_amplitude_deg"] if args.rotation_amplitude is None else args.rotation_amplitude
    if min(args.duration,args.imu_hz,args.gnss_hz)<=0:
        p.error("duration and rates must be positive")
    if args.returns=="strongest" and args.mode=="ideal": p.error("--returns strongest requires --mode footprint or optical")
    if args.noise=="measured" and args.mode=="ideal": p.error("--noise measured requires --mode footprint or optical")
    if args.noise=="signal" and args.mode!="optical": p.error("--noise signal requires --mode optical")
    if not np.isfinite([args.beam_offset_mm,args.merge_depth]).all() or min(args.beam_offset_mm,args.merge_depth)<0: p.error("beam offset and merge depth must not be negative")
    if args.beam_offset_mm and args.mode=="ideal": p.error("--beam-offset-mm requires --mode footprint or optical")
    if args.merge_depth and args.returns!="strongest": p.error("--merge-depth requires --returns strongest")
    if args.min_fraction is None: args.min_fraction=MIN_FRACTION[args.returns]
    if not 0<=args.min_fraction<=1: p.error("minimum fraction must be between zero and one")
    if args.output.exists() and any(args.output.iterdir()):
        p.error("output must be empty; choose a new --output directory (existing data preserved)")
    scene=pv.read(args.scene).triangulate()
    labels={k:np.asarray(scene.cell_data[k]) for k in ("tree_id","branch_id","organ_type","support_id")}
    terrain=None
    if args.start is None or args.terrain_following:
        terrain=extract_surface(scene.extract_cells(np.flatnonzero(np.isin(labels['organ_type'],[ROLES.index('ground'),ROLES.index('grass')]))))
        if not terrain.n_cells: p.error('terrain following requires ground geometry')
    trajectory_config=yaml.safe_load(args.trajectory.read_text()) if args.trajectory else None
    start=args.start
    if start is None:
        layout=json.loads(args.scene.with_suffix(".json").read_text())
        if layout["rows"]<2:
            p.error("specify --start for single row")
        xy=[0.,((layout["rows"]-2)//2+.5)*layout["row_spacing"]]
        if trajectory_config and trajectory_config.get("headland"):
            if layout["rows"]<3:
                p.error("headland example requires at least three rows")
            if args.vehicle_yaw!=0:
                p.error("automatic headland example requires vehicle yaw zero")
            segments=trajectory_config["segments"]
            if len(segments)<3 or segments[0]["type"]!="straight" or segments[1]["type"]!="arc":
                p.error("headland example requires straight then arc")
            segments[1]["radius"]=layout["row_spacing"]/2
            segments[1]["angle_deg"]=180
            obstacles=scene.extract_cells(np.flatnonzero(~np.isin(labels["organ_type"],
                [ROLES.index("ground"),ROLES.index("grass")])))
            end_x=obstacles.bounds[1]+1.0
            xy[0]=end_x-float(segments[0]["length"])
            if args.terrain_following and end_x+segments[1]["radius"]+1.0>terrain.bounds[1]:
                p.error("headland terrain too short; regenerate orchard with updated ground margin")
        hit,_=terrain.ray_trace([*xy,scene.bounds[5]+10],[*xy,scene.bounds[4]-10],first_point=True)
        if np.asarray(hit).size!=3:
            p.error("start outside terrain")
        start=[*xy,float(np.asarray(hit).reshape(3)[2])+float(lidar_offset[2])]
    heading=Rotation.from_euler("z",args.vehicle_yaw,degrees=True)
    vehicle=Motion(np.asarray(start)-heading.apply(lidar_offset),heading.apply([args.speed,0,0]),
        [0,0,args.vehicle_yaw],args.translation_amplitude,args.rotation_amplitude,
        frequency_hz=mc["frequency_hz"],seed=args.seed)
    if args.trajectory:
        vehicle=SegmentMotion(np.asarray(start)-heading.apply(lidar_offset),args.vehicle_yaw,
            trajectory_config["segments"],translation_amplitude=args.translation_amplitude,
            rotation_amplitude_deg=args.rotation_amplitude,frequency_hz=mc["frequency_hz"],seed=args.seed)
        args.duration=vehicle.duration
        print(f"Trajectory duration: {args.duration:.2f} s")
    if args.terrain_following:
        def elevation(xy):
            z=[]
            for x,y in xy:
                hit,_=terrain.ray_trace([x,y,scene.bounds[5]+10],[x,y,scene.bounds[4]-10],first_point=True)
                z.append(float(np.asarray(hit).reshape(3)[2]) if np.asarray(hit).size==3 else np.nan)
            return np.asarray(z)
        vehicle=TerrainMotion(vehicle,elevation,args.duration,**cfg.get("terrain",{}))
    motion=MountedMotion(vehicle,lidar_offset,mount_euler)
    meta=json.loads(args.calibration.read_text())
    fmt=meta["lidar_data_format"]
    columns=int(fmt["columns_per_frame"])
    hz=frame_rate(meta)
    window=None if args.full_azimuth else fmt.get("column_window")
    mesh=trimesh.Trimesh(vertices=scene.points,faces=scene.faces.reshape(-1,4)[:,1:],process=False)
    normals=reflectance=None
    materials=dict(REFLECTANCE)
    if args.material_json:
        overrides=json.loads(args.material_json.read_text())
        if set(overrides)-set(materials):
            p.error("unknown material name: "+", ".join(sorted(set(overrides)-set(materials))))
        materials.update(overrides)
    if args.mode=="optical":
        values=np.array([materials[k] for k in ROLES],dtype=float)
        if not np.isfinite(values).all() or np.any((values<0)|(values>1)):
            p.error("reflectance must be finite and between zero and one")
        normals=mesh.face_normals
        reflectance=values[labels["organ_type"]]
    prepared=prepare_scene(mesh,"embree")
    args.output.mkdir(parents=True,exist_ok=True)
    for i in range(int(np.floor(args.duration*hz+1e-9))):
        out=acquire_frame(prepared,labels,motion,meta,i/hz,columns=columns,hz=hz,window=window,mode=args.mode,samples=args.samples,
            divergence_deg=args.divergence,jitter_mm=args.jitter_mm,threshold=args.signal_threshold,
            normals=normals,reflectance=reflectance,seed=args.seed,frame=i,
            returns=args.returns,min_fraction=args.min_fraction,noise=args.noise,
            beam_offset_mm=args.beam_offset_mm,merge_depth=args.merge_depth)
        out["frame_id"]=i
        np.savez_compressed(args.output/f"frame_{i:04d}.npz",**out)
        print(f"Frame {i}: {len(out['xyz']):,} returns",flush=True)
    def times(rate):
        return sample_times(args.duration,rate)
    np.savez_compressed(args.output/"imu.npz",**imu(motion,times(args.imu_hz),offset=ic["offset"],euler_deg=ic["euler_deg"],seed=args.seed))
    if args.gnss_mode!="disabled":
        np.savez_compressed(args.output/"gnss.npz",**gnss(vehicle,times(args.gnss_hz),
            mode=args.gnss_mode,offset=gps_offset,baseline_length=args.baseline_length,
            baseline_direction=gps_direction,seed=args.seed+1))
    t=times(max(args.imu_hz,args.gnss_hz,columns*hz))
    pos,rot=motion.pose(t)
    np.savez_compressed(args.output/"trajectory.npz",timestamp=t,position=pos,quaternion_xyzw=rot.as_quat())
    vp,vr=vehicle.pose(t)
    np.savez_compressed(args.output/"vehicle_trajectory.npz",timestamp=t,position=vp,quaternion_xyzw=vr.as_quat())
    settings={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
    settings.update(trajectory_config=trajectory_config,vehicle_config=cfg,resolved_mounts=dict(lidar_offset=lidar_offset.tolist(),lidar_euler_deg=mount_euler,gnss_offset=gps_offset.tolist(),gnss_direction=np.asarray(gps_direction).tolist()),heading_reference="vehicle +X",calibration_geometry={k:meta[k] for k in ("beam_intrinsics","lidar_intrinsics","lidar_data_format") if k in meta} if meta.get("description","").startswith("Synthetic OS0") else None,start=start,lidar_hz=hz,columns=columns,column_window=window,
        world_frame="local X east Y north Z up",time_units="seconds",gyro_units="rad/s",
        acceleration_units="m/s^2",position_units="m",quaternion_order="xyzw",
        material_reflectance=materials if args.mode=="optical" else None,
        model=args.mode+"; uncalibrated optical and navigation priors; local GNSS only")
    (args.output/"metadata.json").write_text(json.dumps(settings,indent=2))


if __name__=="__main__":
    main()
