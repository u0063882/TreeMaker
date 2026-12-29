"""Interactive playback of saved labelled LiDAR frames or registered SLAM maps.

A folder written by slam.py plays the map as it builds up. Give two or more
such folders to see them side by side, for example real and simulated.
"""
import argparse
from pathlib import Path
import numpy as np
import pyvista as pv
from treemaker.scene.orchard import ROLES,COLORS
from treemaker.slam.viewer import is_map_folder,run_timer,view_maps

MODES=("height","semantic","reflectance","signal")
MAP_MODES=("time","path","reflectivity","near_ir")
FIELDS={"semantic":"organ_type","reflectance":"material_reflectance","signal":"relative_signal"}


def color_values(frame,mode):
    """Per-point scalars (or RGB for semantic) used by the viewer."""
    if mode=="height": return frame["xyz"][:,2]
    values=frame[FIELDS[mode]]
    if mode=="semantic": return COLORS[values.astype(int)]
    if mode=="signal": return np.log10(np.maximum(values,1e-12))
    return values


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path,nargs="*",default=[Path("footprint_output")],help="Scan folder, or one or more slam.py output folders")
    parser.add_argument("--fps",type=float,default=10)
    parser.add_argument("--finished",action="store_true",help="Open a SLAM map complete instead of playing it; Space plays from the start")
    parser.add_argument("--speed",type=float,default=1,help="Playback speed of SLAM maps; 1 is real time")
    parser.add_argument("--point-size",type=float,help="Scans: pixels, default 3. SLAM maps: width in mm at true scale, default 11")
    parser.add_argument("--color",choices=MODES+MAP_MODES,default="height",help="Point coloring; signal is log10 of (relative) signal; time, path (distance to it), reflectivity and near_ir are for SLAM maps")
    parser.add_argument("--scene",type=Path,help="Optional reference orchard mesh")
    args=parser.parse_args()
    if not np.isfinite(args.fps) or args.fps<=0:
        parser.error("fps must be positive")
    if any(is_map_folder(x) for x in args.folder):
        if not all(is_map_folder(x) for x in args.folder):
            parser.error("SLAM maps can only be combined with other slam.py output folders")
        if args.scene: parser.error("--scene is for scan folders; a SLAM map has its own coordinates")
        if not np.isfinite(args.speed) or args.speed<=0: parser.error("speed must be positive")
        try:
            view_maps(args.folder,mode=args.color,fps=args.fps,speed=args.speed,dot=(args.point_size or 11)/1000,finished=args.finished)
        except ValueError as error: parser.error(str(error))
        return
    if args.finished: parser.error("--finished is for slam.py results")
    if len(args.folder)>1: parser.error("several folders can be shown for slam.py results only")
    args.folder=args.folder[0]
    args.point_size=args.point_size or 3
    files=sorted(args.folder.glob("frame_*.npz"))
    if not files:
        parser.error("no saved frames found")
    frames=[]
    frame_times=[]
    for path in files:
        with np.load(path,allow_pickle=False) as data:
            frame={"xyz":np.asarray(data["xyz"],dtype=np.float32)}
            frame.update({k:data[k] for k in FIELDS.values() if k in data})
            frames.append(frame)
            frame_times.append(float(data["frame_time"]) if "frame_time" in data else len(frame_times)/args.fps)
    nonempty=[x for x in frames if len(x["xyz"])]
    if not nonempty:
        parser.error("all frames are empty")
    modes=[m for m in MODES if m=="height" or all(FIELDS[m] in x for x in frames)]
    if args.color not in modes:
        parser.error(f"{args.color} not stored in these frames; available: {', '.join(modes)}")
    def limits(mode):
        values=[color_values(x,mode) for x in nonempty]
        return min(float(v.min()) for v in values),max(float(v.max()) for v in values)+1e-6
    clims={m:limits(m) for m in modes if m!="semantic"}
    present=np.unique(np.concatenate([x["organ_type"] for x in nonempty])).astype(int) if "semantic" in modes else []
    def cloud(x,mode):
        mesh=pv.PolyData(x["xyz"])
        mesh[mode]=color_values(x,mode)
        return mesh
    plot=pv.Plotter()
    if args.scene:
        plot.add_mesh(pv.read(args.scene),color="gray",opacity=.15,
                      show_scalar_bar=False)
    def add_cloud(mode):
        options=dict(rgb=True) if mode=="semantic" else dict(cmap="viridis",clim=clims[mode])
        added=plot.add_mesh(cloud(nonempty[0],mode),name="returns",scalars=mode,
                            point_size=args.point_size,show_scalar_bar=False,
                            reset_camera=False,render=False,**options)
        if mode=="semantic":
            plot.add_legend([[ROLES[i],COLORS[i]/255] for i in present],face="circle",loc="lower right",size=(.14,.022*len(present)))
        elif plot.legend: plot.remove_legend(render=False)
        return added
    # Navigation overlays are optional; legacy stationary folders still work.
    nav={}
    for name in ("trajectory","gnss","vehicle_trajectory"):
        path=args.folder/(name+".npz")
        if path.exists():
            with np.load(path,allow_pickle=False) as data:
                nav[name]={k:data[k] for k in data.files}
    def path_line(points,color):
        if len(points)>1:
            plot.add_mesh(pv.lines_from_points(points),color=color,line_width=2)
    if "trajectory" in nav:
        path_line(nav["trajectory"]["position"],"white")
    if "vehicle_trajectory" in nav:
        path_line(nav["vehicle_trajectory"]["position"],"cyan")
    if "gnss" in nav:
        for j in range(nav["gnss"]["position"].shape[1]):
            path_line(nav["gnss"]["position"][:,j],"orange")
    def update_navigation(t):
        from scipy.spatial.transform import Rotation
        for name in ("os0","sensor_x","gps_true","gps_measured","baseline","measured_baseline","heading","vehicle_forward"):
            plot.remove_actor(name,reset_camera=False,render=False)
        if "trajectory" in nav:
            d=nav["trajectory"]
            j=np.clip(np.searchsorted(d["timestamp"],t,side="right")-1,0,len(d["timestamp"])-1)
            p=d["position"][j]
            r=Rotation.from_quat(d["quaternion_xyzw"][j])
            plot.add_mesh(pv.Sphere(radius=.07,center=p),name="os0",color="red",reset_camera=False,render=False)
            plot.add_mesh(pv.Line(p,p+r.apply([.4,0,0])),name="sensor_x",color="red",line_width=4,reset_camera=False,render=False)
        if "vehicle_trajectory" in nav:
            d=nav["vehicle_trajectory"]
            j=np.clip(np.searchsorted(d["timestamp"],t,side="right")-1,0,len(d["timestamp"])-1)
            p=d["position"][j]
            r=Rotation.from_quat(d["quaternion_xyzw"][j])
            plot.add_mesh(pv.Line(p,p+r.apply([.6,0,0])),name="vehicle_forward",color="cyan",line_width=4,reset_camera=False,render=False)
        if "gnss" in nav:
            d=nav["gnss"]
            j=np.clip(np.searchsorted(d["timestamp"],t,side="right")-1,0,len(d["timestamp"])-1)
            truth=d["true_position"][j]; measured=d["position"][j]
            for name,points,color in (("gps_true",truth,"lime"),("gps_measured",measured,"orange")):
                plot.add_mesh(pv.PolyData(points),name=name,color=color,point_size=15,render_points_as_spheres=True,reset_camera=False,render=False)
            if len(truth)==2:
                for name,points,color in (("baseline",truth,"lime"),("measured_baseline",measured,"orange")):
                    plot.add_mesh(pv.Line(*points),name=name,color=color,line_width=4,reset_camera=False,render=False)
                h=np.deg2rad(d["heading_deg"][j])
                if np.isfinite(h):
                    center=measured.mean(axis=0)
                    plot.add_mesh(pv.Line(center,center+.6*np.array([np.sin(h),np.cos(h),0])),name="heading",color="cyan",line_width=4,reset_camera=False,render=False)
    if nav:
        plot.add_text("OS0 red | GPS true green | GPS measured orange | heading cyan",position="upper_right",font_size=9)
    status=plot.add_text("",position="upper_left",font_size=11)
    plot.add_text("Space: pause/play | Left/Right: step | M: coloring | R: reset camera",
                  position="lower_left",font_size=10)
    plot.add_axes()
    plot.view_isometric()
    plot.reset_camera()
    state={"index":0,"playing":True,"mode":args.color}
    state["actor"]=add_cloud(args.color)
    plot.reset_camera()
    def display():
        i=state["index"]
        x=frames[i]
        n=len(x["xyz"])
        state["actor"].SetVisibility(bool(n))
        if n:
            state["actor"].mapper.dataset=cloud(x,state["mode"])
        status.SetText(2, f"Frame {i+1}/{len(frames)} | {n:,} points | {state['mode']} | "
                        +("Playing" if state["playing"] else "Paused"))
        if nav: update_navigation(frame_times[i])
        plot.render()
    def toggle():
        state["playing"]=not state["playing"]
        display()
    def step(delta):
        state["playing"]=False
        state["index"]=(state["index"]+delta)%len(frames)
        display()
    def recolor():
        state["mode"]=modes[(modes.index(state["mode"])+1)%len(modes)]
        state["actor"]=add_cloud(state["mode"])
        display()
    def tick(*_):
        if state["playing"]:
            state["index"]=(state["index"]+1)%len(frames)
            display()
    plot.add_key_event("space",toggle)
    plot.add_key_event("m",recolor)
    plot.add_key_event("Left",lambda:step(-1))
    plot.add_key_event("Right",lambda:step(1))
    display()
    run_timer(plot,tick,args.fps)


if __name__=="__main__":
    main()
