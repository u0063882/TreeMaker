"""Interactive playback of saved labelled LiDAR frames."""
import argparse
from pathlib import Path
import numpy as np
import pyvista as pv


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path,nargs="?",default=Path("footprint_output"))
    parser.add_argument("--fps",type=float,default=10)
    parser.add_argument("--point-size",type=float,default=3)
    parser.add_argument("--scene",type=Path,help="Optional reference orchard mesh")
    args=parser.parse_args()
    if not np.isfinite(args.fps) or args.fps<=0:
        parser.error("fps must be positive")
    files=sorted(args.folder.glob("frame_*.npz"))
    if not files:
        parser.error("no saved frames found")
    frames=[]
    frame_times=[]
    for path in files:
        with np.load(path,allow_pickle=False) as data:
            frames.append(np.asarray(data["xyz"],dtype=np.float32))
            frame_times.append(float(data["frame_time"]) if "frame_time" in data else len(frame_times)/args.fps)
    nonempty=[x for x in frames if len(x)]
    if not nonempty:
        parser.error("all frames are empty")
    clim=(min(float(x[:,2].min()) for x in nonempty),
          max(float(x[:,2].max()) for x in nonempty)+1e-6)
    def cloud(x):
        mesh=pv.PolyData(x)
        mesh["height"]=x[:,2]
        return mesh
    plot=pv.Plotter()
    if args.scene:
        plot.add_mesh(pv.read(args.scene),color="gray",opacity=.15,
                      show_scalar_bar=False)
    actor=plot.add_mesh(cloud(nonempty[0]),scalars="height",cmap="viridis",
                        clim=clim,point_size=args.point_size,
                        show_scalar_bar=False)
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
    plot.add_text("Space: pause/play | Left/Right: step | R: reset camera",
                  position="lower_left",font_size=10)
    plot.add_axes()
    plot.view_isometric()
    plot.reset_camera()
    state={"index":0,"playing":True}
    def display():
        i=state["index"]
        x=frames[i]
        actor.SetVisibility(bool(len(x)))
        if len(x):
            actor.mapper.dataset=cloud(x)
        status.SetText(2, f"Frame {i+1}/{len(frames)} | {len(x):,} points | "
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
    def tick(*_):
        if state["playing"]:
            state["index"]=(state["index"]+1)%len(frames)
            display()
    plot.add_key_event("space",toggle)
    plot.add_key_event("Left",lambda:step(-1))
    plot.add_key_event("Right",lambda:step(1))
    display()
    # Initialize and map the window before creating the Windows timer.
    plot.show(interactive_update=True,auto_close=False)
    interactor=plot.iren.interactor
    def on_timer(obj,event):
        if not plot._closed and not obj.GetDone():
            tick()
    observer=interactor.AddObserver("TimerEvent",on_timer)
    timer=interactor.CreateRepeatingTimer(max(1,round(1000/args.fps)))
    if not timer:
        plot.close()
        raise RuntimeError("VTK could not create playback timer")
    try:
        plot.iren.start()
    finally:
        state["playing"]=False
        interactor.RemoveObserver(observer)
        interactor.DestroyTimer(timer)
        plot.close()


if __name__=="__main__":
    main()
