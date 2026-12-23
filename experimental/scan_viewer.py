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
    for path in files:
        with np.load(path,allow_pickle=False) as data:
            frames.append(np.asarray(data["xyz"],dtype=np.float32))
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
        status.SetInput(f"Frame {i+1}/{len(frames)} | {len(x):,} points | "
                        +("Playing" if state["playing"] else "Paused"))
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
    # VTK repeating timer runs on the GUI thread; camera is never reset on updates.
    plot.show(interactive_update=True,auto_close=False)
    import time
    period=1/args.fps
    deadline=time.monotonic()+period
    try:
        while not plot._closed:
            plot.update(stime=1,force_redraw=False)
            now=time.monotonic()
            if now>=deadline:
                tick()
                deadline=now+period
            time.sleep(.005)
    finally:
        plot.close()


if __name__=="__main__":
    main()
