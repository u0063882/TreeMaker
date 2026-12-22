"""Local 2D reference annotation editor; coordinates are image pixels."""
import argparse
import json
from pathlib import Path
import numpy as np
from PIL import Image
import matplotlib.pyplot as plt
from matplotlib.widgets import RadioButtons, Button, Slider
from matplotlib.collections import LineCollection

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("image",type=Path)
    parser.add_argument("--load",type=Path)
    parser.add_argument("--output",type=Path,default=Path("reference_graph.json"))
    args=parser.parse_args()
    im=np.asarray(Image.open(args.image).convert("RGB"))
    h,w=im.shape[:2]
    # Root, fork, central axis, and two bent outer axes.
    rough=[[.5,.9],[.5,.72],[.5,.48],[.5,.13],[.37,.70],[.30,.59],[.30,.15],[.63,.70],[.70,.59],[.70,.17]]
    nodes=np.array(rough)*[w,h]
    parents=[-1,0,1,2,1,4,5,1,7,8]
    widths=[.035*w,.030*w,.022*w,.010*w,.022*w,.018*w,.008*w,.022*w,.018*w,.008*w]
    if args.load:
        data=json.loads(args.load.read_text())
        nodes=np.asarray(data["nodes"],float)
        parents=list(data["parents"]); widths=list(data["diameters_px"])
        if data["image_size"]!=[w,h]: raise ValueError("Annotation image size differs")
    fig,ax=plt.subplots(figsize=(13,9))
    fig.subplots_adjust(left=.03,right=.77,bottom=.08,top=.92)
    ax.imshow(im); ax.set_xlim(0,w); ax.set_ylim(h,0)
    ax.set_title("Drag nodes or whole graph; select a mode on the right")
    lines=LineCollection([],colors="cyan",alpha=.7)
    ax.add_collection(lines)
    dots=ax.scatter([],[],s=45,c="cyan",edgecolors="black",zorder=4)
    selected=None; drag=None
    mode=RadioButtons(fig.add_axes([.79,.58,.20,.31]),["Move node","Move graph","Insert point","Add branch","Delete point"])
    scale=Slider(fig.add_axes([.80,.49,.16,.025]),"Scale",.2,3,valinit=1)
    diameter=Slider(fig.add_axes([.80,.40,.16,.025]),"Diameter px",1,max(2,w*.12),valinit=w*.02)
    opacity=Slider(fig.add_axes([.80,.31,.16,.025]),"Opacity",.05,1,valinit=.7)
    save=Button(fig.add_axes([.80,.20,.16,.05]),"Save JSON")
    status=fig.text(.79,.12,"Select a node",fontsize=9,wrap=True)
    last_scale=1.; syncing=False
    def redraw():
        edges=[(p,i) for i,p in enumerate(parents) if p>=0]
        lines.set_segments([nodes[[p,i]] for p,i in edges])
        # Convert image-pixel diameters to display points.
        factor=abs(ax.transData.transform((1,0))[0]-ax.transData.transform((0,0))[0])*72/fig.dpi
        lines.set_linewidths([(widths[p]+widths[i])*.5*factor for p,i in edges])
        lines.set_alpha(opacity.val)
        dots.set_offsets(nodes)
        dots.set_facecolors(["yellow" if i==selected else "cyan" for i in range(len(nodes))])
        fig.canvas.draw_idle()
    def choose(i):
        nonlocal selected,syncing
        selected=i
        if i is not None:
            syncing=True; diameter.set_val(widths[i]); syncing=False
        redraw()
    def nearest(event):
        d=np.linalg.norm(ax.transData.transform(nodes)-[event.x,event.y],axis=1)
        i=int(np.argmin(d))
        return i if d[i]<15 else None
    def press(event):
        nonlocal nodes,drag,selected
        if event.inaxes!=ax or event.button!=1 or event.xdata is None: return
        q=np.array([event.xdata,event.ydata]); i=nearest(event); m=mode.value_selected
        if m=="Move graph":
            drag=("all",q,nodes.copy())
        elif m=="Move node":
            choose(i)
            if i is not None: drag=(i,q,nodes.copy())
        elif m=="Add branch":
            if i is not None: choose(i)
            elif selected is not None:
                nodes=np.vstack([nodes,q]); parents.append(selected); widths.append(max(1,widths[selected]*.65)); choose(len(nodes)-1)
        elif m=="Insert point":
            best=None
            for j,p in enumerate(parents):
                if p<0: continue
                a,b=ax.transData.transform(nodes[[p,j]])
                v=b-a; t=np.clip(np.dot(np.array([event.x,event.y])-a,v)/max(np.dot(v,v),1e-9),0,1)
                d=np.linalg.norm(a+t*v-[event.x,event.y])
                if best is None or d<best[0]: best=(d,j,p,t)
            if best and best[0]<20:
                _,j,p,t=best
                nodes=np.vstack([nodes,(1-t)*nodes[p]+t*nodes[j]])
                parents.append(p); widths.append((1-t)*widths[p]+t*widths[j]); parents[j]=len(nodes)-1; choose(len(nodes)-1)
        elif m=="Delete point" and i is not None:
            if parents[i]<0:
                status.set_text("Root cannot be deleted"); redraw(); return
            p=parents[i]
            parents[:]=[p if v==i else v for v in parents]
            parents.pop(i); widths.pop(i); nodes=np.delete(nodes,i,axis=0)
            parents[:]=[v-1 if v>i else v for v in parents]; choose(None)
    def motion(event):
        if drag is None or event.inaxes!=ax or event.xdata is None: return
        i,q,old=drag; delta=np.array([event.xdata,event.ydata])-q
        if i=="all": nodes[:]=old+delta
        else: nodes[i]=old[i]+delta
        redraw()
    def release(event):
        nonlocal drag
        drag=None
    def resize(v):
        nonlocal last_scale
        ratio=v/last_scale; last_scale=v
        nodes[:]=nodes[0]+(nodes-nodes[0])*ratio
        widths[:]=[x*ratio for x in widths]; redraw()
    def change_diameter(v):
        if selected is not None and not syncing: widths[selected]=v; redraw()
    def write(event):
        args.output.write_text(json.dumps(dict(image_size=[w,h],nodes=nodes.tolist(),parents=parents,diameters_px=widths,coordinate_system="image_pixels"),indent=2))
        status.set_text("Saved "+args.output.name); redraw()
    fig.canvas.mpl_connect("button_press_event",press)
    fig.canvas.mpl_connect("motion_notify_event",motion)
    fig.canvas.mpl_connect("button_release_event",release)
    fig.canvas.mpl_connect("resize_event",lambda e:redraw())
    scale.on_changed(resize); diameter.on_changed(change_diameter); opacity.on_changed(lambda v:redraw()); save.on_clicked(write)
    redraw(); plt.show()

if __name__=="__main__":
    main()
