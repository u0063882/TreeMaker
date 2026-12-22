"""Interactive manual perspective alignment; reference images stay local."""
import argparse
from pathlib import Path
import numpy as np
import yaml
from matplotlib import pyplot as plt
from matplotlib.widgets import Slider, RadioButtons
from matplotlib.collections import LineCollection, PolyCollection
from scipy.spatial.transform import Rotation
from growth import generate, mesh_branches

def project(points, yaw, pitch, roll, distance, focal, cx, cy, height):
    # Camera looks along +Y at zero yaw, with image up along world Z.
    q=np.asarray(points)-[0,0,height]
    q=Rotation.from_euler("z",yaw,degrees=True).apply(q)
    q=Rotation.from_euler("x",pitch,degrees=True).apply(q)
    depth=q[:,1]+distance
    xy=q[:,[0,2]].copy()
    xy=Rotation.from_euler("z",roll,degrees=True).as_matrix()[:2,:2] @ xy.T
    uv=np.column_stack([cx+focal*xy[0]/np.maximum(depth,1e-6),cy-focal*xy[1]/np.maximum(depth,1e-6)])
    return uv,depth

def main():
    p=argparse.ArgumentParser()
    p.add_argument("image",type=Path)
    p.add_argument("--preset",default="chandelier",choices=["chandelier","spindle","v_hedge"])
    p.add_argument("--seed",type=int,default=42)
    args=p.parse_args()
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{args.preset}.yaml").read_text())
    branches=generate(cfg,args.seed,framework_only=True)
    mesh,ids=mesh_branches(branches)
    roles=np.array([b["role"] for b in branches])
    im=plt.imread(args.image) if args.image.suffix.lower()!=".webp" else np.asarray(__import__("PIL.Image",fromlist=["open"]).open(args.image).convert("RGB"))
    h,w=im.shape[:2]
    fig,ax=plt.subplots(figsize=(13,9))
    fig.subplots_adjust(left=.05,right=.78,bottom=.34,top=.95)
    ax.imshow(im); ax.set_xlim(0,w); ax.set_ylim(h,0); ax.set_axis_off()
    lines=LineCollection([],colors="cyan",linewidths=1.5)
    polys=PolyCollection([],facecolors="cyan",edgecolors="none")
    ax.add_collection(polys); ax.add_collection(lines)
    specs=[("Yaw",-180,180,0),("Pitch",-45,45,0),("Roll",-45,45,0),("Distance",.5,20,4),("Focal px",.2*w,4*w,w),("Center X",0,w,w/2),("Center Y",0,h,h/2),("Target Z",0,4,1.5),("Opacity",0,1,.45)]
    sliders=[]
    for i,(name,lo,hi,val) in enumerate(specs):
        sliders.append(Slider(fig.add_axes([.19,.30-i*.029,.55,.019]),name,lo,hi,valinit=val))
    layer=RadioButtons(fig.add_axes([.80,.65,.19,.19]),["Trunk","Main axes","Scaffolds"],active=1)
    mode=RadioButtons(fig.add_axes([.80,.47,.19,.13]),["Centerlines","Silhouette"],active=0)
    def update(_=None):
        vals=[s.val for s in sliders]; opacity=vals.pop()
        allowed={"Trunk":["trunk"],"Main axes":["trunk","leader"],"Scaffolds":["trunk","leader","scaffold"]}[layer.value_selected]
        selected=np.isin(roles,allowed)
        segs=[]
        for b,ok in zip(branches,selected):
            if not ok: continue
            uv,d=project(b["points"],*vals)
            valid=(d[:-1]>.01)&(d[1:]>.01)
            segs.extend(np.stack([uv[:-1],uv[1:]],axis=1)[valid])
        lines.set_segments(segs)
        uv,d=project(mesh.vertices,*vals)
        faces=mesh.faces[selected[ids]]
        faces=faces[np.all(d[faces]>.01,axis=1)]
        polys.set_verts(uv[faces])
        # Opaque union-like silhouette; alpha applied to the collection.
        lines.set_visible(mode.value_selected=="Centerlines")
        polys.set_visible(mode.value_selected=="Silhouette")
        lines.set_alpha(opacity); polys.set_alpha(opacity)
        fig.canvas.draw_idle()
    for s in sliders: s.on_changed(update)
    layer.on_clicked(update); mode.on_clicked(update)
    update(); plt.show()

if __name__=="__main__":
    main()
