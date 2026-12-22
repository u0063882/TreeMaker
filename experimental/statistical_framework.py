"""Measurement-informed coarse frameworks; no reference graph or individual records."""
import argparse
from pathlib import Path
import json
import numpy as np
import yaml
from scipy.stats import truncnorm
from scipy.interpolate import PchipInterpolator
import plotly.graph_objects as go
from treemaker.architecture.statistical import build, STATS, sample, arc, profile
from meshing import mesh_branches

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--preset",choices=STATS,default="chandelier")
    p.add_argument("--full",action="store_true",help="Add mature fruiting wood and basal stubs")
    p.add_argument("--preview",action="store_true",help="Lightweight orchard visualization; no geometric bark and fewer tube sides")
    p.add_argument("--bark",action="store_true",help="Geometric bark on permanent wood")
    p.add_argument("--supports",action="store_true")
    p.add_argument("--height-variation",type=float,default=.025)
    p.add_argument("--bend-probability",type=float,default=.12)
    p.add_argument("--rows",type=int,default=1)
    p.add_argument("--tree-spacing",type=float,default=1.5)
    p.add_argument("--row-spacing",type=float,default=3.5)
    p.add_argument("--count",type=int,default=6)
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--output",type=Path,default=Path("statistical_framework.html"))
    args=p.parse_args()
    if min(args.count,args.rows)<1 or min(args.tree_spacing,args.row_spacing)<=0: p.error("positive counts and spacing required")
    if not 0<=args.height_variation<=.15 or not 0<=args.bend_probability<=1: p.error("invalid variation or probability")
    fig=go.Figure(); records=[]
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{args.preset}.yaml").read_text())
    support_cfg=cfg.get("supports",{})
    from supports import tree_supports,row_supports
    def show_support(mesh,role,shift=0):
        v=mesh.vertices.copy(); v[:,0]+=shift; f=mesh.faces
        fig.add_trace(go.Mesh3d(x=v[:,0].astype(np.float32),y=v[:,1].astype(np.float32),z=v[:,2].astype(np.float32),i=f[:,0].astype(np.int32),j=f[:,1].astype(np.int32),k=f[:,2].astype(np.int32),color={"bamboo":"#b3a16b","post":"#77776c","wire":"#92979d"}[role],name=role,legendgroup=role,showlegend=False))
    for i in range(args.count*args.rows):
        row,col=divmod(i,args.count)
        origin=np.array([col*args.tree_spacing,row*args.row_spacing,0.])
        seed=args.seed+i
        branches,record=build(args.preset,seed,args.full,args.height_variation,args.bend_probability)
        mesh,labels=mesh_branches(branches,sides=6 if args.preview else 12,bark=args.bark and not args.preview,seed=seed)
        v=mesh.vertices.copy(); v+=origin
        f=mesh.faces
        fig.add_trace(go.Mesh3d(x=v[:,0],y=v[:,1],z=v[:,2],i=f[:,0],j=f[:,1],k=f[:,2],color="#92643e",name=f"Seed {seed}",showlegend=True))
        records.append(dict(tree_id=i,row=row,column=col,origin=origin.tolist(),seed=seed,**record))
        if args.supports:
            for m,role in tree_supports(support_cfg,origin): show_support(m,role)
    if args.supports:
        half=(args.count-1)*args.tree_spacing/2
        for row in range(args.rows):
            for m,role in row_supports(support_cfg.get("trellis",{}),row*args.row_spacing,half): show_support(m,role,half)
    fig.update_layout(title=f"{args.preset}: statistical diameter baseline",scene=dict(aspectmode="data",camera=dict(eye=dict(x=.1,y=-2.5,z=.4)),xaxis_title="Along row (m)",yaxis_title="Across row (m)",zaxis_title="Height (m)"))
    fig.write_html(str(args.output))
    print(f"HTML size: {args.output.stat().st_size/1e6:.1f} MB")
    args.output.with_suffix(".json").write_text(json.dumps(dict(preset=args.preset,units="m",full=args.full,preview=args.preview,bark=args.bark and not args.preview,supports=args.supports,height_variation=args.height_variation,bend_probability=args.bend_probability,rows=args.rows,trees_per_row=args.count,tree_spacing=args.tree_spacing,row_spacing=args.row_spacing,samples=records),indent=2))
    print("Saved",args.output)

if __name__=="__main__":
    main()
