"""Inspect woody architecture directly, without running ray tracing."""
import argparse
from pathlib import Path
import numpy as np
import yaml
import plotly.graph_objects as go
from growth import generate,mesh_branches

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--preset",choices=["chandelier","spindle","v_hedge"],default="chandelier")
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--full",action="store_true")
    p.add_argument("--output",default="framework.html")
    args=p.parse_args()
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{args.preset}.yaml").read_text())
    branches=generate(cfg,args.seed,framework_only=not args.full)
    mesh,ids=mesh_branches(branches)
    roles=np.array([branches[i]["role"] for i in ids])
    fig=go.Figure()
    colors=dict(trunk="#62442c",leader="#93643e",scaffold="#bc915f",lateral="#aa7950",secondary="#c8a47a",spur="#788c53",shoot="#668f99",stub="#888888")
    for role in sorted(set(roles)):
        f=mesh.faces[roles==role]
        v,inv=np.unique(f,return_inverse=True)
        q=mesh.vertices[v]; f=inv.reshape(-1,3)
        fig.add_trace(go.Mesh3d(x=q[:,0],y=q[:,1],z=q[:,2],i=f[:,0],j=f[:,1],k=f[:,2],color=colors.get(role,"tan"),name=role,showlegend=True))
    fig.update_layout(scene=dict(aspectmode="data",xaxis_title="Along row (m)",yaxis_title="Across row (m)",zaxis_title="Height (m)",camera=dict(eye=dict(x=.15,y=-2.5,z=.4))),title=f"{args.preset} | seed {args.seed} | {'full tree' if args.full else 'permanent framework'}")
    fig.write_html(args.output)
    print({role:sum(b["role"]==role for b in branches) for role in sorted(set(roles))})

if __name__=="__main__":
    main()
