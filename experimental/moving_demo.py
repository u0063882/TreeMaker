import argparse
import json
from pathlib import Path
import numpy as np
import yaml
import trimesh
import plotly.graph_objects as go
from orchard import build_orchard
from trajectory import straight_trajectory, acquire

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--preset",choices=["chandelier","spindle","v_hedge"],default="chandelier")
    p.add_argument("--rows",type=int,default=2)
    p.add_argument("--trees",type=int,default=3)
    p.add_argument("--row-spacing",type=float,default=3.5)
    p.add_argument("--tree-spacing",type=float,default=1.5)
    p.add_argument("--start",type=float,nargs=3,default=[-1.5,0,1.5])
    p.add_argument("--end",type=float,nargs=3,default=[1.5,0,1.5])
    p.add_argument("--speed",type=float,default=1.5)
    p.add_argument("--hz",type=float,default=10)
    p.add_argument("--columns",type=int,default=512)
    p.add_argument("--euler",type=float,nargs=3,default=[0,0,0])
    p.add_argument("--noise",type=float,default=0.)
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--output",type=Path,default=Path("moving_output"))
    p.add_argument('--supports',action='store_true',help='Include bamboo and trellis')
    args=p.parse_args()
    times,positions=straight_trajectory(args.start,args.end,args.speed,args.hz)
    if args.columns<1 or args.noise<0: p.error("Invalid columns or noise")
    out=args.output
    if out.exists() and any(out.iterdir()): p.error("Choose an empty output directory")
    out.mkdir(parents=True,exist_ok=True)
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{args.preset}.yaml").read_text())
    mesh,labels,instances=build_orchard(cfg,args.rows,args.trees,args.row_spacing,args.tree_spacing,args.seed,supports=args.supports)
    mesh.export(out/"orchard.ply")
    np.savez_compressed(out/"face_labels.npz",**labels)
    records=[]; clouds=[]; ids=[]
    for i,s in enumerate(acquire(mesh,labels,times,positions,args.euler,args.columns,args.noise,args.seed)):
        np.savez_compressed(out/f"frame_{i:05d}.npz",**s)
        clouds.append(s["xyz"]); ids.append(s["tree_id"])
        records.append(dict(frame=i,time=float(times[i]),position=positions[i].tolist(),points=len(s["xyz"])))
        print(f"Frame {i+1}/{len(times)}: {len(s['xyz'])} points",flush=True)
    xyz=np.concatenate(clouds); tree_ids=np.concatenate(ids)
    if len(xyz): trimesh.PointCloud(xyz).export(out/"combined.ply")
    fig=go.Figure()
    fig.add_trace(go.Mesh3d(x=mesh.vertices[:,0],y=mesh.vertices[:,1],z=mesh.vertices[:,2],i=mesh.faces[:,0],j=mesh.faces[:,1],k=mesh.faces[:,2],opacity=.12,color="tan",name="Orchard",showlegend=True))
    fig.add_trace(go.Scatter3d(x=xyz[:,0],y=xyz[:,1],z=xyz[:,2],mode="markers",marker=dict(size=1,color=tree_ids,colorscale="Viridis"),name="Combined returns"))
    fig.add_trace(go.Scatter3d(x=positions[:,0],y=positions[:,1],z=positions[:,2],mode="lines+markers",name="Sensor trajectory"))
    if args.supports:
        for role,color in [('bamboo','olivedrab'),('post','slategray'),('wire','gray')]:
            f=mesh.faces[labels['organ_type']==role]
            if len(f):
                v,inv=np.unique(f,return_inverse=True); q=mesh.vertices[v]; f=inv.reshape(-1,3)
                fig.add_trace(go.Mesh3d(x=q[:,0],y=q[:,1],z=q[:,2],i=f[:,0],j=f[:,1],k=f[:,2],color=color,name=role,showlegend=True))
    fig.update_layout(scene=dict(aspectmode="data"),title="Discrete moving LiDAR acquisition")
    fig.write_html(out/"scene.html")
    (out/"metadata.json").write_text(json.dumps(dict(mode="discrete_static_frames",config=cfg,arguments={**vars(args),"output":str(out)},instances=instances,frames=records),indent=2))

if __name__=="__main__":
    main()
