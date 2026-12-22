"""Run a small orchard scene and export labelled scans."""
import argparse
import json
from pathlib import Path
import numpy as np
import yaml
import trimesh
import plotly.graph_objects as go
from orchard import build_orchard,label_scan
from lidar import scan

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--preset",choices=["chandelier","spindle","v_hedge"],default="chandelier")
    p.add_argument("--rows",type=int,default=2)
    p.add_argument("--trees",type=int,default=3,help="Trees per row")
    p.add_argument("--row-spacing",type=float,default=3.5)
    p.add_argument("--tree-spacing",type=float,default=1.5)
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--columns",type=int,default=1024)
    p.add_argument("--position",type=float,nargs=3,action="append",help="Repeat for multiple static sensor positions")
    p.add_argument("--output",type=Path,default=Path("orchard_output"))
    p.add_argument("--no-ground",action="store_true")
    p.add_argument('--supports',action='store_true',help='Include bamboo and trellis')
    args=p.parse_args()
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{args.preset}.yaml").read_text())
    out=args.output; out.mkdir(parents=True,exist_ok=True)
    mesh,labels,instances=build_orchard(cfg,args.rows,args.trees,args.row_spacing,args.tree_spacing,args.seed,not args.no_ground,supports=args.supports)
    mesh.export(out/"orchard.ply"); np.savez_compressed(out/"face_labels.npz",**labels)
    positions=args.position or [[0,0 if args.rows%2==0 else -args.row_spacing/2,1.5]]
    fig=go.Figure()
    fig.add_trace(go.Mesh3d(x=mesh.vertices[:,0],y=mesh.vertices[:,1],z=mesh.vertices[:,2],i=mesh.faces[:,0],j=mesh.faces[:,1],k=mesh.faces[:,2],opacity=.15,color="tan",name="Scene mesh",showlegend=True))
    if args.supports:
        for role,color in [('bamboo','olivedrab'),('post','slategray'),('wire','gray')]:
            f=mesh.faces[labels['organ_type']==role]
            if len(f):
                v,inv=np.unique(f,return_inverse=True); q=mesh.vertices[v]; f=inv.reshape(-1,3)
                fig.add_trace(go.Mesh3d(x=q[:,0],y=q[:,1],z=q[:,2],i=f[:,0],j=f[:,1],k=f[:,2],color=color,name=role,showlegend=True))
    records=[]
    for i,pos in enumerate(positions):
        s=label_scan(scan(mesh,pos,columns=args.columns),labels)
        np.savez_compressed(out/f"scan_{i:03d}.npz",**s)
        trimesh.PointCloud(s["xyz"]).export(out/f"scan_{i:03d}.ply")
        xyz=s["xyz"]
        fig.add_trace(go.Scatter3d(x=xyz[:,0],y=xyz[:,1],z=xyz[:,2],mode="markers",marker=dict(size=2,color=s["tree_id"],colorscale="Viridis"),name=f"Scan {i}"))
        fig.add_trace(go.Scatter3d(x=[pos[0]],y=[pos[1]],z=[pos[2]],mode="markers",marker=dict(size=6,symbol="diamond"),name=f"Sensor {i}"))
        records.append(dict(position=pos,points=len(xyz),wood_points=int(np.sum(s["tree_id"]>=0))))
    fig.update_layout(scene=dict(aspectmode="data"),title="Virtual orchard and static LiDAR scans")
    fig.write_html(out/"scene.html")
    metadata=dict(config=cfg,arguments={**vars(args),"output":str(out)},instances=instances,scans=records)
    (out/"metadata.json").write_text(json.dumps(metadata,indent=2))
    print(json.dumps(records,indent=2))

if __name__=="__main__":
    main()
