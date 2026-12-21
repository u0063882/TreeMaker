from pathlib import Path
import numpy as np, yaml, trimesh, json
import plotly.graph_objects as go
from growth import generate,mesh_branches,mesh_branches_legacy
import argparse
parser=argparse.ArgumentParser()
parser.add_argument('--legacy',action='store_true',help='Use original segmented cylinders')
parser.add_argument('--preset',choices=['chandelier','spindle','v_hedge'],default=None)
parser.add_argument('--seed',type=int,default=42)
args=parser.parse_args()
from lidar import scan
from matplotlib import pyplot as plt
P=Path(__file__).parent
cfg_path=P/'presets'/f'{args.preset}.yaml' if args.preset else P/'rules.yaml'
cfg=yaml.safe_load(cfg_path.read_text()); b=generate(cfg,seed=args.seed); mesh,labels=(mesh_branches_legacy if args.legacy else mesh_branches)(b); mesh.export(P/'tree.ply'); (P/'skeleton.json').write_text(json.dumps([{**x,'points':x['points'].tolist(),'radii':x['radii'].tolist()} for x in b])); np.save(P/'face_branch_ids.npy',labels)
# Verify nearest hit and range rejection on known geometry.
box=trimesh.creation.box(extents=[1,1,1]); box.apply_translation([3,0,0]); test=scan(box,[0,0,0],columns=4,elevations=[0]); assert np.allclose(test['range'],[2.5]); assert len(scan(box,[0,0,0],columns=4,elevations=[0],min_range=3)['xyz'])==0
fig=go.Figure(); fig.add_trace(go.Mesh3d(x=mesh.vertices[:,0],y=mesh.vertices[:,1],z=mesh.vertices[:,2],i=mesh.faces[:,0],j=mesh.faces[:,1],k=mesh.faces[:,2],color='tan',opacity=.22,name='Tree mesh',showlegend=True)); stats=[]
for name,pos,color in [('front',[0,-2,1.5],'royalblue'),('back',[0,2,1.5],'firebrick')]:
    s=scan(mesh,pos); s['branch_id']=labels[s['face_id']]; s['organ_type']=np.array([b[i]['role'] for i in s['branch_id']]); np.savez_compressed(P/f'{name}.npz',**s); trimesh.PointCloud(s['xyz']).export(P/f'{name}.ply'); xyz=s['xyz']; fig.add_trace(go.Scatter3d(x=xyz[:,0],y=xyz[:,1],z=xyz[:,2],mode='markers',marker=dict(size=2,color=color),name=name)); fig.add_trace(go.Scatter3d(x=[pos[0]],y=[pos[1]],z=[pos[2]],mode='markers',marker=dict(size=7,color=color,symbol='diamond'),name=name+' sensor')); stats.append((name,len(xyz),len(set(s['branch_id']))));
    plt.figure(figsize=(7,5)); plt.scatter(xyz[:,0],xyz[:,2],c=s['range'],s=3,cmap='viridis'); plt.colorbar(label='Range (m)'); plt.axis('equal'); plt.xlabel('Along row (m)'); plt.ylabel('Height (m)'); plt.title(name+' OS0-128 scan'); plt.tight_layout(); plt.savefig(P/f'{name}.png',dpi=150); plt.close()
fig.update_layout(scene=dict(aspectmode='data',xaxis_title='X (m)',yaxis_title='Y (m)',zaxis_title='Z (m)'),title='Virtual OS0-128: two static scans'); fig.write_html(P/'scene.html',include_plotlyjs=True); print(len(b),len(mesh.faces),stats)
