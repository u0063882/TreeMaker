"""Native orchard viewer and labelled scene export in metres."""
import argparse
import json
from pathlib import Path
import numpy as np
import pyvista as pv
import yaml
from statistical_framework import build, STATS
from meshing import mesh_branches
from supports import tree_supports, row_supports, rod

ROLES=["trunk","leader","scaffold","basal_stub","fruiting_branch","secondary","spur","shoot","bamboo","post","wire","ground"]
COLORS=np.array([[105,76,51],[128,94,63],[139,103,67],[128,94,63],[146,100,62],[155,111,70],[160,119,76],[175,142,93],[180,161,107],[115,115,105],[150,155,160],[120,105,82]],dtype=np.uint8)

def poly(mesh,origin,tree_id,branch_ids,roles,support_id=-1):
    f=np.asarray(mesh.faces,dtype=np.int64)
    cells=np.column_stack([np.full(len(f),3),f]).ravel()
    out=pv.PolyData((mesh.vertices+origin).astype(np.float32),cells)
    out.cell_data["tree_id"]=np.full(len(f),tree_id,dtype=np.int32)
    out.cell_data["branch_id"]=np.asarray(branch_ids,dtype=np.int32)
    out.cell_data["organ_type"]=np.asarray(roles,dtype=np.int32)
    out.cell_data["support_id"]=np.full(len(f),support_id,dtype=np.int32)
    out.cell_data["rgb"]=COLORS[out.cell_data["organ_type"]]
    return out

def build_scene(args):
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{args.preset}.yaml").read_text())
    support_cfg=cfg.get("supports",{})
    parts=[]; records=[]; sid=0
    layout_rng=np.random.default_rng(np.random.SeedSequence([args.seed,994]))
    row_offsets=layout_rng.uniform(-args.row_jitter,args.row_jitter,args.rows)
    # Bounded, reproducible multi-scale terrain; interpolate the actual mesh surface.
    import trimesh
    x=(args.count-1)*args.tree_spacing; y=(args.rows-1)*args.row_spacing
    margin=max(3.,args.plant_jitter_x+1.,args.plant_jitter_y+args.row_jitter+1.,support_cfg.get("trellis",{}).get("end_margin",.5)+1.)
    gx=np.linspace(-margin,x+margin,int(np.ceil((x+2*margin)/.15))+1)
    gy=np.linspace(-margin,y+margin,int(np.ceil((y+2*margin)/.15))+1)
    X,Y=np.meshgrid(gx,gy,indexing="ij")
    terrain_rng=np.random.default_rng(np.random.SeedSequence([args.seed,995]))
    Z=np.zeros_like(X)
    for wavelength,weight in [(12.,.45),(5.,.30),(2.,.18),(.65,.07)]:
        angle,phase=terrain_rng.uniform(0,2*np.pi,2)
        Z+=weight*np.sin(2*np.pi*(X*np.cos(angle)+Y*np.sin(angle))/wavelength+phase)
    Z*=args.ground_amplitude if not args.no_ground else 0.
    # Piecewise linear interpolation using the same diagonal as the triangles.
    def elevation(px,py):
        i=int(np.clip(np.searchsorted(gx,px)-1,0,len(gx)-2))
        j=int(np.clip(np.searchsorted(gy,py)-1,0,len(gy)-2))
        u=(px-gx[i])/(gx[i+1]-gx[i]); v=(py-gy[j])/(gy[j+1]-gy[j])
        if u>=v:
            return float((1-u)*Z[i,j]+(u-v)*Z[i+1,j]+v*Z[i+1,j+1])
        return float((1-v)*Z[i,j]+(v-u)*Z[i,j+1]+u*Z[i+1,j+1])
    def support(mesh,role,origin):
        nonlocal sid
        n=len(mesh.faces)
        parts.append(poly(mesh,origin,-1,np.full(n,-1),np.full(n,ROLES.index(role)),sid))
        sid+=1
    for i in range(args.rows*args.count):
        row,col=divmod(i,args.count)
        origin=np.array([col*args.tree_spacing,row*args.row_spacing,0.])
        nominal=origin.copy()
        origin[0]+=layout_rng.uniform(-args.plant_jitter_x,args.plant_jitter_x)
        origin[1]+=row_offsets[row]+layout_rng.uniform(-args.plant_jitter_y,args.plant_jitter_y)
        origin[2]=elevation(*origin[:2])
        seed=args.seed+i
        branches,record=build(args.preset,seed,not args.framework_only,args.height_variation,args.bend_probability)
        mesh,labels=mesh_branches(branches,sides=6 if args.preview else 12,bark=args.bark and not args.preview,seed=seed)
        roles=np.array([ROLES.index(b["role"]) for b in branches])[labels]
        parts.append(poly(mesh,origin,i,labels,roles))
        records.append(dict(tree_id=i,row=row,column=col,origin=origin.tolist(),nominal_origin=nominal.tolist(),seed=seed,**record))
        if not args.no_supports:
            for m,role in tree_supports(support_cfg,origin): support(m,role,np.zeros(3))
        print(f"Tree {i+1}/{args.rows*args.count}",flush=True)
    if not args.no_supports:
        half=(args.count-1)*args.tree_spacing/2
        for row in range(args.rows):
            for m,role in row_supports(support_cfg.get("trellis",{}),row*args.row_spacing+row_offsets[row],half):
                shift=np.array([half,0,0.])
                if role=='post':
                    center=m.vertices.mean(axis=0)+shift
                    shift[2]=elevation(*center[:2])
                support(m,role,shift)
            # Intermediate posts at nominal tree stations 4, 8, 12, ...
            # End anchors remain outside the planted row.
            trellis=support_cfg.get("trellis",{})
            for station in range(args.post_every,args.count+1,args.post_every):
                px=(station-1)*args.tree_spacing
                for offset in trellis.get("post_offsets",[0]):
                    py=row*args.row_spacing+row_offsets[row]+offset
                    z=elevation(px,py)
                    m=rod([px,py,z],[px,py,z+trellis.get("post_height",3.3)],trellis.get("post_radius",.045))
                    support(m,"post",np.zeros(3))
    if not args.no_ground:
        ids=np.arange(X.size).reshape(X.shape)
        a=ids[:-1,:-1].ravel(); b=ids[1:,:-1].ravel()
        c=ids[1:,1:].ravel(); d=ids[:-1,1:].ravel()
        faces=np.vstack([np.column_stack([a,b,c]),np.column_stack([a,c,d])])
        m=trimesh.Trimesh(vertices=np.column_stack([X.ravel(),Y.ravel(),Z.ravel()]),faces=faces,process=False)
        n=len(faces)
        parts.append(poly(m,np.zeros(3),-1,np.full(n,-1),np.full(n,ROLES.index("ground"))))
    scene=pv.MultiBlock(parts).combine(merge_points=False).extract_surface()
    return scene,records

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--preset",choices=STATS,default="chandelier")
    p.add_argument("--rows",type=int,default=8)
    p.add_argument("--count",type=int,default=8)
    p.add_argument("--tree-spacing",type=float,default=1.5)
    p.add_argument("--row-spacing",type=float,default=3.5)
    p.add_argument("--plant-jitter-x",type=float,default=.10,help="Maximum along-row planting deviation in metres")
    p.add_argument("--plant-jitter-y",type=float,default=.05,help="Maximum across-row planting deviation in metres")
    p.add_argument("--row-jitter",type=float,default=.04,help="Maximum shared row offset in metres")
    p.add_argument("--ground-amplitude",type=float,default=.08,help="Maximum terrain elevation deviation in metres")
    p.add_argument("--post-every",type=int,default=4,help="Intermediate post interval in tree stations")
    p.add_argument("--seed",type=int,default=42)
    p.add_argument("--height-variation",type=float,default=.025)
    p.add_argument("--bend-probability",type=float,default=.12)
    for flag in ["bark","preview","framework-only","no-supports","no-ground","no-show"]:
        p.add_argument("--"+flag,action="store_true")
    p.add_argument("--output",type=Path,default=Path("orchard_8x8.vtp"))
    p.add_argument("--load",type=Path,help="Open an existing VTP without regenerating")
    args=p.parse_args()
    if args.load:
        scene=pv.read(args.load)
    else:
        if args.post_every<1: p.error("post interval must be positive")
        if min(args.rows,args.count)<1 or min(args.tree_spacing,args.row_spacing)<=0: p.error("positive counts and spacing required")
        if not 0<=args.plant_jitter_x<args.tree_spacing/2 or not 0<=args.plant_jitter_y or not 0<=args.row_jitter or args.plant_jitter_y+args.row_jitter>=args.row_spacing/2: p.error("invalid planting jitter")
        if not np.isfinite(args.ground_amplitude) or args.ground_amplitude<0: p.error("invalid ground amplitude")
        if not 0<=args.height_variation<=.15 or not 0<=args.bend_probability<=1: p.error("invalid variation or probability")
        if args.output.suffix.lower()!=".vtp": p.error("output must end in .vtp")
        scene,records=build_scene(args)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        scene.save(args.output,binary=True)
        meta={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
        meta.update(units="m",organ_types=ROLES,trees=records)
        args.output.with_suffix(".json").write_text(json.dumps(meta,indent=2))
        print(f"Saved {args.output} ({args.output.stat().st_size/1e6:.1f} MB)")
    print(f"{scene.n_points:,} vertices; {scene.n_cells:,} cells")
    if not args.no_show:
        plot=pv.Plotter()
        plot.add_mesh(scene,scalars="rgb",rgb=True,preference="cell",show_scalar_bar=False)
        plot.add_axes()
        plot.show_grid()
        plot.view_isometric()
        plot.show()

if __name__=="__main__":
    main()
