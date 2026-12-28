"""Native orchard viewer and labelled scene export in metres."""
from pathlib import Path
import numpy as np
import pyvista as pv
from .surface import extract_surface
from ..architecture.statistical import build, STATS
from ..geometry.meshing import mesh_branches
from ..geometry.supports import tree_supports, row_supports, post_profiles, rod
from ..architecture.systems import load_preset

ROLES=["trunk","leader","scaffold","basal_stub","fruiting_branch","secondary","spur","shoot","bamboo","post","wire","ground","grass"]
COLORS=np.array([[105,76,51],[128,94,63],[139,103,67],[128,94,63],[146,100,62],[155,111,70],[160,119,76],[175,142,93],[180,161,107],[115,115,105],[150,155,160],[120,105,82],[91,135,65]],dtype=np.uint8)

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

def tree_seed(seed,index,independent=False):
    """Seed for one tree.

    Sequential seeding (seed+index) reproduces existing orchards, but orchards
    with nearby seeds then share trees. Use independent seeding for dataset splits.
    """
    if not independent: return seed+index
    return int(np.random.SeedSequence([seed,996,index]).generate_state(1,np.uint64)[0])

def build_scene(args):
    options={k:getattr(args,k,None) for k in ("v_opening","scaffolds","leader_height")}
    cfg=load_preset(args.preset,**options)
    support_cfg=cfg.get("supports",{})
    parts=[]; records=[]; sid=0
    support_rng=np.random.default_rng(np.random.SeedSequence([args.seed,998]))
    layout_rng=np.random.default_rng(np.random.SeedSequence([args.seed,994]))
    row_offsets=layout_rng.uniform(-args.row_jitter,args.row_jitter,args.rows)
    # Bounded, reproducible multi-scale terrain; interpolate the actual mesh surface.
    import trimesh
    x=(args.count-1)*args.tree_spacing; y=(args.rows-1)*args.row_spacing
    margin=max(6.,args.plant_jitter_x+1.,args.plant_jitter_y+args.row_jitter+1.,support_cfg.get("trellis",{}).get("end_margin",.5)+1.)
    gx=np.linspace(-margin,x+margin,int(np.ceil((x+2*margin)/.15))+1)
    gy=np.linspace(-margin,y+margin,int(np.ceil((y+2*margin)/.15))+1)
    bare_width=getattr(args,"bare_strip_width",1.)
    grass_enabled=not getattr(args,"no_grass",False)
    if not np.isfinite(bare_width) or not 0<=bare_width<=args.row_spacing:
        raise ValueError("invalid bare strip width")
    row_centers=np.arange(args.rows)*args.row_spacing+row_offsets
    if grass_enabled:
        edges=np.concatenate([row_centers-bare_width/2,row_centers+bare_width/2])
        gy=np.unique(np.concatenate([gy,edges]))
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
        seed=tree_seed(args.seed,i,getattr(args,"independent_tree_seeds",False))
        branches,record=build(args.preset,seed,not args.framework_only,args.height_variation,args.bend_probability,**options)
        mesh,labels=mesh_branches(branches,sides=6 if args.preview else 12,bark=args.bark and not args.preview,seed=seed)
        roles=np.array([ROLES.index(b["role"]) for b in branches])[labels]
        parts.append(poly(mesh,origin,i,labels,roles))
        records.append(dict(tree_id=i,row=row,column=col,origin=origin.tolist(),nominal_origin=nominal.tolist(),seed=seed,**record))
        if not args.no_supports:
            for m,role in tree_supports(support_cfg,origin,support_rng,[b for b in branches if b["role"]=="leader"]): support(m,role,np.zeros(3))
        print(f"Tree {i+1}/{args.rows*args.count}",flush=True)
    if not args.no_supports:
        half=(args.count-1)*args.tree_spacing/2
        for row in range(args.rows):
            for m,role in row_supports(support_cfg.get("trellis",{}),row*args.row_spacing+row_offsets[row],half):
                shift=np.array([half,0,0.])
                if role=='post':
                    center=m.vertices.mean(axis=0)+shift
                    if "posts" in support_cfg.get("trellis",{}): center[1]=row*args.row_spacing+row_offsets[row]
                    shift[2]=elevation(*center[:2])
                support(m,role,shift)
            # Intermediate posts in gaps after groups of four trees.
            # End anchors remain outside the planted row.
            trellis=support_cfg.get("trellis",{})
            for station in range(args.post_every,args.count,args.post_every):
                px=(station-.5)*args.tree_spacing
                for (y0,z0),(y1,z1) in post_profiles(trellis):
                    row_y=row*args.row_spacing+row_offsets[row]
                    z=elevation(px,row_y if "posts" in trellis else row_y+y0)
                    m=rod([px,row_y+y0,z+z0],[px,row_y+y1,z+z1],trellis.get("post_radius",.045))
                    support(m,"post",np.zeros(3))
    if not args.no_ground:
        ids=np.arange(X.size).reshape(X.shape)
        a=ids[:-1,:-1].ravel(); b=ids[1:,:-1].ravel()
        c=ids[1:,1:].ravel(); d=ids[:-1,1:].ravel()
        faces=np.vstack([np.column_stack([a,b,c]),np.column_stack([a,c,d])])
        m=trimesh.Trimesh(vertices=np.column_stack([X.ravel(),Y.ravel(),Z.ravel()]),faces=faces,process=False)
        n=len(faces)
        roles=np.full(n,ROLES.index("ground"))
        if grass_enabled:
            cy=m.vertices[faces,1].mean(axis=1)
            bare=np.min(np.abs(cy[:,None]-row_centers),axis=1)<bare_width/2
            roles[~bare]=ROLES.index("grass")
        parts.append(poly(m,np.zeros(3),-1,np.full(n,-1),roles))
    scene=extract_surface(pv.MultiBlock(parts).combine(merge_points=False))
    return scene,records

