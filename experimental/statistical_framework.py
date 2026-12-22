"""Measurement-informed coarse frameworks; no reference graph or individual records."""
import argparse
from pathlib import Path
import json
import numpy as np
import yaml
from scipy.stats import truncnorm
from scipy.interpolate import PchipInterpolator
import plotly.graph_objects as go
from growth import generate
from meshing import mesh_branches

# Equivalent circular diameters in metres, sample mean and sample SD.
# RefManualMeasurements.xlsx: A,B,C for chandelier/V; A,C,D,E,F for spindle.
STATS = {
  "chandelier": [
    {
      "mean": 0.14392912020277068,
      "sd": 0.002927182051624685,
      "n": 6
    },
    {
      "mean": 0.07379484194694214,
      "sd": 0.010548343306094433,
      "n": 6
    },
    {
      "mean": 0.040531458840736015,
      "sd": 0.003050907963859736,
      "n": 6
    }
  ],
  "spindle": [
    {
      "mean": 0.1438230169073761,
      "sd": 0.007298719133269423,
      "n": 6
    },
    {
      "mean": 0.05623474655913636,
      "sd": 0.009510312469352772,
      "n": 6
    },
    {
      "mean": 0.05665915974071474,
      "sd": 0.010215714324099314,
      "n": 6
    },
    {
      "mean": 0.05660610809301744,
      "sd": 0.01117338736065749,
      "n": 6
    },
    {
      "mean": 0.07761456058114763,
      "sd": 0.01401636178577397,
      "n": 6
    }
  ],
  "v_hedge": [
    {
      "mean": 0.1525159083229191,
      "sd": 0.013280846413095638,
      "n": 7
    },
    {
      "mean": 0.04551831372428206,
      "sd": 0.007253927766269394,
      "n": 7
    },
    {
      "mean": 0.037787930774104285,
      "sd": 0.009711867602808386,
      "n": 7
    }
  ]
}

def sample(stat,rng):
    m,s=stat["mean"],stat["sd"]
    return float(truncnorm.rvs(max(-2.5,-m/s),2.5,loc=m,scale=s,random_state=rng))

def arc(p):
    return np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]

def profile(b, locations, diameters):
    b["radii"]=PchipInterpolator(locations,np.asarray(diameters)/2)(arc(b["points"]))

def build(preset,seed,full=False,height_variation=.025,bend_probability=.12):
    rng=np.random.default_rng(np.random.SeedSequence([seed,991]))
    stats=STATS[preset]
    cfg=yaml.safe_load((Path(__file__).parent/"presets"/f"{preset}.yaml").read_text())
    cfg["productions"]=[]
    cfg.get("variation",{}).update(radius=0)
    cfg["architecture"].pop("mature_wood",None)
    cfg["variation"]["height"]=height_variation
    branches=generate(cfg,seed,framework_only=True)
    # Separate random stream preserves the sampled diameter distributions.
    gnarl_rng=np.random.default_rng(np.random.SeedSequence([seed,993]))
    trunk=branches[0]
    p=trunk["points"]
    h=p[-1,2]-p[0,2]
    u=np.clip((p[:,2]-p[0,2])/h,0,1)
    lean=gnarl_rng.normal(0,.035,2)
    crooked=gnarl_rng.normal(0,.022,2)
    def offset(u):
        u=np.asarray(u)[...,None]
        return u*lean+np.sin(np.pi*u)*crooked
    # Translate each permanent axis with its attachment, preserving connectivity.
    for b in branches[1:]:
        f=np.clip((b["points"][0,2]-p[0,2])/h,0,1)
        b["points"][:,:2]+=offset(f)
    p[:,:2]+=offset(u)
    shape_rng=np.random.default_rng(np.random.SeedSequence([seed,992]))
    bends=[]
    if preset=="chandelier":
        for i,b in enumerate(branches[1:],1):
            p=b["points"]; u=(p[:,2]-p[0,2])/(p[-1,2]-p[0,2])
            # Keep permanent tops close to the common nominal training height.
            target=cfg["height"]*(1+shape_rng.uniform(-height_variation,height_variation))
            p[:,2]=p[0,2]+u*(target-p[0,2])
            if shape_rng.random()<bend_probability:
                center=shape_rng.uniform(.48,.70); width=shape_rng.uniform(.20,.29)
                amplitude=shape_rng.uniform(.16,.30); phi=shape_rng.uniform(0,2*np.pi)
                t=np.clip((u-center)/width,-1,1)
                offset=amplitude*(1-t*t)**2
                p[:,:2]+=offset[:,None]*np.array([np.cos(phi),np.sin(phi)])
                bends.append(dict(branch=i,amplitude=amplitude,center=center,width=width))
    trunk=branches[0]; d=sample(stats[0],rng); s=arc(trunk["points"])
    a=float(np.interp(.3,trunk["points"][:,2],s))
    profile(trunk,[0,a,s[-1]],[1.08*d,d,.85*d])
    z=trunk["points"][:,2]
    # Smooth swelling envelope, normalized at the measured height.
    def swelling(z):
        return .25*np.exp(-(z/.095)**2)+sum(a*np.exp(-((z-c)/w)**2) for a,c,w in knots)
    knots=[(gnarl_rng.uniform(.10,.28),gnarl_rng.uniform(.10,.85)*h,gnarl_rng.uniform(.035,.09)) for _ in range(int(gnarl_rng.integers(1,4)))]
    envelope=swelling(z)-swelling(.3)
    # Fade irregular taper near the fork to preserve the central continuation.
    envelope*=np.clip((z[-1]-z)/.10,0,1)
    trunk["radii"]*=1+envelope
    trunk["gnarly"]=True
    records={"trunk_30cm":d,"axes":[],"bends":bends,"trunk_lean_xy":lean.tolist(),"trunk_knots":knots}
    outer_mids=[]
    for b in branches[1:]:
        p=b["points"]; s=arc(p); z=p[:,2]
        central=preset=="spindle" or (preset=="chandelier" and b is branches[1])
        if central:
            mid=sample(stats[-1],rng) if preset=="spindle" else sample(stats[2],rng)*1.25
            base=.85*d if preset=="chandelier" else max(mid*1.1,.85*d)
            near=None
        else:
            near=sample(stats[1],rng); mid=sample(stats[2],rng)
            mid=min(mid,.98*near); base=near*1.06
            outer_mids.append(mid)
        at=float(np.interp(1.6,z,s))
        if near is None:
            profile(b,[0,at,s[-1]],[base,mid,(rng.uniform(.65,.9) if preset=="chandelier" else .22)*mid])
        else:
            profile(b,[0,.1,at,s[-1]],[base,near,mid,(rng.uniform(.65,.9) if preset=="chandelier" else .22)*mid])
        records["axes"].append(dict(central=bool(central),near_10cm=near,diameter_1_6m=mid))
    if preset=="chandelier":
        b=branches[1]; s=arc(b["points"]); at=float(np.interp(1.6,b["points"][:,2],s))
        mid=max(records["axes"][0]["diameter_1_6m"],1.15*max(outer_mids))
        base=.85*d; mid=min(mid,.95*base)
        tip=mid*rng.uniform(.65,.9)
        profile(b,[0,at,s[-1]],[base,mid,tip])
        records["axes"][0]["diameter_1_6m"]=mid
    if preset=="spindle":
        # Three provisional primary scaffolds; their diameters, not geometry, are measured.
        parent=branches[1]
        for j,phi in enumerate(np.linspace(0,2*np.pi,3,endpoint=False)+rng.uniform(0,2*np.pi)):
            k=np.argmin(abs(parent["points"][:,2]-(.85+.14*j)))
            o=parent["points"][k]; u=np.linspace(0,1,40)
            length=rng.uniform(.45,.7)
            p=o+np.c_[length*u*np.cos(phi),length*u*np.sin(phi),.12*u+.10*u*u]
            d0=sample(stats[j+1],rng); b=dict(points=p,role="scaffold",parent=1)
            profile(b,[0,.1,arc(p)[-1]],[1.06*d0,d0,.2*d0]); branches.append(b)
            records["axes"].append(dict(scaffold=j,near_10cm=d0))
    if full:
        from fruiting_wood import populate
        populate(branches,preset,rng,cfg.get('fruiting_wood',{}))
    return branches,records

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
