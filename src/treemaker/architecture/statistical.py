"""Measurement-informed coarse frameworks; no reference graph or individual records."""
from pathlib import Path
import numpy as np
import yaml
from scipy.stats import truncnorm
from scipy.interpolate import PchipInterpolator
from .growth import generate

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
        from .fruiting_wood import populate
        populate(branches,preset,rng,cfg.get('fruiting_wood',{}))
    return branches,records

