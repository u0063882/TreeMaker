"""Procedural mature fruiting wood; dimensions are provisional morphology priors."""
import numpy as np
from .growth import branch_direction, unit

def add_knuckles(branches,cfg,add,rng):
    """Swollen pruning knuckles with tufts of short twigs along permanent axes."""
    for i,b in enumerate(list(branches)):
        if b["role"] not in cfg["roles"]: continue
        p=b["points"]; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        # Refine nodes so that narrow swellings are represented in the mesh.
        fine=np.unique(np.r_[s,np.linspace(0,s[-1],int(np.ceil(s[-1]/.012))+1)])
        fine=fine[np.r_[True,np.diff(fine)>1e-6]]
        p=np.column_stack([np.interp(fine,s,p[:,k]) for k in range(3)])
        base=np.interp(fine,s,b["radii"]); factor=np.ones(len(fine)); sites=[]
        at=cfg["start"]+rng.uniform(0,cfg["spacing"][1])
        while at<s[-1]-.03:
            crowded=s[-1]-at<cfg.get("head_zone",0)
            sites.append((at,rng.uniform(*cfg["swelling"]))); at+=rng.uniform(*cfg["spacing"])*(.5 if crowded else 1)
        if cfg.get("head"): sites.append((s[-1]-.03,cfg["swelling"][1]*rng.uniform(1.,1.6)))
        for at,size in sites:
            j=int(np.argmin(abs(fine-at)))
            # Keep the measured diameter at 1.6 m height undisturbed.
            if abs(p[j,2]-1.6)<.12: size=0.
            factor=np.maximum(factor,1+size*np.exp(-.5*((fine-at)/rng.uniform(*cfg["width"]))**2))
        b["points"],b["radii"]=p,base*factor
        for at,_ in sites:
            j=min(len(p)-2,int(np.argmin(abs(fine-at))))
            phi=rng.uniform(0,2*np.pi)
            count=int(rng.integers(cfg["twigs"][0],cfg["twigs"][1]+1))
            if s[-1]-at<cfg.get("head_zone",0): count*=2
            for k in range(count):
                jj=int(np.clip(j+rng.integers(-1,2),1,len(p)-2))
                add(i,jj,"spur",rng.uniform(*cfg["twig_length"])+b["radii"][jj],
                    rng.uniform(*cfg.get("twig_radius",(.003,.007))),rng.uniform(45,95),phi+k*2.39996+rng.normal(0,.4),rng.uniform(.5,.8),.22)

        if cfg.get("crown"):
            # Upright forked young wood left above the last heading cut.
            phi=rng.uniform(0,2*np.pi); n=int(rng.integers(cfg["crown"][0],cfg["crown"][1]+1))
            for k in range(n):
                child=add(i,len(p)-1 if k==0 else int(rng.integers(max(1,len(p)-14),len(p)-1)),"fruiting_branch",
                    rng.uniform(*cfg["crown_length"]),rng.uniform(.007,.012),
                    rng.uniform(5,25) if k==0 else rng.uniform(25,60),phi+2*np.pi*k/n,rng.uniform(.35,.6),.16,.05)
                if child is None: continue
                q=branches[child]["points"]
                for jj in range(4,len(q)-1,int(rng.integers(4,7))):
                    add(child,jj,"spur",rng.uniform(.015,.05),rng.uniform(.002,.004),rng.uniform(45,90),rng.uniform(0,2*np.pi),.7,.12)

def populate(branches,preset,rng,options=None):
    cfg=dict(basal_stub_probability=.75,basal_stub_length=[.10,.35],
             basal_stub_radius_ratio=[.22,.43],density=18.,secondary_density=15.,spurlet_probability=.45,
             length_weights=[.35,.43,.22],
             length_ranges=[[.035,.12],[.12,.30],[.30,.70]],
             renewal_probability=.45,shoot_length=[.15,.55],
             carrier_density=None,carrier_length_scale=1.,height_taper=0.,knuckles=None,role_density={},shoot_uplift=.025)
    cfg.update(options or {})
    def add(parent,j,role,length,radius,angle,phi,tip_ratio,curve=.15,uplift=.025):
        b=branches[parent]; p=b["points"]; origin=p[j]
        tangent=p[min(j+1,len(p)-1)]-p[max(0,j-1)]
        direction=branch_direction(tangent,angle,phi)
        radius=min(radius,.7*b["radii"][j])
        n=max(3,int(np.ceil(length/.012))+1)
        path=[origin.copy()]; noise=np.zeros(3)
        for k in range(1,n):
            noise=.65*noise+.35*rng.normal(size=3)
            direction=unit(direction+curve*noise+np.array([0,0,uplift]))
            q=path[-1]+direction*length/(n-1)
            if q[2]<.08: break
            path.append(q)
        if len(path)<3: return None
        u=np.linspace(0,1,len(path))
        radii=radius*(1-(1-tip_ratio)*u)*(1+.08*np.sin(2*np.pi*u)*rng.uniform(-1,1))
        branches.append(dict(points=np.array(path),radii=radii,role=role,parent=parent))
        return len(branches)-1

    # Carriers are long renewable laterals that bear their own fruiting wood.
    permanent=[i for i,b in enumerate(branches) if b["role"] in ("leader","scaffold") or b.get("carrier")]
    top=max(b["points"][:,2].max() for b in branches)
    if cfg["knuckles"]: add_knuckles(branches,cfg["knuckles"],add,rng)
    if preset=="chandelier" and rng.random()<cfg["basal_stub_probability"]:
        # Select a basal arm by its local inclination, not the trunk.
        candidates=[]
        for i in permanent:
            b=branches[i]; p=b["points"]
            if b["role"]!="leader": continue
            s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
            for j in range(1,len(p)-1):
                if not .06<=s[j]<=.65: continue
                t=unit(p[j+1]-p[j-1])
                if abs(t[2])<=.65:
                    candidates.append((i,j))
        if candidates:
            # Choose arm uniformly first, then a point on its basal section.
            i=int(rng.choice(sorted(set(i for i,j in candidates))))
            j=int(rng.choice([j for k,j in candidates if k==i]))
            b=branches[i]
            add(i,j,"basal_stub",rng.uniform(*cfg["basal_stub_length"]),
                b["radii"][j]*rng.uniform(*cfg["basal_stub_radius_ratio"]),
                rng.uniform(55,105),rng.uniform(0,2*np.pi),rng.uniform(.55,.85),.08)
    for i in permanent:
        b=branches[i]; p=b["points"]
        s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        carrier=b.get("carrier",False)
        density=cfg["role_density"].get(b["role"],cfg["density"])
        if carrier and cfg["carrier_density"] is not None: density=cfg["carrier_density"]
        n=rng.poisson(density*s[-1]*.85)
        centers=rng.uniform(.10,.96,max(1,int(np.ceil(n/3))))
        sites=np.sort(np.clip(np.r_[rng.uniform(.10,.98,n//2),rng.choice(centers,n-n//2)+rng.normal(0,.045,n-n//2)],.10,.98))
        phase=rng.uniform(0,2*np.pi); last=-1.
        for k,f in enumerate(sites):
            if f*s[-1]-last<.025: continue
            j=min(len(p)-2,int(np.searchsorted(s,f*s[-1])))
            group=rng.choice(3,p=cfg["length_weights"])
            length=rng.uniform(*cfg["length_ranges"][group])
            if cfg["height_taper"]: length*=1-cfg["height_taper"]*np.clip((p[j,2]-1)/(top-1),0,1)
            if carrier: length*=cfg["carrier_length_scale"]
            radius=rng.uniform(.004,.010) if group==0 else rng.uniform(.008,.018)
            child=add(i,j,"fruiting_branch",length,radius,rng.uniform(55,105),
                      phase+k*2.39996+rng.normal(0,.35),rng.uniform(.35,.75))
            if child is None: continue
            last=f*s[-1]
            q=branches[child]["points"]
            count=max(1,int(rng.poisson(cfg["secondary_density"]*length)))
            for jj in rng.choice(np.arange(1,len(q)),size=min(count,len(q)-1),replace=False):
                secondary=add(child,int(jj),"secondary",rng.uniform(.035,.16) if group else rng.uniform(.02,.07),
                    rng.uniform(.0025,.006),rng.uniform(40,100),rng.uniform(0,2*np.pi),.5,.18)
                if secondary is not None:
                    qq=branches[secondary]["points"]
                    for _ in range(1+int(rng.random()<cfg["spurlet_probability"])):
                        jjj=int(rng.integers(1,len(qq)))
                        add(secondary,jjj,"spur",rng.uniform(.015,.055),rng.uniform(.0015,.0035),
                            rng.uniform(45,105),rng.uniform(0,2*np.pi),.55,.18)
            if rng.random()<.65:
                add(child,len(q)-1,"spur",rng.uniform(.015,.055),rng.uniform(.002,.004),
                    rng.uniform(30,85),rng.uniform(0,2*np.pi),.65,.12)
        if not carrier and rng.random()<cfg["renewal_probability"]:
            for _ in range(int(rng.integers(1,4))):
                j=int(rng.integers(max(1,int(.82*len(p))),len(p)))
                add(i,j,"shoot",rng.uniform(*cfg["shoot_length"]),rng.uniform(.002,.0045),
                    rng.uniform(15,55),rng.uniform(0,2*np.pi),.15,.10,cfg["shoot_uplift"])
    return branches
