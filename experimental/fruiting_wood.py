"""Procedural mature fruiting wood; dimensions are provisional morphology priors."""
import numpy as np
from growth import branch_direction, unit

def populate(branches,preset,rng,options=None):
    cfg=dict(basal_stub_probability=.75,basal_stub_length=[.10,.35],
             basal_stub_radius_ratio=[.22,.43],density=7.,
             length_weights=[.70,.25,.05],
             length_ranges=[[.02,.10],[.10,.25],[.25,.60]],
             renewal_probability=.35)
    cfg.update(options or {})
    def add(parent,j,role,length,radius,angle,phi,tip_ratio,curve=.15):
        b=branches[parent]; p=b["points"]; origin=p[j]
        tangent=p[min(j+1,len(p)-1)]-p[max(0,j-1)]
        direction=branch_direction(tangent,angle,phi)
        radius=min(radius,.7*b["radii"][j])
        n=max(3,int(np.ceil(length/.012))+1)
        path=[origin.copy()]; noise=np.zeros(3)
        for k in range(1,n):
            noise=.65*noise+.35*rng.normal(size=3)
            direction=unit(direction+curve*noise+np.array([0,0,.025]))
            q=path[-1]+direction*length/(n-1)
            if q[2]<.08: break
            path.append(q)
        if len(path)<3: return None
        u=np.linspace(0,1,len(path))
        radii=radius*(1-(1-tip_ratio)*u)*(1+.08*np.sin(2*np.pi*u)*rng.uniform(-1,1))
        branches.append(dict(points=np.array(path),radii=radii,role=role,parent=parent))
        return len(branches)-1

    permanent=[i for i,b in enumerate(branches) if b["role"] in ("leader","scaffold")]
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
        n=rng.poisson(cfg["density"]*s[-1]*.85)
        sites=np.sort(rng.uniform(.10,.98,n))
        phase=rng.uniform(0,2*np.pi); last=-1.
        for k,f in enumerate(sites):
            if f*s[-1]-last<.035: continue
            j=min(len(p)-2,int(np.searchsorted(s,f*s[-1])))
            group=rng.choice(3,p=cfg["length_weights"])
            length=rng.uniform(*cfg["length_ranges"][group])
            radius=rng.uniform(.003,.009) if group==0 else rng.uniform(.006,.015)
            child=add(i,j,"fruiting_branch",length,radius,rng.uniform(55,105),
                      phase+k*2.39996+rng.normal(0,.35),rng.uniform(.35,.75))
            if child is None: continue
            last=f*s[-1]
            q=branches[child]["points"]
            for _ in range(rng.poisson(1.0+length*9)):
                jj=int(rng.integers(1,len(q)))
                add(child,jj,"spur",rng.uniform(.015,.075),rng.uniform(.0015,.004),
                    rng.uniform(40,105),rng.uniform(0,2*np.pi),.45,.25)
        if rng.random()<cfg["renewal_probability"]:
            for _ in range(int(rng.integers(1,4))):
                j=int(rng.integers(max(1,int(.82*len(p))),len(p)))
                add(i,j,"shoot",rng.uniform(.15,.55),rng.uniform(.002,.0045),
                    rng.uniform(15,55),rng.uniform(0,2*np.pi),.15,.10)
    return branches
