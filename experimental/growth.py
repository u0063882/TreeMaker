import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree
import trimesh

def unit(v): return v/np.linalg.norm(v)

def generate(cfg, seed=42):
    rng=np.random.default_rng(seed); branches=[]
    H,F,W=(cfg[k] for k in ('height','fork','wall'))
    architecture=cfg.get('architecture',{})
    envelope=architecture.get('along_half_width',1.0)
    trunk_radius=architecture.get('trunk_radius',.065)
    targets=architecture.get('leader_targets',[[x,0] for x in cfg.get('targets',[0])])
    if not (0<F<H and W>0 and envelope>0 and trunk_radius>0 and targets):
        raise ValueError('Invalid architecture dimensions or empty leader targets')
    def add(p,r,role,parent=-1):
        branches.append(dict(points=p,radii=np.linspace(r,r*(.65 if role=='stub' else .2),len(p)),role=role,parent=parent)); return len(branches)-1
    z=np.linspace(0,F,30); add(np.c_[.01*np.sin(z*3),.008*np.sin(z*4),z],trunk_radius,'trunk'); branches[0]['radii']=np.linspace(trunk_radius,trunk_radius*.048/.065,len(z))
    for target, across in targets:
        o=branches[0]['points'][-1 if target==0 and across==0 else -4]; u=np.linspace(0,1,100)
        x=o[0]+PchipInterpolator([0,.18,.4,1],[0,.65*target,target,target+rng.uniform(-.04,.04)])(u)+.018*np.sin(12*u)*np.sin(np.pi*u)
        y=o[1]+PchipInterpolator([0,.18,.4,1],[0,.65*across,across,across])(u)+.025*np.sin(9*u)*np.sin(np.pi*u); z=o[2]+(H*rng.uniform(.95,1)-o[2])*u
        add(np.c_[x,y,z],trunk_radius*architecture.get('leader_radius_ratio',.51 if target or across else .60),'leader',0)
    for rule in cfg['productions']:
        for i,b in list(enumerate(branches)):
            if b['role'] not in rule['parents']: continue
            pts=b['points']; arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pts,axis=0),axis=1))]; n=rng.poisson(.8*arc[-1]*rule['density'])
            for s in (.1+(np.arange(n)+rng.uniform(.15,.85,n))*.8/max(n,1))*arc[-1]:
                j=min(np.searchsorted(arc,s),len(pts)-1); origin=pts[j]; phi=rng.uniform(0,2*np.pi); d=unit(np.array([np.cos(phi),np.sin(phi),rng.uniform(-.15,.65)])); L=rng.uniform(*rule['length']); L*=1-rule.get('height_taper',0)*np.clip(origin[2]/H,0,1); r=min(rng.uniform(*rule['radius']),.65*b['radii'][j]);
                if r<.0005: continue
                other=[x['points'] for k,x in enumerate(branches) if k!=i]; cloud=np.concatenate(other); index=cKDTree(cloud); p=origin.copy(); path=[p.copy()]; noise=np.zeros(3); steps=max(2,int(np.ceil(L/(.006 if rule['role'] in ('spur','stub') else .02)))); ds=L/steps
                for _ in range(steps):
                    noise=.8*noise+.2*rng.normal(size=3); dist,k=index.query(p); avoid=np.zeros(3)
                    if 1e-8<dist<.035 and np.linalg.norm(p-origin)>.025: avoid=.3*(1-dist/.035)*unit(p-cloud[k])
                    d=unit(d+rule['noise']*noise+np.array([0,-rule['plane']*p[1]/W,rule['upward']])+avoid); q=p+ds*d
                    if abs(q[1])>W or abs(q[0])>envelope or q[2]<.15 or q[2]>H+.1: break
                    path.append(q.copy()); p=q
                if len(path)>=3: add(np.array(path),r,rule['role'],i)
    return branches

def mesh_branches_legacy(branches):
    meshes=[]; labels=[]
    for i,b in enumerate(branches):
        p,r=b['points'],b['radii'];
        for j in range(len(p)-1):
            m=trimesh.creation.cylinder(radius=float((r[j]+r[j+1])/2),segment=p[j:j+2],sections=8); meshes.append(m); labels.extend([i]*len(m.faces))
    return trimesh.util.concatenate(meshes),np.array(labels)

from meshing import mesh_branches
