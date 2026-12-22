import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree
import trimesh

def unit(v): return v/np.linalg.norm(v)

def branch_direction(tangent, angle_deg, azimuth):
    """Direction at a specified angle to the local parent axis."""
    t=unit(tangent)
    n=unit(np.cross(t,np.eye(3)[np.argmin(abs(t))]))
    b=np.cross(t,n)
    angle=np.deg2rad(angle_deg)
    return unit(np.cos(angle)*t+np.sin(angle)*(np.cos(azimuth)*n+np.sin(azimuth)*b))

def generate(cfg, seed=42, framework_only=False):
    rng=np.random.default_rng(seed); branches=[]
    H,F,W=(cfg[k] for k in ('height','fork','wall'))
    architecture=cfg.get('architecture',{})
    envelope=architecture.get('along_half_width',1.0)
    trunk_radius=architecture.get('trunk_radius',.065)
    variation=cfg.get('variation',{})
    def factor(key):
        spread=variation.get(key,0)
        return rng.uniform(1-spread,1+spread) if spread else 1.
    H*=factor('height'); trunk_radius*=factor('radius')
    density_scale=factor('density'); length_scale=factor('length')
    targets=architecture.get('leader_targets',[[x,0] for x in cfg.get('targets',[0])])
    if not (0<F<H and W>0 and envelope>0 and trunk_radius>0 and targets):
        raise ValueError('Invalid architecture dimensions or empty leader targets')
    def add(p,r,role,parent=-1):
        branches.append(dict(points=p,radii=np.linspace(r,r*(.65 if role=='stub' else .2),len(p)),role=role,parent=parent)); return len(branches)-1
    z=np.linspace(0,F,30); add(np.c_[.01*np.sin(z*3),.008*np.sin(z*4),z],trunk_radius,'trunk'); branches[0]['radii']=np.linspace(trunk_radius,trunk_radius*.048/.065,len(z))
    framework=architecture.get('framework')
    if framework:
        for axis in framework:
            parent=axis.get('parent',0)
            b=branches[parent]; fraction=axis.get('attach',1.)
            if isinstance(fraction,(list,tuple)):
                lo,hi=fraction
                if not 0<=lo<=hi<=1: raise ValueError('Invalid attachment range')
                fraction=rng.uniform(lo,hi)
            j=int(round(fraction*(len(b['points'])-1)))
            origin=b['points'][j]
            controls=np.asarray(axis['controls'],dtype=float).copy()
            # Relative X/Y offsets in metres, Z fraction of remaining tree height.
            controls[:,2]*=(H-origin[2])*rng.uniform(.94,1.)
            controls[1:,0]+=rng.normal(0,axis.get('jitter',.025),len(controls)-1)
            controls[1:,1]+=rng.normal(0,axis.get('jitter',.025),len(controls)-1)
            t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(controls,axis=0),axis=1))]
            p=origin+PchipInterpolator(t,controls,axis=0)(np.linspace(0,t[-1],max(3,int(t[-1]/.025)+1)))
            radius=b['radii'][j]*axis.get('radius_ratio',.7)
            k=add(p,radius,axis.get('role','leader'),parent)
            arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]/t[-1]
            branches[k]['radii']=radius*np.interp(arc,[0,.15,.55,1],axis.get('taper',[1,.86,.55,.13]))
    else:
        for target, across in targets:
            o=branches[0]['points'][-1 if target==0 and across==0 else -4]; u=np.linspace(0,1,100)
            x=o[0]+PchipInterpolator([0,.18,.4,1],[0,.65*target,target,target+rng.uniform(-.04,.04)])(u)+.018*np.sin(12*u)*np.sin(np.pi*u)
            y=o[1]+PchipInterpolator([0,.18,.4,1],[0,.65*across,across,across])(u)+.025*np.sin(9*u)*np.sin(np.pi*u); z=o[2]+(H*rng.uniform(.95,1)-o[2])*u
            add(np.c_[x,y,z],trunk_radius*architecture.get('leader_radius_ratio',.51 if target or across else .60),'leader',0)
    mature=architecture.get('mature_wood',{})
    if mature:
        for b in branches:
            p=b['points']; s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
            knots=np.linspace(0,s[-1],max(3,int(s[-1]/.18)+1))
            irregular=PchipInterpolator(knots,rng.uniform(-1,1,len(knots)))(s)
            b['radii']*=1+mature.get('radius_variation',.12)*irregular
    for rule in cfg['productions']:
        if framework_only and rule['role']!='scaffold': continue
        for i,b in list(enumerate(branches)):
            if b['role'] not in rule['parents']: continue
            pts=b['points']; arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pts,axis=0),axis=1))]; n=rng.poisson(.8*arc[-1]*rule['density']*density_scale)
            spacing=rule.get('min_spacing',0)
            last_s=-np.inf
            phase=rng.uniform(0,2*np.pi) if 'angle_deg' in rule else 0.
            accepted=0
            span=rule.get('attachment_span',[.1,.9])
            if rule.get('clustered',False) and n:
                centers=rng.uniform(*span,max(1,int(np.ceil(n/rule.get('cluster_size',3)))))
                sites=np.sort(np.clip(rng.choice(centers,n)+rng.normal(0,rule.get('cluster_width',.055)/arc[-1],n),*span))*arc[-1]
            else:
                sites=(span[0]+(np.arange(n)+rng.uniform(.15,.85,n))*(span[1]-span[0])/max(n,1))*arc[-1]
            for s in sites:
                j=min(np.searchsorted(arc,s),len(pts)-1); origin=pts[j]
                lo,hi=rule.get('height_band',[0,1.1])
                if not lo<=origin[2]/H<=hi: continue
                if arc[j]-last_s<spacing: continue
                if 'angle_deg' in rule:
                    tangent=pts[min(j+1,len(pts)-1)]-pts[max(j-1,0)]
                    phi=phase+accepted*np.deg2rad(rule.get('azimuth_step_deg',137.5))+rng.normal(0,np.deg2rad(rule.get('azimuth_jitter_deg',25)))
                    d=branch_direction(tangent,rng.uniform(*rule['angle_deg']),phi)
                else:
                    phi=rng.uniform(0,2*np.pi); d=unit(np.array([np.cos(phi),np.sin(phi),rng.uniform(-.15,.65)]))
                L=rng.uniform(*rule['length'])*length_scale; L*=1-rule.get('height_taper',0)*np.clip(origin[2]/H,0,1); r=min(rng.uniform(*rule['radius']),.65*b['radii'][j]);
                if r<.0005: continue
                other=[x['points'] for k,x in enumerate(branches) if k!=i]; cloud=np.concatenate(other); index=cKDTree(cloud); p=origin.copy(); path=[p.copy()]; noise=np.zeros(3); steps=max(2,int(np.ceil(L/(.006 if rule['role'] in ('spur','stub') else .02)))); ds=L/steps
                for _ in range(steps):
                    noise=.8*noise+.2*rng.normal(size=3); dist,k=index.query(p); avoid=np.zeros(3)
                    if 1e-8<dist<.035 and np.linalg.norm(p-origin)>.025: avoid=.3*(1-dist/.035)*unit(p-cloud[k])
                    bend=rule.get('tip_uplift',0)*len(path)/steps
                    d=unit(d+np.array([0,0,bend])+rule['noise']*noise+np.array([0,-rule['plane']*p[1]/W,rule['upward']])+avoid); q=p+ds*d
                    if abs(q[1])>W or abs(q[0])>envelope or q[2]<.15 or q[2]>H+.1: break
                    path.append(q.copy()); p=q
                if len(path)>=3:
                    k=add(np.array(path),r,rule['role'],i)
                    if 'tip_radius_ratio' in rule:
                        branches[k]['radii']=r*np.linspace(1,rule['tip_radius_ratio'],len(path))
                    if mature and rule['role'] in ('scaffold','lateral','spur'):
                        width=mature.get('swelling_width',.035)
                        b['radii']*=1+mature.get('swelling_strength',.18)*np.exp(-.5*((arc-arc[j])/width)**2)*min(1,r/b['radii'][j])
                    last_s=arc[j]; accepted+=1
    return branches

def mesh_branches_legacy(branches):
    meshes=[]; labels=[]
    for i,b in enumerate(branches):
        p,r=b['points'],b['radii'];
        for j in range(len(p)-1):
            m=trimesh.creation.cylinder(radius=float((r[j]+r[j+1])/2),segment=p[j:j+2],sections=8); meshes.append(m); labels.extend([i]*len(m.faces))
    return trimesh.util.concatenate(meshes),np.array(labels)

from ..geometry.meshing import mesh_branches
