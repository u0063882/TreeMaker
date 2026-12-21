from importlib.resources import files
import numpy as np
import yaml
from scipy.interpolate import PchipInterpolator
from .model import Tree
from .branch import grow_line, taper, unit

def generate_tree(system="chandelier", seed=42, height=None):
    if system != "chandelier":
        raise NotImplementedError("Only chandelier is implemented in v0.1")
    rng = np.random.default_rng(seed)
    cfg = yaml.safe_load(files("treemaker").joinpath("presets/chandelier.yaml").read_text())
    p = {k: float(rng.uniform(*v)) if isinstance(v, list) else v for k,v in cfg.items()}
    if height is not None:
        if not np.isfinite(height) or not 2.0 <= height <= 5.0:
            raise ValueError("height must be between 2 and 5 metres")
        p["height"] = float(height)
    tree = Tree(seed, p)
    H, F = p["height"], p["fork_height"]
    wall = p["half_wall_width"]
    z = np.linspace(0,F, max(3,int(F/.03)))
    trunk_points = np.column_stack((.012*np.sin(z/F*2), .008*np.sin(z/F*3), z))
    trunk = tree.add(None, 0., "trunk", trunk_points,
                     taper(trunk_points,p["trunk_diameter"]/2,.75),0)
    leaders = []
    for side in (-1,0,1):
        s = trunk.length * (rng.uniform(.83,.96) if side else 1.)
        origin, _, radius = trunk.at(s)
        top = H if side == 0 else H*rng.uniform(.94,1.)
        z = np.linspace(origin[2],top, max(4,int((top-origin[2])/.025)))
        u = (z-z[0])/(z[-1]-z[0])
        offset = side*p["leader_offset"]*rng.uniform(.9,1.1)
        x = origin[0]+PchipInterpolator([0,.18,.4,1],[0,offset*.65,offset,offset+rng.uniform(-.06,.06)])(u)
        x += .015*np.sin(u*10)*np.sin(np.pi*u)
        y = origin[1]+rng.uniform(-.035,.035)*np.sin(u*8)
        pts = np.column_stack((x,y,z))
        leaders.append(tree.add(trunk,s,"leader",pts,taper(pts,radius*(.65 if side else .85),.12),0))

    def attachments(parent, density, start=.1, stop=.92):
        lo, hi = parent.length*start, parent.length*stop
        n = int(rng.poisson(max(0,(hi-lo)*density)))
        if not n:
            return []
        return lo+(np.arange(n)+rng.uniform(.15,.85,n))*(hi-lo)/n

    def child(parent,s,role,length,diameter,wood="mature",end="natural",angle=None):
        origin,t,r = parent.at(s)
        ref = np.array([0.,0.,1.]) if abs(t[2])<.9 else np.array([1.,0.,0.])
        a = unit(np.cross(t,ref))
        b = np.cross(t,a)
        phi = rng.uniform(0,2*np.pi)
        theta = np.deg2rad(rng.uniform(40,85) if angle is None else angle)
        d = np.cos(theta)*t + np.sin(theta)*(np.cos(phi)*a+np.sin(phi)*b)
        if role == "lateral":
            d[1] *= .35
            d = unit(d)
        base = min(diameter/2,.65*r)
        if base < .00065:
            return None
        pts = grow_line(origin,d,length,.006 if role=="spur" else .025,rng,
                        curvature=.25 if role=="spur" else .14, upward=.025,
                        half_width=wall)
        # Truncate at first substantial envelope excursion.
        outside = np.flatnonzero((abs(pts[:,1])>wall+.08)|(abs(pts[:,0])>.85)|(pts[:,2]>H+.12)|(pts[:,2]<.15))
        if len(outside):
            pts = pts[:outside[0]]
            end = "pruned"
        if len(pts)<3:
            return None
        return tree.add(parent,s,role,pts,taper(pts,base,.65 if end=="pruned" else .22),
                        parent.order+1,wood,end)

    laterals = []
    for leader in leaders:
        for s in attachments(leader,p["lateral_density"]):
            h = leader.at(s)[0][2]/H
            length = rng.uniform(.15,.55)*(1-.55*h)
            b = child(leader,s,"lateral",length,rng.uniform(.01,.035))
            if b is not None:
                laterals.append(b)
    secondary = []
    for parent in laterals:
        for s in attachments(parent,p["secondary_density"]):
            b = child(parent,s,"lateral",rng.uniform(.05,.20),rng.uniform(.004,.012))
            if b is not None:
                secondary.append(b)
    for parent in leaders+laterals+secondary:
        for s in attachments(parent,p["spur_density"]):
            young = rng.random()<.35
            b = child(parent,s,"spur",rng.uniform(.01,.05) if young else rng.uniform(.025,.10),
                      rng.uniform(.002,.006) if young else rng.uniform(.004,.012),
                      "one_year" if young else "mature")
            if b is not None and not young and rng.random()<p["spur_complex_probability"]:
                for _ in range(int(rng.integers(1,4))):
                    child(b,b.length*rng.uniform(.35,.85),"spur",rng.uniform(.015,.045),
                          rng.uniform(.002,.005),"one_year")
        for s in attachments(parent,p["stub_density"]):
            child(parent,s,"lateral",rng.uniform(.025,.06),rng.uniform(.005,.02),end="pruned")
        for s in attachments(parent,p["shoot_density"]):
            child(parent,s,"shoot",rng.uniform(.10,.35),rng.uniform(.003,.009),"one_year",angle=35)
    return tree
