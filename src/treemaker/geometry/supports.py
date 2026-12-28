"""Independent support geometry, in metres; no tree fitting."""
import numpy as np
import trimesh

def rod(start,end,radius):
    p=np.asarray([start,end],dtype=float)
    if not np.isfinite(p).all() or not np.isfinite(radius) or radius<=0 or np.linalg.norm(p[1]-p[0])<=0:
        raise ValueError("Invalid support rod")
    return trimesh.creation.cylinder(radius=radius,segment=p,sections=12)

def tied_pole(pole,leaders,gap=.004,above=1.1):
    """Straight pole beside the nearest leader, which is tied to it above a height.

    The pole keeps its configured heights and side of the row (sign of start Y).
    """
    start,end=(np.asarray(pole[k],dtype=float) for k in ("start","end"))
    leader=min(leaders,key=lambda b:np.linalg.norm(b["points"][-1,:2]-end[:2]))
    p,r=leader["points"],leader["radii"]
    k=p[:,2]>=min(above,np.sort(p[:,2])[-5])
    side=np.sign(start[1]) or 1.
    offset=side*(np.median(r[k])+pole.get("radius",.012)+gap)
    fit=np.polyfit(p[k,2],p[k,:2],1)
    for q in (start,end): q[:2]=fit[0]*q[2]+fit[1]+[0,offset]
    return start,end

def tree_supports(cfg,origin,rng=None,leaders=()):
    """Per-tree poles; an optional generator scatters pole feet along the row.

    Poles marked tied follow the given leaders instead of fixed positions.
    """
    origin=np.asarray(origin)
    for pole in cfg.get("bamboo",[]):
        start,end=(np.asarray(pole[k],dtype=float) for k in ("start","end"))
        if pole.get("tied") and len(leaders): start,end=tied_pole(pole,leaders)
        jitter=pole.get("foot_jitter",0)
        if rng is not None and jitter: start=start+[rng.uniform(-jitter,jitter),0,0]
        yield rod(origin+start,origin+end,pole.get("radius",.012)), pole.get("role","bamboo")

def post_profiles(cfg):
    """Post axes as ((y,z) foot, (y,z) top); explicit leaning posts or vertical offsets."""
    if "posts" in cfg: return cfg["posts"]
    return [((offset,0),(offset,cfg.get("post_height",3.3))) for offset in cfg.get("post_offsets",[0])]

def row_supports(cfg,y,half_length):
    margin=cfg.get("end_margin",.5)
    x=half_length+margin
    for (y0,z0),(y1,z1) in post_profiles(cfg):
        for px in [-x,x]:
            yield rod([px,y+y0,z0],[px,y+y1,z1],cfg.get("post_radius",.045)), "post"
    for wire in cfg.get("wires",[]):
        offset=wire.get("y",0); z=wire["z"]
        yield rod([-x,y+offset,z],[x,y+offset,z],wire.get("radius",.002)), "wire"
