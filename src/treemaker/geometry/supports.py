"""Independent support geometry, in metres; no tree fitting."""
import numpy as np
import trimesh

def rod(start,end,radius):
    p=np.asarray([start,end],dtype=float)
    if not np.isfinite(p).all() or not np.isfinite(radius) or radius<=0 or np.linalg.norm(p[1]-p[0])<=0:
        raise ValueError("Invalid support rod")
    return trimesh.creation.cylinder(radius=radius,segment=p,sections=12)

def tree_supports(cfg,origin):
    origin=np.asarray(origin)
    for pole in cfg.get("bamboo",[]):
        yield rod(origin+pole["start"],origin+pole["end"],pole.get("radius",.012)), "bamboo"

def row_supports(cfg,y,half_length):
    margin=cfg.get("end_margin",.5)
    x=half_length+margin
    for offset in cfg.get("post_offsets",[0]):
        for px in [-x,x]:
            yield rod([px,y+offset,0],[px,y+offset,cfg.get("post_height",3.3)],cfg.get("post_radius",.045)), "post"
    for wire in cfg.get("wires",[]):
        offset=wire.get("y",0); z=wire["z"]
        yield rod([-x,y+offset,z],[x,y+offset,z],wire.get("radius",.002)), "wire"
