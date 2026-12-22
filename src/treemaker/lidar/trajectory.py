"""Discrete full-revolution snapshots; no intra-frame motion."""
import numpy as np
from .raycast import scan,prepare_scene
from .labels import label_scan

def straight_trajectory(start,end,speed=1.5,hz=10):
    start=np.asarray(start,dtype=float); end=np.asarray(end,dtype=float)
    if start.shape!=(3,) or end.shape!=(3,) or not np.isfinite([start,end]).all() or not np.isfinite([speed,hz]).all() or speed<=0 or hz<=0:
        raise ValueError("Invalid trajectory")
    delta=end-start; length=np.linalg.norm(delta)
    n=int(np.floor(length*hz/speed+1e-10))+1
    times=np.arange(n)/hz
    positions=start+times[:,None]*speed*delta/length if length else start[None,:]
    return times,positions

def acquire(mesh,labels,times,positions,euler_deg=(0,0,0),columns=1024,noise_std=0.,seed=42):
    if len(times)!=len(positions): raise ValueError("Pose/time mismatch")
    prepared=prepare_scene(mesh)
    for i,(t,pos) in enumerate(zip(times,positions)):
        s=label_scan(scan(mesh,pos,euler_deg=euler_deg,columns=columns,noise_std=noise_std,seed=seed+i,prepared=prepared),labels)
        s["frame_id"]=np.asarray(i)
        s["frame_time"]=np.asarray(t)
        s["timestamp"]=np.full(len(s["xyz"]),t)
        yield s
