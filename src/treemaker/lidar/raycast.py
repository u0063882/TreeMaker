"""Idealized first-hit OS0 geometry; mesh coordinates and pose in metres."""
import numpy as np
from scipy.spatial.transform import Rotation
from numba import njit, prange
from .ouster import beam_geometry

# Median-split bounding volume hierarchy; portable fallback without Embree/rtree.
def build_bvh(tri):
    lo=tri.min(axis=1); hi=tri.max(axis=1); center=(lo+hi)/2; nodes=[]; order=[]
    def build(ids):
        k=len(nodes); nodes.append(None); a=lo[ids].min(axis=0); b=hi[ids].max(axis=0)
        if len(ids)<=8:
            start=len(order); order.extend(ids); nodes[k]=(a,b,-1,-1,start,len(ids))
        else:
            axis=np.argmax(np.ptp(center[ids],axis=0)); ids=ids[np.argsort(center[ids,axis])]; mid=len(ids)//2; l=build(ids[:mid]); r=build(ids[mid:]); nodes[k]=(a,b,l,r,0,0)
        return k
    build(np.arange(len(tri))); return np.array([n[0] for n in nodes]),np.array([n[1] for n in nodes]),np.array([n[2:] for n in nodes]),np.array(order)

@njit(parallel=True)
def cast(origins, dirs, tri, lo,hi,nodes,order,maxrange):
    ranges=np.full(len(dirs),np.inf); faces=np.full(len(dirs),-1,np.int64);  
    for i in prange(len(dirs)):
        origin=origins[i]
        stack=np.empty(128,np.int64)
        d=np.ascontiguousarray(dirs[i]); best=maxrange; top=1; stack[0]=0
        while top:
            top-=1; k=stack[top]; near=0.; far=best
            for a in range(3):
                if abs(d[a])<1e-12:
                    if origin[a]<lo[k,a] or origin[a]>hi[k,a]: far=-1.; break
                else:
                    t1=(lo[k,a]-origin[a])/d[a]; t2=(hi[k,a]-origin[a])/d[a]; near=max(near,min(t1,t2)); far=min(far,max(t1,t2))
            if far<near: continue
            l,r,start,count=nodes[k]
            if l>=0:
                stack[top]=l; stack[top+1]=r; top+=2; continue
            for j in range(start,start+count):
                f=order[j]; v=tri[f,0]; e1=tri[f,1]-v; e2=tri[f,2]-v; h=np.cross(d,e2); det=np.dot(e1,h)
                if abs(det)<1e-12: continue
                s=origin-v; u=np.dot(s,h)/det
                if u<0 or u>1: continue
                q=np.cross(s,e1); w=np.dot(d,q)/det
                if w<0 or u+w>1: continue
                t=np.dot(e2,q)/det
                if 1e-8<t<best: best=t; faces[i]=f
        if faces[i]>=0: ranges[i]=best
    return ranges,faces

def prepare_scene(mesh, backend='numba'):
    if backend == 'embree':
        from embreex import rtcore_scene, mesh_construction
        scene = rtcore_scene.EmbreeScene()
        geometry = mesh_construction.TriangleMesh(scene, np.ascontiguousarray(mesh.vertices, dtype=np.float32), np.ascontiguousarray(mesh.faces, dtype=np.int32))
        scene.run(np.zeros((1,3), dtype=np.float32), np.array([[1,0,0]], dtype=np.float32))
        return ('embree', scene, geometry)
    if backend != 'numba': raise ValueError('unknown backend')
    tri=np.asarray(mesh.triangles,dtype=float)
    return tri,build_bvh(tri)

def cast_prepared(prepared, origin, dirs, maxrange):
    if isinstance(prepared[0], str):
        _, scene, geometry = prepared
        origins = np.ascontiguousarray(np.broadcast_to(origin, dirs.shape), dtype=np.float32)
        directions = np.ascontiguousarray(dirs, dtype=np.float32)
        hit = scene.run(origins, directions, output=1)
        faces = np.asarray(hit["primID"], dtype=np.int64)
        ranges = np.asarray(hit["tfar"], dtype=float)
        valid = (faces >= 0) & (ranges > 1e-8) & (ranges < maxrange)
        return np.where(valid, ranges, np.inf), np.where(valid, faces, -1)
    tri,bvh=prepared
    return cast(np.ascontiguousarray(np.broadcast_to(origin, dirs.shape)),dirs,tri,*bvh,maxrange)

def scan(mesh, position, euler_deg=(0,0,0), columns=1024, elevations=None, azimuth_offsets=None, min_range=.3,max_range=50.,noise_std=0.,seed=0,prepared=None,column_window=None,calibration=None):
    active=np.arange(columns)
    if column_window is not None:
        a,b=column_window
        active=active[((active>=a)&(active<=b)) if a<=b else ((active>=a)|(active<=b))]
    if calibration is None:
        el=np.deg2rad(np.linspace(45,-45,128) if elevations is None else elevations)
        offsets=np.deg2rad(np.zeros(len(el)) if azimuth_offsets is None else azimuth_offsets)
        az=active*2*np.pi/columns+offsets[:,None]
        ce=np.cos(el)[:,None]
        local=np.stack([ce*np.cos(az),ce*np.sin(az),np.broadcast_to(np.sin(el)[:,None],az.shape)],axis=-1).reshape(-1,3)
        optical=np.zeros_like(local)
        offset=0.
        rings=len(el)
    else:
        if elevations is not None or azimuth_offsets is not None:
            raise ValueError("calibration replaces explicit beam angles")
        optical,local,offset=beam_geometry(calibration,columns,active)
        rings=len(calibration.get("beam_intrinsics",calibration)["beam_altitude_angles"])
    rotation=Rotation.from_euler('xyz',euler_deg,degrees=True)
    dirs=rotation.apply(local)
    origin=np.asarray(position,dtype=float)
    origins=origin+rotation.apply(optical)
    prepared=prepare_scene(mesh) if prepared is None else prepared
    distances,faces=cast_prepared(prepared,origins,dirs,max_range-offset)
    ranges=distances+offset
    valid=(faces>=0)&(ranges>=min_range)
    measured=ranges[valid]+np.random.default_rng(seed).normal(0,noise_std,valid.sum())
    measured=np.clip(measured,min_range,max_range)
    idx=np.flatnonzero(valid)
    ring=idx//len(active)
    column=active[idx%len(active)]
    image=np.full(rings*columns,np.nan)
    image[ring*columns+column]=measured
    xyz_sensor=optical[idx]+local[idx]*(measured-offset)[:,None]
    return dict(xyz=origin+rotation.apply(xyz_sensor),xyz_sensor=xyz_sensor,range=measured,true_range=ranges[idx],face_id=faces[idx],ring=ring,column=column,range_image=image.reshape(rings,columns),position=origin,euler_deg=np.asarray(euler_deg))
