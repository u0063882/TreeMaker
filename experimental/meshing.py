"""Continuous tapered branch surfaces with rotation-minimizing frames."""
import numpy as np
import trimesh

def unit(v):
    return v / np.linalg.norm(v)

def sweep(points, radii, sides=12):
    """One closed tube per branch; original centerline vertices are preserved."""
    p=np.asarray(points,dtype=float); r=np.asarray(radii,dtype=float)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)<2 or r.shape!=(len(p),):
        raise ValueError("Expected Nx3 points and N radii")
    if sides<3 or not np.isfinite(p).all() or not np.isfinite(r).all() or np.any(r<=0):
        raise ValueError("Invalid tube geometry")
    delta=np.diff(p,axis=0); lengths=np.linalg.norm(delta,axis=1)
    if np.any(lengths<=1e-10): raise ValueError("Duplicate centerline points")
    seg=delta/lengths[:,None]
    t=np.empty_like(p); t[0]=seg[0]; t[-1]=seg[-1]
    for i in range(1,len(p)-1):
        v=seg[i-1]+seg[i]
        if np.linalg.norm(v)<1e-8: raise ValueError("Centerline reverses direction")
        t[i]=unit(v)
    n=unit(np.cross(t[0],np.eye(3)[np.argmin(abs(t[0]))]))
    theta=np.arange(sides)*2*np.pi/sides; rings=[]
    for i in range(len(p)):
        if i:
            # Minimal rotation taking previous tangent to current tangent.
            axis=np.cross(t[i-1],t[i]); c=np.dot(t[i-1],t[i])
            if c < -1+1e-8: raise ValueError("Opposite adjacent tangents")
            n=n+np.cross(axis,n)+np.cross(axis,np.cross(axis,n))/(1+c)
            n=unit(n-np.dot(n,t[i])*t[i])
        b=np.cross(t[i],n)
        rings.append(p[i]+r[i]*(np.cos(theta)[:,None]*n+np.sin(theta)[:,None]*b))
    vertices=np.vstack([*rings,p[0],p[-1]])
    faces=[]
    for i in range(len(p)-1):
        for j in range(sides):
            a=i*sides+j; b=i*sides+(j+1)%sides; c=b+sides; d=a+sides
            faces.extend([(a,b,c),(a,c,d)])
    for j in range(sides):
        k=(j+1)%sides; last=(len(p)-1)*sides
        faces.extend([(len(p)*sides,k,j),(len(p)*sides+1,last+j,last+k)])
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    return mesh

def mesh_branches(branches,sides=12):
    parts=[]; labels=[]
    for i,b in enumerate(branches):
        m=sweep(b["points"],b["radii"],sides)
        parts.append(m); labels.extend([i]*len(m.faces))
    return trimesh.util.concatenate(parts),np.asarray(labels,dtype=np.int64)
