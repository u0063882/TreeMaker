"""Uncalibrated diffuse optical response at nominal 865 nm."""
import numpy as np

# Engineering placeholders, not measured spectral reflectance.
REFLECTANCE = {
    "trunk": .30, "leader": .30, "scaffold": .30,
    "basal_stub": .30, "fruiting_branch": .35, "secondary": .35,
    "spur": .35, "shoot": .45, "bamboo": .45,
    "post": .35, "wire": .20, "ground": .25, "grass": .55,
}


def sample_signal(ranges, faces, rays, normals, reflectance):
    """Relative diffuse signal per intercepted sample, before energy weighting."""
    out=np.zeros_like(ranges,dtype=float)
    valid=(faces>=0)&np.isfinite(ranges)&(ranges>0)
    ids=faces[valid]
    cosine=np.abs(np.sum(rays[valid]*normals[ids],axis=1))
    out[valid]=reflectance[ids]*np.clip(cosine,0,1)/ranges[valid]**2
    return out


def detect(ranges, faces, signals, *, seed=42, frame=0,
           threshold=.001, cluster_width=.05, min_fraction=.1):
    """Sample candidate range then accept according to summed cluster signal.

    Threshold is a relative signal scale giving 50% detection probability.
    This is not a calibrated Ouster receiver or reflectivity model.
    """
    if not np.isfinite(threshold) or threshold<=0 or cluster_width<=0 or not 0<=min_fraction<=1:
        raise ValueError("invalid detection settings")
    rng=np.random.default_rng(np.random.SeedSequence([seed,frame]))
    n,k=ranges.shape
    rows=np.arange(n)
    chosen=rng.integers(k,size=n)
    r=ranges[rows,chosen]
    f=faces[rows,chosen]
    delta=np.full_like(ranges,np.inf)
    np.subtract(ranges,r[:,None],out=delta,where=np.isfinite(ranges)&np.isfinite(r[:,None]))
    group=(np.abs(delta)<=cluster_width)&(faces>=0)
    fraction=group.sum(axis=1)/k
    strength=np.sum(np.where(group,signals,0),axis=1)/k
    probability=strength/(strength+threshold)
    valid=(f>=0)&np.isfinite(r)&(fraction>=min_fraction)&(rng.random(n)<probability)
    return np.where(valid,r,np.inf),np.where(valid,f,-1),fraction,strength,probability
