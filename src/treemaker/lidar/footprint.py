"""Approximate finite Gaussian angular footprint, not a waveform simulator."""
import numpy as np
from .raycast import cast_prepared

# Smallest beam share that counts as a target. The strongest value was tuned on
# stationary winter scans of one field (docs/orchard_background.md), not measured.
MIN_FRACTION = {"random": .1, "strongest": .03}

# Surfaces closer than this in one beam blend into one point between them, less
# so the further apart; from edges in seven stationary winter scans (docs/slam.md).
MEASURED_MERGE_DEPTH = .9


def sample_hits(prepared, origins, directions, *, divergence_deg=.35,
                samples=16, max_range=50., seed=42, normals=None, reflectance=None):
    """Trace equal-energy Monte Carlo samples of a Gaussian angular beam.

    Divergence is full-width at half maximum. Initial beam diameter,
    material response and receiver optics are not modeled.
    """
    origins=np.asarray(origins,dtype=float)
    d=np.asarray(directions,dtype=float)
    if d.ndim!=2 or d.shape[1]!=3 or origins.shape!=d.shape:
        raise ValueError("expected matching Nx3 arrays")
    if samples<1 or not np.isfinite(divergence_deg) or divergence_deg<0:
        raise ValueError("invalid footprint parameters")
    if not np.allclose(np.linalg.norm(d,axis=1),1):
        raise ValueError("directions must be unit vectors")
    axis=np.zeros_like(d)
    axis[:,2]=1
    axis[np.abs(d[:,2])>.9]=[1,0,0]
    u=np.cross(d,axis)
    u/=np.linalg.norm(u,axis=1)[:,None]
    v=np.cross(d,u)
    sigma=np.deg2rad(divergence_deg)/np.sqrt(8*np.log(2))
    rng=np.random.default_rng(seed)
    ranges=np.empty((len(d),samples))
    faces=np.empty((len(d),samples),dtype=np.int64)
    optical=normals is not None and reflectance is not None
    if (normals is None)!=(reflectance is None):
        raise ValueError("normals and reflectance must be supplied together")
    if optical:
        from .materials import sample_signal
        signals=np.empty_like(ranges)
    for k in range(samples):
        xy=rng.normal(0,sigma,(len(d),2))
        ray=d+xy[:,0,None]*u+xy[:,1,None]*v
        ray/=np.linalg.norm(ray,axis=1)[:,None]
        ranges[:,k],faces[:,k]=cast_prepared(prepared,origins,ray,max_range)
        if optical:
            signals[:,k]=sample_signal(ranges[:,k],faces[:,k],ray,normals,reflectance)
    return (ranges,faces,signals) if optical else (ranges,faces)


def select_returns(ranges,faces,*,seed=42,frame=0,min_fraction=.1,
                   cluster_width=.05):
    """Choose one range cluster with probability proportional to sample count.

    Misses and clusters below the threshold contribute no-return probability.
    Selected face is from the actual representative sample, not the centre ray.
    """
    if not 0<=min_fraction<=1 or cluster_width<=0:
        raise ValueError("invalid detection settings")
    ranges=np.asarray(ranges)
    faces=np.asarray(faces)
    if ranges.ndim!=2 or ranges.shape!=faces.shape or not ranges.shape[1]:
        raise ValueError("invalid sample arrays")
    n,k=ranges.shape
    rng=np.random.default_rng(np.random.SeedSequence([seed,frame]))
    chosen=rng.integers(k,size=n)
    rows=np.arange(n)
    r=ranges[rows,chosen]
    f=faces[rows,chosen]
    # Count nearby samples in range, not triangle identity.
    delta=np.full_like(ranges,np.inf)
    np.subtract(ranges,r[:,None],out=delta,where=np.isfinite(ranges)&np.isfinite(r[:,None]))
    fraction=np.sum((np.abs(delta)<=cluster_width)&(faces>=0),axis=1)/k
    valid=(f>=0)&np.isfinite(r)&(fraction>=min_fraction)
    return np.where(valid,r,np.inf),np.where(valid,f,-1),fraction


def strongest_returns(ranges,faces,signals=None,*,
                      min_fraction=MIN_FRACTION["strongest"],cluster_width=.05):
    """Choose the range cluster with the largest summed signal; no randomness.

    A cluster holds samples within cluster_width of one sample and must fill
    min_fraction of the beam. Without signals, all surfaces reflect equally and
    signal falls with range squared. Range and face come from one actual sample,
    the one closest to the signal-weighted cluster range.
    Returns range, face, intercepted fraction and mean relative signal.
    """
    if not 0<=min_fraction<=1 or cluster_width<=0:
        raise ValueError("invalid detection settings")
    ranges=np.asarray(ranges,dtype=float)
    faces=np.asarray(faces)
    if ranges.ndim!=2 or ranges.shape!=faces.shape or not ranges.shape[1]:
        raise ValueError("invalid sample arrays")
    hit=(faces>=0)&np.isfinite(ranges)&(ranges>0)
    r=np.where(hit,ranges,0.)
    if signals is None:
        signals=np.divide(1.,r**2,out=np.zeros_like(r),where=hit)
    signals=np.asarray(signals,dtype=float)
    if signals.shape!=ranges.shape:
        raise ValueError("invalid sample arrays")
    n,k=ranges.shape
    rows=np.arange(n)
    chosen=np.full(n,-1)
    strength=np.zeros(n)
    fraction=np.zeros(n)
    for j in range(k):
        group=hit&(np.abs(r-r[:,j,None])<=cluster_width)
        share=group.sum(axis=1)/k
        weight=np.where(group,signals,0)
        total=weight.sum(axis=1)
        better=hit[:,j]&(share>=min_fraction)&((chosen<0)|(total/k>strength))
        if not better.any(): continue
        centre=np.divide((weight*r).sum(axis=1),total,out=r[:,j].copy(),where=total>0)
        nearest=np.argmin(np.where(group,np.abs(r-centre[:,None]),np.inf),axis=1)
        chosen[better]=nearest[better]
        strength[better]=total[better]/k
        fraction[better]=share[better]
    valid=chosen>=0
    return (np.where(valid,ranges[rows,chosen],np.inf),
            np.where(valid,faces[rows,chosen],-1),fraction,strength)


def merged_ranges(ranges,faces,chosen,signals=None,*,depth=MEASURED_MERGE_DEPTH):
    """Range reported when surfaces near the chosen one blend into its return.

    Signal-weighted mean of the samples, with a weight that fades linearly to
    zero at depth metres from the chosen range: between a front and a back
    branch this floats in empty space. Labels
    and true range should stay those of the chosen surface.
    """
    if not np.isfinite(depth) or depth<0:
        raise ValueError("invalid merge depth")
    ranges=np.asarray(ranges,dtype=float)
    chosen=np.asarray(chosen,dtype=float)
    hit=(np.asarray(faces)>=0)&np.isfinite(ranges)&(ranges>0)&np.isfinite(chosen)[:,None]
    r=np.where(hit,ranges,0.)
    gap=np.abs(r-np.where(np.isfinite(chosen),chosen,0)[:,None])
    share=np.maximum(1-gap/depth,0) if depth else (gap==0).astype(float)
    if signals is None:
        signals=np.divide(1.,r**2,out=np.zeros_like(r),where=hit)
    weight=np.where(hit,signals*share,0.)
    total=weight.sum(axis=1)
    return np.divide((weight*r).sum(axis=1),total,out=chosen.copy(),where=total>0)
