"""Calibrated first-hit acquisition with one continuous pose per column."""
import numpy as np
from .ouster import beam_geometry
from .raycast import cast_prepared
from .footprint import MIN_FRACTION, merged_ranges, sample_hits, select_returns, strongest_returns
from .materials import detect
from .stochastic import beam_offsets, range_sigma


def acquire_frame(prepared, labels, motion, calibration, frame_time,
                  *, columns=2048, hz=10., window=None, min_range=.5,max_range=50.,
                  mode='ideal', samples=16, divergence_deg=.35, jitter_mm=10.,
                  threshold=.001, normals=None, reflectance=None, seed=42, frame=0,
                  returns='random', min_fraction=None, noise='constant',
                  beam_offset_mm=0., merge_depth=0.):
    """Acquire one frame.

    returns selects the target within each footprint: 'random' (default) or
    'strongest'. Strongest ignores the optical detection threshold and keeps one
    sub-ray pattern per beam over all frames, as a real beam does not flicker.
    noise is 'constant' (default, jitter_mm) or 'measured', which grows with
    range and ignores jitter_mm, or 'signal' (optical mode), which also grows
    as less light returns. beam_offset_mm gives every beam a constant offset of
    its own. merge_depth (strongest returns, metres) blends surfaces that are closer
    together in one beam into one point between them. Ideal mode has none of these;
    true_range and labels always belong to the selected surface.
    """
    if columns<1 or hz<=0 or not 0<=min_range<max_range:
        raise ValueError("invalid acquisition settings")
    active=np.arange(columns)
    if window is not None:
        a,b=window
        active=active[((active>=a)&(active<=b)) if a<=b else ((active>=a)|(active<=b))]
    optical,local,offset=beam_geometry(calibration,columns,active)
    rings=len(optical)//len(active)
    times=frame_time+active/(columns*hz)
    p,r=motion.pose(times)
    j=np.tile(np.arange(len(active)),rings)
    rot=r[j]
    origins=p[j]+rot.apply(optical)
    dirs=rot.apply(local)
    extras={}
    if mode not in ("ideal","footprint","optical"):
        raise ValueError("unknown acquisition mode")
    if returns not in MIN_FRACTION:
        raise ValueError("unknown return selection")
    if mode=="ideal" and returns!="random":
        raise ValueError("strongest returns require footprint or optical mode")
    if mode=="ideal" and noise!="constant":
        raise ValueError(f"{noise} noise requires footprint or optical mode")
    if noise=="signal" and mode!="optical":
        raise ValueError("signal noise requires optical mode")
    if not np.isfinite(merge_depth) or merge_depth<0:
        raise ValueError("invalid merge depth")
    if merge_depth and returns!="strongest":
        raise ValueError("merging surfaces requires strongest returns")
    if beam_offset_mm and mode=="ideal":
        raise ValueError("beam offsets require footprint or optical mode")
    bias=beam_offsets(rings,beam_offset_mm,seed)
    if min_fraction is None: min_fraction=MIN_FRACTION[returns]
    range_sigma([],noise,jitter_mm,[])  # reject invalid settings before tracing
    if mode=="ideal":
        d,f=cast_prepared(prepared,origins,dirs,max_range-offset)
    else:
        if not np.isfinite(jitter_mm) or jitter_mm<0:
            raise ValueError("invalid range jitter")
        if mode=="optical" and (normals is None or reflectance is None):
            raise ValueError("optical mode requires face normals and reflectance")
        blend=np.zeros(len(dirs))
        d=np.empty(len(dirs)); f=np.empty(len(dirs),dtype=np.int64)
        extras["intercepted_fraction"]=np.empty(len(dirs))
        if mode=="optical":
            extras.update(relative_signal=np.empty(len(dirs)),detection_probability=np.empty(len(dirs)))
        for chunk,start in enumerate(range(0,len(dirs),16384)):
            sl=slice(start,min(start+16384,len(dirs)))
            pattern=[seed,frame,chunk,1] if returns=="random" else [seed,chunk,1]
            rng_seed=int(np.random.SeedSequence(pattern).generate_state(1)[0])
            choice_seed=int(np.random.SeedSequence([seed,frame,chunk,2]).generate_state(1)[0])
            hits=sample_hits(prepared,origins[sl],dirs[sl],samples=samples,
                divergence_deg=divergence_deg,max_range=max_range-offset,seed=rng_seed,
                normals=normals if mode=="optical" else None,
                reflectance=reflectance if mode=="optical" else None)
            if returns=="strongest":
                d[sl],f[sl],extras["intercepted_fraction"][sl],strength=strongest_returns(*hits,min_fraction=min_fraction)
                if merge_depth:
                    shift=merged_ranges(hits[0],hits[1],d[sl],*hits[2:],depth=merge_depth)
                    blend[sl]=np.where(f[sl]>=0,shift,0)-np.where(f[sl]>=0,d[sl],0)
                if mode=="optical":
                    extras["relative_signal"][sl]=strength
                    extras["detection_probability"][sl]=f[sl]>=0
            elif mode=="optical":
                d[sl],f[sl],extras["intercepted_fraction"][sl],extras["relative_signal"][sl],extras["detection_probability"][sl]=detect(*hits,seed=choice_seed,threshold=threshold,min_fraction=min_fraction)
            else:
                d[sl],f[sl],extras["intercepted_fraction"][sl]=select_returns(*hits,seed=choice_seed,min_fraction=min_fraction)
    true_ranges=d+offset
    ranges=true_ranges.copy()
    if mode!="ideal":
        rng=np.random.default_rng(np.random.SeedSequence([seed,frame,3]))
        valid=f>=0
        # Signal relative to a white surface that fills the beam head-on.
        seen=100*extras["relative_signal"][valid]*d[valid]**2 if noise=="signal" else None
        measured=ranges[valid]+blend[valid]+np.repeat(bias,len(active))[valid]
        ranges[valid]=np.round((measured+rng.normal(0,range_sigma(ranges[valid],noise,jitter_mm,seen),valid.sum()))*1000)/1000
    keep=(f>=0)&(true_ranges>=min_range)&(ranges>=min_range)&(ranges<=max_range)
    idx=np.flatnonzero(keep)
    sensor=optical[idx]+local[idx]*(ranges[idx]-offset)[:,None]
    world=p[j[idx]]+rot[idx].apply(sensor)
    p0,r0=motion.pose([frame_time])
    image=np.full((rings,columns),np.nan)
    ring=idx//len(active)
    col=active[j[idx]]
    image[ring,col]=ranges[idx]
    out=dict(xyz=world,xyz_sensor=sensor,xyz_deskewed=r0[0].inv().apply(world-p0[0]),
        range=ranges[idx],true_range=true_ranges[idx],face_id=f[idx],ring=ring,column=col,
        timestamp=times[j[idx]],range_image=image,frame_time=frame_time,
        active_columns=active,column_timestamp=times,column_position=p,
        column_quaternion_xyzw=r.as_quat())
    out.update({k:np.asarray(v)[f[idx]] for k,v in labels.items()})
    out.update({k:v[idx] for k,v in extras.items()})
    if mode=='optical': out['material_reflectance']=np.asarray(reflectance)[f[idx]]
    return out
