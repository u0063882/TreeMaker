"""Calibrated first-hit acquisition with one continuous pose per column."""
import numpy as np
from .ouster import beam_geometry
from .raycast import cast_prepared


def acquire_frame(prepared, labels, motion, calibration, frame_time,
                  *, columns=2048, hz=10., window=None, min_range=.5,max_range=50.):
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
    d,f=cast_prepared(prepared,origins,dirs,max_range-offset)
    ranges=d+offset
    keep=(f>=0)&(ranges>=min_range)
    idx=np.flatnonzero(keep)
    sensor=optical[idx]+local[idx]*d[idx,None]
    world=p[j[idx]]+rot[idx].apply(sensor)
    p0,r0=motion.pose([frame_time])
    image=np.full((rings,columns),np.nan)
    ring=idx//len(active)
    col=active[j[idx]]
    image[ring,col]=ranges[idx]
    out=dict(xyz=world,xyz_sensor=sensor,xyz_deskewed=r0[0].inv().apply(world-p0[0]),
        range=ranges[idx],true_range=ranges[idx],face_id=f[idx],ring=ring,column=col,
        timestamp=times[j[idx]],range_image=image,frame_time=frame_time,
        active_columns=active,column_timestamp=times,column_position=p,
        column_quaternion_xyzw=r.as_quat())
    out.update({k:np.asarray(v)[f[idx]] for k,v in labels.items()})
    return out
