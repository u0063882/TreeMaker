"""Synthetic navigation observations; local world axes are East, North, Up."""
import numpy as np
from scipy.spatial.transform import Rotation


def sample_times(duration, rate):
    """Uniform sample times in [0, duration), robust to rounding of the product."""
    return np.arange(int(np.ceil(duration*rate-1e-9)))/rate


def imu(motion,t,*,offset=(0,0,0),euler_deg=(0,0,0),
        accel_noise=.02,gyro_noise=.002,accel_bias=(0,0,0),gyro_bias=(0,0,0),seed=42):
    t=np.asarray(t,dtype=float)
    p,r=motion.pose(t)
    mount=Rotation.from_euler("xyz",euler_deg,degrees=True)
    orientation=r*mount
    h=1e-4
    _,a=motion.pose(t-h)
    _,b=motion.pose(t+h)
    lever=np.asarray(offset,dtype=float)
    acceleration=motion.acceleration(t)+(a.apply(lever)-2*r.apply(lever)+b.apply(lever))/h**2
    specific=orientation.inv().apply(acceleration+[0,0,9.80665])
    omega=mount.inv().apply(motion.angular_velocity(t))
    rng=np.random.default_rng(seed)
    return dict(timestamp=t,position=p+r.apply(lever),quaternion_xyzw=orientation.as_quat(),
        true_accel=specific,true_gyro=omega,
        accel=specific+np.asarray(accel_bias)+rng.normal(0,accel_noise,specific.shape),
        gyro=omega+np.asarray(gyro_bias)+rng.normal(0,gyro_noise,omega.shape))


def gnss(motion,t,*,mode="single",offset=(0,0,.3),baseline_length=1.,
         baseline_direction=(0,1,0),common_noise=.03,differential_noise=.005,seed=42):
    t=np.asarray(t,dtype=float)
    p,r=motion.pose(t)
    center=np.asarray(offset,dtype=float)
    if mode=="single":
        arms=center[None,:]
    elif mode=="dual":
        direction=np.asarray(baseline_direction,dtype=float)
        if baseline_length<=0 or np.linalg.norm(direction)==0:
            raise ValueError("invalid baseline")
        direction=direction/np.linalg.norm(direction)
        arms=center+np.array([-1,1])[:,None]*baseline_length/2*direction
    else:
        raise ValueError("unknown GNSS mode")
    true=np.stack([p+r.apply(arm) for arm in arms],axis=1)
    rng=np.random.default_rng(seed)
    measured=true+rng.normal(0,common_noise,(len(t),1,3))+rng.normal(0,differential_noise,true.shape)
    out=dict(timestamp=t,true_position=true,position=measured,lever_arms=arms)
    if mode=="dual":
        baseline=measured[:,1]-measured[:,0]
        truth=true[:,1]-true[:,0]
        norm=np.linalg.norm(baseline,axis=1)
        constrained=baseline/norm[:,None]*baseline_length
        # Compass bearing clockwise from world North. Correct horizontal mounting
        # azimuth assuming a level platform; tilt can introduce heading error.
        mounting=np.arctan2(direction[1],direction[0])
        heading=(np.degrees(np.arctan2(baseline[:,0],baseline[:,1])+mounting))%360
        heading[np.linalg.norm(baseline[:,:2],axis=1)<1e-8]=np.nan
        out.update(true_baseline=truth,measured_baseline=baseline,
                   constrained_baseline=constrained,heading_deg=heading)
    return out
