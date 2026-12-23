"""Kinematic four-contact terrain following, with smooth time derivatives."""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation


class TerrainMotion:
    def __init__(self, base, elevation, duration, *, wheelbase=1.6,
                 track_width=1.2, spacing=.05, smoothing=.15):
        if not np.isfinite([duration,wheelbase,track_width,spacing,smoothing]).all() or min(duration,wheelbase,track_width,spacing)<=0 or smoothing<0:
            raise ValueError("invalid terrain motion dimensions")
        self.base=base
        speed=getattr(base,'max_speed',np.linalg.norm(base.velocity[:2]))
        dt=min(.05,spacing/max(speed,.01))
        pad=max(.2,4*smoothing/max(speed,.01)) if speed>0 else .2
        t=np.linspace(-pad,duration+pad,int(np.ceil((duration+2*pad)/dt))+1)
        yaw=Rotation.from_euler("z",base.euler[2],degrees=True)
        xy=(base.start+t[:,None]*base.velocity)[:,:2]
        offsets=yaw.apply([[wheelbase/2,track_width/2,0],[wheelbase/2,-track_width/2,0],
                           [-wheelbase/2,track_width/2,0],[-wheelbase/2,-track_width/2,0]])[:,:2]
        if hasattr(base,"nominal_pose"):
            pos,heading=base.nominal_pose(t)
            xy=pos[:,:2]
            local=np.array([[wheelbase/2,track_width/2,0],[wheelbase/2,-track_width/2,0],
                            [-wheelbase/2,track_width/2,0],[-wheelbase/2,-track_width/2,0]])
            offsets=np.stack([heading.apply(v)[:,:2] for v in local],axis=1)
        z=np.asarray(elevation((xy[:,None,:]+offsets).reshape(-1,2))).reshape(-1,4)
        if not np.isfinite(z).all():
            raise ValueError("wheel path leaves terrain; shorten duration or change start")
        if smoothing>0 and speed>0:
            z=gaussian_filter1d(z,smoothing/(speed*(t[1]-t[0])),axis=0,mode="nearest")
        height=z.mean(axis=1)
        pitch=-np.arctan2(z[:,:2].mean(axis=1)-z[:,2:].mean(axis=1),wheelbase)
        roll=np.arctan2(z[:,[0,2]].mean(axis=1)-z[:,[1,3]].mean(axis=1),track_width)
        self.profile=CubicSpline(t,np.column_stack([height,roll,pitch]),axis=0)
        self.height0=float(self.profile(0)[0])

    def pose(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        p,r=self.base.pose(t)
        h,roll,pitch=self.profile(t).T
        p[:,2]+=h-self.height0
        # Apply terrain tilt in the nominal vehicle frame, then vibration.
        yaw=Rotation.from_euler("z",self.base.euler[2],degrees=True)
        if hasattr(self.base,"nominal_pose"):
            _,yaw=self.base.nominal_pose(t)
        tilt=Rotation.from_euler("xyz",np.column_stack([roll,pitch,np.zeros_like(roll)]))
        return p,yaw*tilt*yaw.inv()*r

    def acceleration(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        a=self.base.acceleration(t)
        a[:,2]+=self.profile(t,2)[:,0]
        return a

    def angular_velocity(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        h=1e-5
        _,r=self.pose(t)
        _,a=self.pose(t-h)
        _,b=self.pose(t+h)
        return r.inv().apply((b*a.inv()).as_rotvec()/(2*h))
