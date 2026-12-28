"""Kinematic segments with continuous speed and smoothed junctions."""
import numpy as np
from scipy.spatial.transform import Rotation
from .motion import Motion
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d


class SegmentMotion(Motion):
    def __init__(self, start, yaw_deg, segments, **kwargs):
        super().__init__(start,[0,0,0],[0,0,yaw_deg],**kwargs)
        self.segments=[]
        self.max_speed=0.
        p=self.start.copy()
        yaw=np.deg2rad(yaw_deg)
        end=0.
        speeds=[0. if s['type']=='stop' else float(s['speed']) for s in segments]
        for i,s in enumerate(segments):
            kind=s["type"]
            if kind=="stop":
                length=angle=0.
                duration=float(s["duration"])
            elif kind in ("straight","arc"):
                angle=np.deg2rad(float(s["angle_deg"])) if kind=="arc" else 0.
                radius=float(s["radius"]) if kind=="arc" else 0.
                length=radius*abs(angle) if kind=="arc" else float(s["length"])
                speed=float(s["speed"])
                if not np.isfinite([length,speed,angle,radius]).all() or min(length,speed)<=0:
                    raise ValueError("invalid moving segment")
                self.max_speed=max(self.max_speed,speed)
                v0=min(speed,speeds[i-1]) if i else 0.
                v1=min(speed,speeds[i+1]) if i+1<len(speeds) else 0.
                duration=length/(.75*speed+.125*(v0+v1))
            else:
                raise ValueError("unknown segment type")
            if not np.isfinite(duration) or duration<=0:
                raise ValueError("invalid segment duration")
            if kind=="stop": v0=v1=speed=0.
            self.segments.append((end,end+duration,p.copy(),yaw,length,angle,v0,speed,v1))
            p,yaw=self._geometry(p,yaw,length,angle,np.array([1.]))
            p=p[0]; yaw=yaw[0]
            end+=duration
        if not self.segments:
            raise ValueError("empty trajectory")
        self.duration=end
        t=np.linspace(0,end,max(3,int(np.ceil(end/.01))+1))
        p,yaw=self._raw_pose(t)
        values=np.column_stack([p,yaw])
        smooth=gaussian_filter1d(values,.12/(t[1]-t[0]),axis=0,mode="nearest")
        # Fade smoothing out at both ends. The raw profile starts and stops at
        # rest, so endpoints stay exact without a spurious acceleration spike.
        w=np.clip(1-np.minimum(t,end-t)/min(.6,end/2),0,1)
        w=(w*w*(3-2*w))[:,None]
        values=w*values+(1-w)*smooth
        self.profile=CubicSpline(t,values,axis=0,bc_type=((1,np.zeros(4)),(1,np.zeros(4))))

    @staticmethod
    def _geometry(p,yaw,length,angle,u):
        theta=yaw+angle*u
        if abs(angle)<1e-10:
            x=length*u*np.cos(yaw); y=length*u*np.sin(yaw)
        else:
            x=length/angle*(np.sin(theta)-np.sin(yaw))
            y=length/angle*(np.cos(yaw)-np.cos(theta))
        return p+np.column_stack([x,y,np.zeros_like(u)]),theta

    def _raw_pose(self,t):
        t=np.clip(np.atleast_1d(np.asarray(t,dtype=float)),0,self.duration)
        p=np.empty((len(t),3)); yaw=np.empty(len(t))
        for i,(a,b,origin,heading,length,angle,v0,speed,v1) in enumerate(self.segments):
            mask=(t>=a)&((t<b) if i<len(self.segments)-1 else (t<=b))
            u=(t[mask]-a)/(b-a)
            if length==0:
                q=np.zeros_like(u)
            else:
                x=np.clip(u/.25,0,1)
                y=np.clip((u-.75)/.25,0,1)
                integral=lambda z:z**3-.5*z**4
                distance=speed*u+(v0-speed)*(.25*(x-integral(x)))+(v1-speed)*.25*integral(y)
                q=distance/(.75*speed+.125*(v0+v1))
            p[mask],yaw[mask]=self._geometry(origin,heading,length,angle,q)
        return p,yaw

    def nominal_pose(self,t):
        t=np.clip(np.atleast_1d(np.asarray(t,dtype=float)),0,self.duration)
        values=self.profile(t)
        return values[:,:3].copy(),Rotation.from_euler("z",values[:,3:4])

    def pose(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        p,r=self.nominal_pose(t)
        phase=2*np.pi*t[:,None]*self.freq
        p+=self.ta*np.sin(phase+self.phase[0])
        return p,r*Rotation.from_euler("xyz",self.ra*np.sin(phase+self.phase[1]),degrees=True)

    def acceleration(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        # Analytic spline derivative; the vehicle is at rest outside the profile.
        inside=(t>=0)&(t<=self.duration)
        nominal=self.profile(np.clip(t,0,self.duration),2)[:,:3]*inside[:,None]
        return nominal+super().acceleration(t)
