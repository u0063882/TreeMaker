"""Kinematic segments; each moving segment starts and ends at rest."""
import numpy as np
from scipy.spatial.transform import Rotation
from .motion import Motion


class SegmentMotion(Motion):
    def __init__(self, start, yaw_deg, segments, **kwargs):
        super().__init__(start,[0,0,0],[0,0,yaw_deg],**kwargs)
        self.segments=[]
        self.max_speed=0.
        p=self.start.copy()
        yaw=np.deg2rad(yaw_deg)
        end=0.
        for s in segments:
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
                duration=1.875*length/speed
            else:
                raise ValueError("unknown segment type")
            if not np.isfinite(duration) or duration<=0:
                raise ValueError("invalid segment duration")
            self.segments.append((end,end+duration,p.copy(),yaw,length,angle))
            p,yaw=self._geometry(p,yaw,length,angle,np.array([1.]))
            p=p[0]; yaw=yaw[0]
            end+=duration
        if not self.segments:
            raise ValueError("empty trajectory")
        self.duration=end

    @staticmethod
    def _geometry(p,yaw,length,angle,u):
        theta=yaw+angle*u
        if abs(angle)<1e-10:
            x=length*u*np.cos(yaw); y=length*u*np.sin(yaw)
        else:
            x=length/angle*(np.sin(theta)-np.sin(yaw))
            y=length/angle*(np.cos(yaw)-np.cos(theta))
        return p+np.column_stack([x,y,np.zeros_like(u)]),theta

    def nominal_pose(self,t):
        t=np.clip(np.atleast_1d(np.asarray(t,dtype=float)),0,self.duration)
        p=np.empty((len(t),3)); yaw=np.empty(len(t))
        for i,(a,b,origin,heading,length,angle) in enumerate(self.segments):
            mask=(t>=a)&((t<b) if i<len(self.segments)-1 else (t<=b))
            u=(t[mask]-a)/(b-a)
            q=u**3*(10+u*(-15+6*u))
            p[mask],yaw[mask]=self._geometry(origin,heading,length,angle,q)
        return p,Rotation.from_euler("z",yaw[:,None])

    def pose(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        p,r=self.nominal_pose(t)
        phase=2*np.pi*t[:,None]*self.freq
        p+=self.ta*np.sin(phase+self.phase[0])
        return p,r*Rotation.from_euler("xyz",self.ra*np.sin(phase+self.phase[1]),degrees=True)

    def acceleration(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        h=1e-4
        p,_=self.nominal_pose(t)
        a,_=self.nominal_pose(t-h)
        b,_=self.nominal_pose(t+h)
        return (a-2*p+b)/h**2+super().acceleration(t)
