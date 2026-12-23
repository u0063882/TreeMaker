"""Continuous straight trajectory with optional smooth six-DOF oscillations."""
import numpy as np
from scipy.spatial.transform import Rotation


class Motion:
    def __init__(self, start, velocity, euler_deg=(0,0,90),
                 translation_amplitude=(0,0,0), rotation_amplitude_deg=(0,0,0),
                 frequency_hz=(1,1,1), seed=42):
        self.start,self.velocity,self.euler,self.ta,self.ra,self.freq = [
            np.asarray(v,dtype=float) for v in (start,velocity,euler_deg,
                translation_amplitude,rotation_amplitude_deg,frequency_hz)]
        if any(v.shape!=(3,) or not np.isfinite(v).all() for v in
               (self.start,self.velocity,self.euler,self.ta,self.ra,self.freq)):
            raise ValueError("expected finite XYZ vectors")
        if np.any(self.freq<0):
            raise ValueError("negative frequency")
        self.phase=np.random.default_rng(seed).uniform(0,2*np.pi,(2,3))

    def pose(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        phase=2*np.pi*t[:,None]*self.freq
        p=self.start+t[:,None]*self.velocity+self.ta*np.sin(phase+self.phase[0])
        r=Rotation.from_euler("xyz",self.euler+self.ra*np.sin(phase+self.phase[1]),degrees=True)
        return p,r

    def acceleration(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        w=2*np.pi*self.freq
        return -self.ta*w*w*np.sin(t[:,None]*w+self.phase[0])

    def angular_velocity(self,t):
        """Body-frame rad/s, centred numerical derivative of orientation."""
        t=np.atleast_1d(np.asarray(t,dtype=float))
        h=1e-5
        _,r=self.pose(t)
        _,a=self.pose(t-h)
        _,b=self.pose(t+h)
        return r.inv().apply((b*a.inv()).as_rotvec()/(2*h))
