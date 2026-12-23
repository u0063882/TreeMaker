"""Rigid sensor mounting on a continuous vehicle trajectory."""
import numpy as np
from scipy.spatial.transform import Rotation


class MountedMotion:
    def __init__(self, vehicle, offset, euler_deg):
        self.vehicle=vehicle
        self.offset=np.asarray(offset,dtype=float)
        self.mount=Rotation.from_euler("xyz",euler_deg,degrees=True)
        if self.offset.shape!=(3,) or not np.isfinite(self.offset).all():
            raise ValueError("invalid mounting offset")

    def pose(self,t):
        p,r=self.vehicle.pose(t)
        return p+r.apply(self.offset),r*self.mount

    def acceleration(self,t):
        t=np.atleast_1d(np.asarray(t,dtype=float))
        h=1e-4
        _,r=self.vehicle.pose(t)
        _,a=self.vehicle.pose(t-h)
        _,b=self.vehicle.pose(t+h)
        return self.vehicle.acceleration(t)+(a.apply(self.offset)-2*r.apply(self.offset)+b.apply(self.offset))/h**2

    def angular_velocity(self,t):
        return self.mount.inv().apply(self.vehicle.angular_velocity(t))
