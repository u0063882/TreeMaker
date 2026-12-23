import numpy as np
from treemaker.lidar.motion import Motion
from treemaker.lidar.navigation import imu, gnss


def test_stationary_imu():
    m=Motion([0,0,0],[0,0,0],euler_deg=[0,0,0])
    d=imu(m,np.arange(10)/100,accel_noise=0,gyro_noise=0)
    np.testing.assert_allclose(d["accel"],np.tile([0,0,9.80665],(10,1)),atol=1e-8)
    np.testing.assert_allclose(d["gyro"],0,atol=1e-8)


def test_single_lever_arm():
    m=Motion([0,0,0],[1,0,0],euler_deg=[0,0,90])
    d=gnss(m,np.array([0.,1.]),offset=[1,0,0],common_noise=0,differential_noise=0)
    np.testing.assert_allclose(d["position"][:,0],[[0,1,0],[1,1,0]],atol=1e-8)


def test_dual_rigid_baseline():
    m=Motion([0,0,0],[1,0,0],rotation_amplitude_deg=[5,10,20])
    d=gnss(m,np.arange(20)/10,mode="dual",baseline_length=1.5)
    np.testing.assert_allclose(np.linalg.norm(d["true_baseline"],axis=1),1.5)
    np.testing.assert_allclose(np.linalg.norm(d["constrained_baseline"],axis=1),1.5)


def test_dual_heading_level():
    for yaw in [0,90,180,270]:
        m=Motion([0,0,0],[0,0,0],euler_deg=[0,0,yaw])
        d=gnss(m,np.array([0.,1.]),mode="dual",common_noise=0,differential_noise=0)
        error=(d["heading_deg"]-(90-yaw)+180)%360-180
        np.testing.assert_allclose(error,0,atol=1e-8)
