"""Ouster firmware 3.0.1 range projection, SI units, native staggered columns.

Reference: https://data.ouster.io/downloads/software-user-manual/firmware-user-manual-v3.0.1.pdf
Section 5.1.2. Sensor pose is relative to the mounting frame.
"""
import numpy as np


def frame_rate(metadata):
    """Frame rate in Hz from explicit fps or the lidar mode, e.g. 2048x10."""
    fps = metadata.get("lidar_data_format", {}).get("fps")
    if fps is None:
        mode = metadata.get("config_params", {}).get("lidar_mode", metadata.get("lidar_mode"))
        if mode is None:
            raise ValueError("metadata has neither fps nor lidar_mode")
        fps = str(mode).lower().split("x")[1]
    fps = float(fps)
    if not np.isfinite(fps) or fps <= 0:
        raise ValueError("invalid frame rate")
    return fps


def beam_geometry(metadata, columns, active):
    """Return sensor-frame optical origins, unit directions and range offset."""
    intr = metadata.get("beam_intrinsics", metadata)
    ext = metadata.get("lidar_intrinsics", metadata)
    b = np.asarray(intr["beam_to_lidar_transform"], dtype=float).reshape(4, 4)
    t = np.asarray(ext["lidar_to_sensor_transform"], dtype=float).reshape(4, 4)
    el = np.deg2rad(np.asarray(intr["beam_altitude_angles"], dtype=float))
    az = np.deg2rad(np.asarray(intr["beam_azimuth_angles"], dtype=float))
    if el.ndim != 1 or el.shape != az.shape or not len(el):
        raise ValueError("invalid beam angles")
    if not all(np.isfinite(x).all() for x in (b, t, el, az)):
        raise ValueError("nonfinite calibration")
    if not np.allclose(b[:3, :3], np.eye(3)) or not np.isclose(b[1, 3], 0):
        raise ValueError("unsupported beam transform")
    if not np.allclose(t[:3,:3].T @ t[:3,:3], np.eye(3)) or not np.isclose(np.linalg.det(t[:3,:3]), 1):
        raise ValueError("invalid sensor rotation")
    if not all(np.allclose(x[3], [0,0,0,1]) for x in (b,t)):
        raise ValueError("invalid homogeneous transform")
    encoder = -2 * np.pi * np.asarray(active) / columns
    angle = encoder[None, :] - az[:, None]
    direction = np.stack((np.cos(el[:,None])*np.cos(angle),
                          np.cos(el[:,None])*np.sin(angle),
                          np.broadcast_to(np.sin(el[:,None]), angle.shape)), axis=-1)
    x, _, z = b[:3,3] / 1000
    origin = np.stack((x*np.cos(encoder), x*np.sin(encoder),
                       np.full_like(encoder,z)), axis=-1)
    origin = np.broadcast_to(origin, direction.shape)
    return (origin.reshape(-1,3) @ t[:3,:3].T + t[:3,3]/1000,
            direction.reshape(-1,3) @ t[:3,:3].T, float(np.hypot(x,z)))
