"""Geometric LiDAR simulation and discrete trajectories."""
from .raycast import scan, prepare_scene, cast_prepared
from .trajectory import straight_trajectory, acquire
from .labels import label_scan
