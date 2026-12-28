"""Simulated TreeMaker scan folders as Ouster SDK frames, with the true poses."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ouster.sdk import core
from .recording import ImuSamples
from .trajectory import Trajectory, matrices


def sensor_info(calibration):
    """SDK calibration from factory metadata or from the synthetic default file.

    The synthetic file holds geometry only; the remaining fields the SDK asks
    for are taken from its own default sensor.
    """
    if "sensor_info" in calibration:
        return core.LidarInfo(json.dumps(calibration))
    fmt, beams = calibration["lidar_data_format"], calibration["beam_intrinsics"]
    mode = calibration.get("config_params", {}).get("lidar_mode", f"{fmt['columns_per_frame']}x10")
    info = core.LidarInfo.from_default(core.LidarMode(mode))
    info.beam_altitude_angles = beams["beam_altitude_angles"]
    info.beam_azimuth_angles = beams["beam_azimuth_angles"]
    info.beam_to_lidar_transform = np.reshape(beams["beam_to_lidar_transform"], (4, 4))
    info.lidar_to_sensor_transform = np.reshape(calibration["lidar_intrinsics"]["lidar_to_sensor_transform"], (4, 4))
    f = info.format
    rows = len(beams["beam_altitude_angles"])
    f.pixels_per_column = rows
    f.pixel_shift_by_row = fmt.get("pixel_shift_by_row", [0]*rows)  # display only
    f.column_window = tuple(fmt.get("column_window", (0, fmt["columns_per_frame"]-1)))
    info.format = f
    info.prod_line = f"OS-0-{rows}"
    return info


class SimulatedRecording:
    """Folder written by experimental/multisensor_scan.py."""

    def __init__(self, folder, calibration=None, *, start=0., seconds=None):
        self.path = Path(folder)
        self.files = sorted(self.path.glob("frame_*.npz"))
        if not self.files:
            raise FileNotFoundError(f"no frame_*.npz in {self.path}")
        settings = json.loads((self.path/"metadata.json").read_text())
        geometry = settings.get("calibration_geometry")
        if calibration:
            geometry = json.loads(Path(calibration).read_text())
        if not geometry:
            raise ValueError("this scan used local factory metadata; supply it as calibration")
        self.info = sensor_info(geometry)
        hz = settings["lidar_hz"]
        first = int(round(start*hz))
        self.files = self.files[first:None if seconds is None else first+int(round(seconds*hz))]
        self.incomplete = 0

    def __iter__(self):
        for path in self.files:
            with np.load(path) as data:
                yield core.FrameSet([self._frame(data)])

    def _frame(self, data):
        frame = core.LidarFrame(self.info)
        columns, stamp = data["active_columns"], np.rint(data["column_timestamp"]*1e9).astype(np.uint64)
        frame.frame_id = int(data["frame_id"])
        frame.status[columns] = 1
        frame.timestamp[columns] = stamp
        frame.field("RANGE")[data["ring"], data["column"]] = np.rint(data["range"]*1000).astype(np.uint32)
        return frame

    def imu(self):
        path = self.path/"imu.npz"
        if not path.is_file():
            return None
        with np.load(path) as data:
            return ImuSamples(np.rint(data["timestamp"]*1e9).astype(np.int64), data["accel"], data["gyro"])

    def truth(self):
        """True sensor poses, per column."""
        stamps, poses, ids = [], [], []
        for path in self.files:
            with np.load(path) as data:
                stamps.append(np.rint(data["column_timestamp"]*1e9).astype(np.int64))
                poses.append(matrices(data["column_position"], Rotation.from_quat(data["column_quaternion_xyzw"])))
                ids.append(int(data["frame_id"]))
        return Trajectory(ids, stamps, poses)
