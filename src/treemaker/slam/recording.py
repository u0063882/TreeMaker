"""Frames and IMU samples from a recorded pcap or osf file. Files are only read."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from ouster.sdk import core, open_source, pcap

GRAVITY = 9.80665


@dataclass
class ImuSamples:
    """IMU in the sensor body frame, on the LiDAR clock."""
    time_ns: np.ndarray
    accel: np.ndarray  # m/s2, including gravity
    gyro: np.ndarray  # rad/s


class Recording:
    """Iterate over complete frames; sensor 0 only."""

    def __init__(self, path, metadata=None, *, start=0., seconds=None, min_coverage=.98):
        self.path = Path(path)
        if not self.path.is_file():
            raise FileNotFoundError(self.path)
        if start < 0 or (seconds is not None and seconds <= 0):
            raise ValueError("start must be zero or more, and seconds positive")
        self._options = dict(meta=[str(metadata)]) if metadata else {}
        self.start, self.seconds, self.min_coverage = start, seconds, min_coverage
        self.incomplete = 0
        source = open_source(str(self.path), **self._options)
        self.info = source.sensor_info[0]
        source.close()

    def __iter__(self):
        self.incomplete = 0
        a, b = self.info.format.column_window
        expected = (b-a) % self.info.format.columns_per_frame+1
        source = open_source(str(self.path), **self._options)
        first = None
        try:
            for frames in source:
                scan = frames[0]
                if scan is None:
                    continue
                valid = np.flatnonzero(np.asarray(scan.status) & 1)
                if not len(valid):
                    self.incomplete += 1
                    continue
                t = int(scan.timestamp[valid[0]])
                first = t if first is None else first
                elapsed = (t-first)*1e-9
                if elapsed < self.start:
                    continue
                if self.seconds is not None and elapsed >= self.start+self.seconds:
                    break
                if len(valid) < self.min_coverage*expected:
                    self.incomplete += 1
                    continue
                yield frames
        finally:
            source.close()

    def imu(self):
        """All IMU samples of a pcap with legacy IMU packets, otherwise None."""
        if self.path.suffix != ".pcap" or "LEGACY" not in str(self.info.format.udp_profile_imu):
            return None
        fmt = core.PacketFormat(self.info)
        rows = []
        source = pcap.PcapPacketSource(str(self.path), **self._options)
        try:
            for _, packet in source:
                if isinstance(packet, core.ImuPacket):
                    b = packet.buf
                    rows.append((fmt.imu_gyro_ts(b), fmt.imu_la_x(b), fmt.imu_la_y(b), fmt.imu_la_z(b),
                                 fmt.imu_av_x(b), fmt.imu_av_y(b), fmt.imu_av_z(b)))
        finally:
            source.close()
        if not rows:
            return None
        time = np.array([r[0] for r in rows], dtype=np.int64)
        values = np.array([r[1:] for r in rows], dtype=float)
        # Directions only, so rotation without translation.
        turn = np.asarray(self.info.sensor_to_body)[:3, :3]@np.asarray(self.info.imu_to_sensor_transform)[:3, :3]
        order = np.argsort(time, kind="stable")
        return ImuSamples(time[order], (values[:, :3]@turn.T*GRAVITY)[order],
                          np.radians(values[:, 3:]@turn.T)[order])
