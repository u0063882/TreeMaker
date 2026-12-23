"""Compare native staggered projection against the optional Ouster SDK."""
import argparse
from pathlib import Path
import json
import numpy as np
from treemaker.lidar.ouster import beam_geometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path)
    args = parser.parse_args()
    try:
        from ouster.sdk.core import SensorInfo, XYZLut
    except ImportError:
        try:
            from ouster.sdk.client import SensorInfo, XYZLut
        except ImportError:
            parser.error("Ouster SDK is required for this optional validation")
    raw = args.calibration.read_text()
    metadata = json.loads(raw)
    info = SensorInfo(raw)
    columns = int(info.format.columns_per_frame)
    rings = int(info.format.pixels_per_column)
    origins, directions, offset = beam_geometry(metadata, columns, np.arange(columns))
    try:
        lut = XYZLut(info, use_extrinsics=False)
    except TypeError:
        # SDK 2.0 exposes a single-argument constructor.
        lut = XYZLut(info)
    for distance in (500, 1000, 5000, 20000):
        ranges = np.full((rings, columns), distance, dtype=np.uint32)
        expected = np.asarray(lut(ranges))
        actual = (origins + directions * (distance / 1000 - offset)).reshape(rings, columns, 3)
        errors = np.linalg.norm(actual - expected, axis=-1)
        print(f"Range {distance/1000:g} m: RMS {np.sqrt(np.mean(errors**2))*1000:.6f} mm, max {errors.max()*1000:.6f} mm")
        np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-5)
    print("PASS: native staggered sensor-frame projection agrees with SDK within 10 micrometres per coordinate.")


if __name__ == "__main__":
    main()
