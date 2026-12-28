"""SLAM on a real Ouster recording or a simulated scan folder."""
import argparse
import json
from pathlib import Path
import re
import time
import numpy as np


def subset(cloud, mask):
    import pyvista as pv
    out = pv.PolyData(np.asarray(cloud.points)[mask])
    for name in cloud.point_data:
        out[name] = np.asarray(cloud[name])[mask]
    return out


def sharpened(cloud, sharpen, ground=.2):
    """Shift per point that sharpens standing things; the points themselves stay as measured."""
    from treemaker.slam.mapping import height_above_ground
    points = np.asarray(cloud.points, dtype=float)
    shift = np.zeros((len(points), 3), dtype=np.float32)
    standing = height_above_ground(points) > ground
    shift[standing] = sharpen(points[standing], np.asarray(cloud["hits"])[standing])
    return shift


def beside(source):
    """GPS file that belongs to a recording by name."""
    stems = dict.fromkeys((source.stem, re.sub(r"-\d{3}$", "", source.stem)))  # recordings may end in -000
    options = [source/"gnss.npz"] if source.is_dir() else [source.with_name(n+s) for n in stems for s in (".h5", ".csv")]
    return next((f for f in options if f.is_file()), None)


def second_round(trajectory, sweeps, points, hidden, things, report, refine, moved):
    """Refine the path; keep the result only if points hidden from both rounds fit better."""
    before = hidden.revisit()
    if before is None:
        report["second_round"] = dict(used=False, reason="too little is seen again at another moment")
        return trajectory
    transforms = refine(sweeps, None if things is None else ~things.moving(sweeps.world()[0]))
    after = hidden.move(transforms).revisit()
    used = after is not None and after["median_m"] < before["median_m"] and after["share_found"] > .98*before["share_found"]
    changed = moved(trajectory, transforms)
    report["second_round"] = dict(used=used, hidden_before=before, hidden_after=after,
                                  largest_change_m=float(np.linalg.norm(changed.position-trajectory.position, axis=1).max()))
    if not used:
        return trajectory
    points.move(transforms)
    if things is not None:
        things.move(transforms)
    return changed


def place(trajectory, gps, args, clock, report, align, correct, moved):
    """Fill the GPS part of the report; return one map transform per frame, or None."""
    try:
        pose, result = align(trajectory, gps, clock=clock, antenna=args.antenna)
    except ValueError as error:
        report["gps"] = dict(use="none", problem=str(error))
        return None
    transforms = np.broadcast_to(pose, (len(trajectory), 4, 4)).copy()
    if args.gps_use == "correct":
        bend, result["correction"] = correct(moved(trajectory, pose), gps, result["clock_shift_s"], antenna=args.antenna, sigma=args.gps_sigma)
        transforms = bend@transforms
        if result["distance_to_gps"]["median_m"] > 3*args.gps_sigma:
            result["warning"] = "SLAM and GPS differ far more than --gps-sigma. If the GPS wanders, correcting bends a good map; compare with --gps-use align."
    report["gps"] = dict(use=args.gps_use, antenna_m=list(args.antenna), **result)
    if args.gps_use == "compare":
        return None
    if gps.origin:
        report["gps"]["map_origin_lat_lon_alt"] = gps.origin
    return transforms


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path, help="pcap/osf file, or output folder of multisensor_scan.py")
    p.add_argument("--output", type=Path, required=True, help="New or empty folder")
    p.add_argument("--metadata", type=Path, help="Sensor JSON; found automatically when it lies beside the recording")
    p.add_argument("--start", type=float, default=0., help="Seconds to skip")
    p.add_argument("--seconds", type=float, help="Length to process; default is everything")
    p.add_argument("--voxel", type=float, default=.15, help="Matching voxel in metres")
    p.add_argument("--max-range", type=float, default=25.)
    p.add_argument("--deskew", choices=["gyro", "constant_velocity"], help="Motion compensation; default gyro when the recording has IMU data")
    p.add_argument("--map-voxel", type=float, default=.04, help="Spacing of ground and far points in the exported map, metres")
    p.add_argument("--map-detail", type=float, default=.01, help="Spacing on trees within 8 m of the sensor; larger gives smaller files but loses small branches")
    p.add_argument("--repeatability", action="store_true", help="Also run on even and odd beams separately and compare")
    p.add_argument("--gif", action="store_true", help="Also write an animation of the map growing along the path")
    p.add_argument("--keep-moving", action="store_true", help="Leave people and other moving things in the map")
    p.add_argument("--no-refine", action="store_true", help="Skip the second alignment round over the whole drive")
    p.add_argument("--no-sharpen", action="store_true", help="Skip the extra sharpened positions for the viewer (key S)")
    p.add_argument("--no-gps", action="store_true", help="Ignore a GPS file beside the recording")
    p.add_argument("--gps", type=Path, help="GPS file: csv or h5 with time, lat, lon (alt). Default: the .h5 or .csv beside the recording with the same name, or gnss.npz in a simulated folder")
    p.add_argument("--gps-use", choices=["compare", "align", "correct"], default="align",
                   help="compare: report only; align (default): place the map on GPS without changing its shape; correct: also bend the path slowly to remove drift")
    p.add_argument("--gps-clock", default="search", help="Seconds from GPS start to LiDAR start, or search (within 3 s)")
    p.add_argument("--gps-sigma", type=float, default=.03, help="Expected GPS error in metres, for correct")
    p.add_argument("--antenna", type=float, nargs=3, default=(0, 0, 0), metavar=("X", "Y", "Z"), help="GPS antenna in the sensor frame, metres")
    args = p.parse_args()
    try:
        clock = args.gps_clock if args.gps_clock == "search" else float(args.gps_clock)
    except ValueError:
        p.error("--gps-clock is a number of seconds or search")
    if args.gps_sigma <= 0:
        p.error("--gps-sigma must be positive")
    if args.voxel <= 0 or min(args.map_voxel, args.map_detail) <= 0 or args.max_range <= 1:
        p.error("voxels must be positive and the maximum range above 1 m")
    if args.output.exists() and any(args.output.iterdir()):
        p.error("output must be empty; choose a new --output directory (existing data preserved)")
    try:
        from treemaker.slam.recording import Recording
        from treemaker.slam.simulated import SimulatedRecording
    except ImportError:
        p.error("SLAM needs the ouster-sdk package: pip install \"treemaker[slam]\"")
    from treemaker.slam import checks
    from treemaker.slam.engine import SlamSettings, level_pose, run_slam
    from treemaker.slam.gps import align, correct, moved, read_gps
    from treemaker.slam.mapping import MapBuilder
    from treemaker.slam.moving import MovingObjects
    from treemaker.slam.refine import SweepPoints, refine
    from treemaker.slam.render import animation, map_image
    from treemaker.slam.sharpen import sharpen
    from treemaker.slam.trajectory import errors

    gps, gps_note = None, None
    found = None if args.no_gps else args.gps or beside(args.source)
    if found:
        try:
            gps = read_gps(found)
        except (ImportError, OSError, ValueError) as error:
            if args.gps:
                p.error(str(error))
            gps_note = f"{found.suffix} file beside the recording not used: {error}"
            print(gps_note)
    simulated = args.source.is_dir()
    source = (SimulatedRecording if simulated else Recording)(args.source, args.metadata, start=args.start, seconds=args.seconds)
    imu = source.imu()
    settings = SlamSettings(voxel_size=args.voxel, max_range=args.max_range,
                            deskew=args.deskew or ("constant_velocity" if imu is None else "gyro"))
    initial = level_pose(imu)
    points, hidden, things = MapBuilder(args.map_voxel, args.map_detail), checks.HiddenPoints(), MovingObjects()
    sweeps = SweepPoints()
    consumers = [points, hidden]+([] if args.keep_moving else [things])+([] if args.no_refine else [sweeps])
    began = time.perf_counter()
    trajectory, log = run_slam(source, settings, imu=imu, initial_pose=initial, withhold=checks.fifth_of_pixels, consumers=consumers)
    log["compute_s"] = time.perf_counter()-began
    if len(trajectory) < 2:
        p.error("fewer than two usable frames")
    report = dict(source=args.source.name, simulated=simulated, trajectory=trajectory.summary(), hidden_points=hidden.result(),
                  gyro=checks.gyro_check(trajectory, imu), run=log)
    if gps_note:
        report["gps"] = dict(use="none", problem=gps_note)
    if not args.no_refine:
        trajectory = second_round(trajectory, sweeps, points, hidden, None if args.keep_moving else things, report, refine, moved)
        report["trajectory"], report["gyro"] = trajectory.summary(), checks.gyro_check(trajectory, imu)
    if simulated:
        report["errors"] = errors(trajectory, source.truth())
    if args.repeatability:
        halves = [run_slam(source, settings, imu=imu, initial_pose=initial, withhold=checks.half_of_beams(k))[0] for k in (0, 1)]
        report["even_against_odd_beams"] = checks.agreement(*halves)
    cloud, people = points.cloud(), None
    if not args.keep_moving:
        mask = things.moving(cloud.points)
        report["moving_objects"] = dict(removed_points=int(mask.sum()), map_points=len(mask))
        if mask.any():
            people = subset(cloud, mask)
            cloud = subset(cloud, ~mask)
    if not args.no_sharpen:
        cloud["sharp_shift"] = sharpened(cloud, sharpen)
    if gps:
        transforms = place(trajectory, gps, args, clock, report, align, correct, moved)
        if transforms is not None:
            trajectory = moved(trajectory, transforms)
            for part in (cloud, people):
                if part is not None:
                    m = transforms[np.asarray(part["frame"]).astype(int)]
                    part.points = np.einsum("nij,nj->ni", m[:, :3, :3], np.asarray(part.points, float))+m[:, :3, 3]
                    if "sharp_shift" in part.point_data:
                        part["sharp_shift"] = np.einsum("nij,nj->ni", m[:, :3, :3], part["sharp_shift"]).astype(np.float32)
    args.output.mkdir(parents=True, exist_ok=True)
    trajectory.save(args.output)
    if people is not None:
        people.save(args.output/"moving.vtp")
    cloud.save(args.output/"map.ply")
    cloud.save(args.output/"map.vtp")
    points, title = np.asarray(cloud.points, dtype=float), "Simulated scan" if simulated else "Recording"
    map_image(points, trajectory.position, args.output/"map.png", title=title)
    if args.gif:
        animation(points, cloud["frame"], trajectory, args.output/"map.gif")
    (args.output/"report.json").write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k != "source"}, indent=2))


if __name__ == "__main__":
    main()
