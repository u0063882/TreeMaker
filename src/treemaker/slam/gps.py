"""Compare a finished SLAM path with GPS, place it on the map, or correct drift.

GPS is never used inside SLAM. `align` moves the result as a whole, which
leaves its shape alone; `correct` also bends the path a little, slowly along
the drive, where good GPS shows drift.
"""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from .trajectory import Trajectory

A, E2 = 6378137., 6.69437999014e-3  # WGS84


@dataclass
class GpsTrack:
    time: np.ndarray  # s, on the clock of its file
    position: np.ndarray  # m east, north, up from `origin`; up is NaN without altitude
    origin: tuple = None  # latitude, longitude, altitude; None for simulated local metres


def to_local(latitude, longitude, altitude=None):
    """East, north, up in metres around the median position; fine within a few km."""
    lat, lon = np.asarray(latitude, float), np.asarray(longitude, float)
    alt = np.full(len(lat), np.nan) if altitude is None else np.asarray(altitude, float)
    known = np.isfinite(alt)
    origin = float(np.median(lat)), float(np.median(lon)), float(np.median(alt[known])) if known.any() else None
    s = np.sin(np.radians(origin[0]))
    w = 1-E2*s*s
    north, east = A*(1-E2)/w**1.5, A/np.sqrt(w)*np.cos(np.radians(origin[0]))
    up = alt-(origin[2] or 0.)
    return np.c_[np.radians(lon-origin[1])*east, np.radians(lat-origin[0])*north, up], origin


def read_gps(path):
    """csv or h5 with time, lat, lon and optionally alt; or gnss.npz from the simulator."""
    path = Path(path)
    names = dict(time=("time", "timestamp", "unix_time"), lat=("lat", "latitude"), lon=("lon", "longitude"), alt=("alt", "altitude", "height"))
    if path.suffix == ".npz":
        with np.load(path) as d:
            # Two antennas: use their middle, as the simulator's offset does.
            return GpsTrack(np.asarray(d["timestamp"], float), np.asarray(d["position"], float).mean(1))
    if path.suffix in (".h5", ".hdf5"):
        try:
            import h5py
        except ImportError:
            raise ImportError("reading .h5 needs the h5py package; or export time, lat and lon to a .csv file") from None
        with h5py.File(path) as f:
            columns = {k.lower(): np.asarray(f[k], float).ravel() for k in f if hasattr(f[k], "shape")}
    elif path.suffix == ".csv":
        table = np.genfromtxt(path, delimiter=",", names=True, dtype=float)
        columns = {k.lower(): np.atleast_1d(table[k]) for k in table.dtype.names}
    else:
        raise ValueError(f"unknown GPS file type {path.suffix}; use csv, h5 or npz")
    data = {k: next((columns[n] for n in options if n in columns), None) for k, options in names.items()}
    if any(data[k] is None for k in ("time", "lat", "lon")):
        raise ValueError(f"GPS file needs time, lat and lon; found {', '.join(columns)}")
    good = np.isfinite(data["time"]) & np.isfinite(data["lat"]) & np.isfinite(data["lon"]) & ((data["lat"] != 0) | (data["lon"] != 0))
    _, index = np.unique(data["time"][good], return_index=True)
    if len(index) < 3:
        raise ValueError("fewer than three valid GPS positions")
    pick = [None if data[k] is None else data[k][good][index] for k in ("time", "lat", "lon", "alt")]
    position, origin = to_local(*pick[1:])
    return GpsTrack(pick[0], position, origin)


def antenna_path(trajectory, antenna):
    """Seconds since the first frame, and antenna positions in the map."""
    pose = trajectory.pose
    return (trajectory.time_ns-trajectory.time_ns[0])*1e-9, pose[:, :3, 3]+pose[:, :3, :3]@np.asarray(antenna, float)


def _at(times, values, query):
    return np.column_stack([np.interp(query, times, v) for v in values.T])


def _fit(path, gps):
    """Heading and shift that place the path on GPS, resistant to outliers."""
    weight = np.ones(len(path))
    for _ in range(10):
        a, b = np.average(path[:, :2], axis=0, weights=weight), np.average(gps[:, :2], axis=0, weights=weight)
        p, g = path[:, :2]-a, gps[:, :2]-b
        yaw = np.arctan2(np.sum(weight*(p[:, 0]*g[:, 1]-p[:, 1]*g[:, 0])), np.sum(weight*np.sum(p*g, axis=1)))
        c, s = np.cos(yaw), np.sin(yaw)
        turn = np.array([[c, -s], [s, c]])
        gap = np.linalg.norm(p@turn.T-g, axis=1)
        weight = 1/np.maximum(gap, max(1.5*np.median(gap), 1e-6))
    known = np.isfinite(gps[:, 2])
    up = np.median(gps[known, 2]-path[known, 2]) if known.any() else 0.
    pose = np.eye(4)
    pose[:2, :2], pose[:3, 3] = turn, np.r_[b-turn@a, up]
    return pose, gap


def _speed(times, xy, at, window=1.):
    """Mean velocity size over a window, which hides GPS noise and position drift."""
    ends = [_at(times, xy[:, :2], at+s*window/2) for s in (-1, 1)]
    return np.linalg.norm(ends[1]-ends[0], axis=1)/window


def _clock_from_speed(t, path, g, position, search):
    """Shift for which both speed patterns agree best, with that correlation."""
    best = -1., 0.
    for shift in np.arange(-search, search+.001, .05):
        at = np.arange(max(t[0], g[0]-shift)+.5, min(t[-1], g[-1]-shift)-.5, .2)
        if len(at) > 25:
            a, b = _speed(t, path, at), _speed(g-shift, position, at)
            if min(a.std(), b.std()) > .05:
                best = max(best, (float(np.corrcoef(a, b)[0, 1]), float(shift)))
    return best


def _spread(gap):
    return dict(median_m=float(np.median(gap)), p95_m=float(np.percentile(gap, 95)), max_m=float(gap.max()))


def align(trajectory, gps, *, clock="search", antenna=(0, 0, 0), search=3., min_distance=2.):
    """Rigid placement of the map on GPS: heading, east, north and, if known, up.

    clock: seconds to add to the time since the first frame to get the time
    since the first GPS sample; "search" finds it within +-search from the
    speed pattern, or from the positions when the speed hardly changes. Both
    recordings must have started at about the same moment.
    Returns the 4x4 map-to-GPS transform and a report.
    """
    t, path = antenna_path(trajectory, antenna)
    g = gps.time-gps.time[0]

    def attempt(shift):
        use = (g-shift >= t[0]) & (g-shift <= t[-1])
        if use.sum() < 10:
            return None
        pose, gap = _fit(_at(t, path, g[use]-shift), gps.position[use])
        return np.mean(np.minimum(gap, 1.)), pose, gap, use
    match = None
    if clock == "search":
        match, shift = _clock_from_speed(t, path, g, gps.position, search)
        clock = shift if match > .9 else clock
    if clock == "search":
        shifts = np.arange(-search, search+.01, .1)
        tried = [(attempt(s), s) for s in shifts]
        tried = [(r[0], s) for r, s in tried if r]
        if not tried:
            raise ValueError("GPS and recording overlap less than 10 samples")
        rough = min(tried)[1]
        clock = min(((attempt(s) or [np.inf])[0], s) for s in np.arange(rough-.1, rough+.101, .02))[1]
    result = attempt(float(clock))
    if result is None:
        raise ValueError("GPS and recording overlap less than 10 samples")
    _, pose, gap, use = result
    extent = float(np.linalg.norm(np.ptp(gps.position[use, :2], axis=0)))
    if extent < min_distance:
        raise ValueError(f"GPS moves only {extent:.1f} m; heading cannot be found from standing still")
    steps = np.linalg.norm(np.diff(gps.position[use, :2], axis=0), axis=1).sum()
    return pose, dict(samples=int(use.sum()), clock_shift_s=float(clock), speed_match=None if match is None or match < 0 else match,
                      gps_extent_m=extent, gps_path_m=float(steps),
                      heading_deg=float(np.degrees(np.arctan2(pose[1, 0], pose[0, 0]))), distance_to_gps=_spread(gap),
                      height_used=bool(np.isfinite(gps.position[use, 2]).any()))


def moved(trajectory, transforms):
    """Trajectory with one map transform per frame, or one for all."""
    transforms = np.broadcast_to(transforms, (len(trajectory), 4, 4))
    return Trajectory(trajectory.frame_id, trajectory.column_time_ns, [m@p for m, p in zip(transforms, trajectory.column_pose)])


def correct(trajectory, gps, clock, *, antenna=(0, 0, 0), sigma=.03, drift=.01, drift_deg=.1, knot=1.):
    """Bend an aligned trajectory slowly towards GPS, in the horizontal plane only.

    Unknown are a small shift and turn once per `knot` metres driven. `sigma` is
    the GPS error in m; `drift` and `drift_deg` are the expected SLAM drift
    (m and degrees per square root of metre). Large GPS errors lose their pull.
    Returns one transform per frame and a report.
    """
    t, path = antenna_path(trajectory, antenna)
    g = gps.time-gps.time[0]-clock
    use = (g >= t[0]) & (g <= t[-1])
    g, target = g[use], gps.position[use, :2]
    along = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    n = max(int(np.ceil(along[-1]/knot))+1, 2)
    knots = np.linspace(0, max(along[-1], 1e-3), n)
    step = np.sqrt(knots[1]-knots[0])
    where = _at(t, path, g)[:, :2]
    # Position of the path at each knot; turns act around these.
    anchor = _at(along+np.arange(len(along))*1e-9, path[:, :2], knots)
    way = np.diff(anchor, axis=0)

    def spread(x, s):
        d = np.column_stack([np.interp(s, knots, v) for v in x.reshape(3, n)])
        return d[:, :2], d[:, 2], _at(knots, anchor, s)

    def placed(points, s, x):
        shift, turn, centre = spread(x, s)
        q, c, si = points-centre, np.cos(turn), np.sin(turn)
        return np.c_[c*q[:, 0]-si*q[:, 1], si*q[:, 0]+c*q[:, 1]]+centre+shift
    at = np.interp(g, t, along)
    # GPS errors last for a while, so more than one sample per second adds nothing.
    each = np.sqrt(min(1., (g[-1]-g[0]+1)/len(g)))

    def cost(x):
        d = x.reshape(3, n)
        gap = (placed(where, at, x)-target)/sigma
        size = np.linalg.norm(gap, axis=1)
        # Quadratic near zero, linear beyond about two sigma.
        pull = np.sqrt(8*(np.sqrt(1+(size/2)**2)-1))/np.maximum(size, 1e-9)
        # Where the path is turned, the shift has to follow along the way.
        mean = (d[2, 1:]+d[2, :-1])/2
        follow = np.c_[np.cos(mean)*way[:, 0]-np.sin(mean)*way[:, 1], np.sin(mean)*way[:, 0]+np.cos(mean)*way[:, 1]]-way
        return np.concatenate([(gap*pull[:, None]*each).ravel(), ((np.diff(d[:2], axis=1).T-follow)/(drift*step)).ravel(),
                               np.diff(d[2])/(np.radians(drift_deg)*step)])
    x = least_squares(cost, np.zeros(3*n), x_scale="jac", max_nfev=50).x
    shift, turn, centre = spread(x, along)
    out = np.tile(np.eye(4), (len(trajectory), 1, 1))
    c, s = np.cos(turn), np.sin(turn)
    out[:, 0, 0], out[:, 0, 1], out[:, 1, 0], out[:, 1, 1] = c, -s, s, c
    out[:, :2, 3] = centre+shift-np.einsum("nij,nj->ni", out[:, :2, :2], centre)
    size = np.linalg.norm(antenna_path(moved(trajectory, out), antenna)[1]-path, axis=1)
    return out, dict(distance_to_gps_before=_spread(np.linalg.norm(where-target, axis=1)),
                     distance_to_gps_after=_spread(np.linalg.norm(placed(where, at, x)-target, axis=1)),
                     largest_correction_m=float(size.max()), assumed=dict(gps_sigma_m=sigma, drift_m=drift, drift_deg=drift_deg))
