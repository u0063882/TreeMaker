"""Checks that do not need a surveyed trajectory. None of them changes a pose."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from .mapping import height_above_ground, thin
from .trajectory import errors


def fifth_of_pixels(h, w):
    """Fixed 20 % of the pixels, spread over beams and columns."""
    row, col = np.indices((h, w))
    return (row+3*col) % 5 == 0


def half_of_beams(half):
    """Hide every other beam, to compare two runs on different measurements."""
    return lambda h, w: np.broadcast_to((np.arange(h) % 2 == half)[:, None], (h, w))


class HiddenPoints:
    """Do returns hidden from SLAM still line up between frames?

    Distance from a sample of hidden points to all hidden points `gap` frames
    earlier, capped at 10 cm. Depends on point density: compare runs, not sensors.
    """

    def __init__(self, gap=5, points=1000, max_range=8.):
        self.gap, self.points, self.max_range, self.frames = gap, points, max_range, []

    def __call__(self, scan, xyz, valid, hidden):
        self.frames.append(xyz[valid & hidden & (scan.field("RANGE") < self.max_range*1000)].astype(np.float32))

    def _sample(self, p):
        p = p[thin(p, .06)]
        return p[np.linspace(0, len(p)-1, min(self.points, len(p))).astype(int)]

    def move(self, transforms):
        """Same points after a correction with one map transform per frame."""
        out = HiddenPoints(self.gap, self.points, self.max_range)
        out.frames = [(p@m[:3, :3].T+m[:3, 3]).astype(np.float32) for p, m in zip(self.frames, transforms)]
        return out

    def revisit(self, apart=100, near=.06, samples=40000):
        """Distance to the nearest hidden point of a clearly other moment, for standing things.

        apart: frames. Pairs further than `near` are left out, so compare runs only.
        """
        keep = [p[height_above_ground(p.astype(float), cell=1.) > .25] if len(p) else p for p in self.frames]
        frame = np.repeat(np.arange(len(keep)), [len(p) for p in keep])
        if len(keep) <= apart or not len(frame):
            return None
        points = np.concatenate(keep)
        pick = np.random.default_rng(0).choice(len(points), min(samples, len(points)), replace=False)
        d, i = cKDTree(points).query(points[pick], k=60, distance_upper_bound=near, workers=4)
        inside = np.isfinite(d)
        other = inside & (np.abs(frame[np.where(inside, i, 0)]-frame[pick][:, None]) > apart)
        some = other.any(1)
        if some.sum() < 100:
            return None
        d = d[some, other[some].argmax(1)]
        return dict(share_found=float(some.mean()), median_m=float(np.median(d)), p75_m=float(np.percentile(d, 75)))

    def result(self):
        d = [cKDTree(a).query(self._sample(b))[0] for a, b in zip(self.frames, self.frames[self.gap:]) if min(len(a), len(b)) > 30]
        if not d:
            return None
        return dict(rms_m=float(np.sqrt(np.mean([np.mean(np.minimum(x, .1)**2) for x in d]))),
                    within_10cm=float(np.mean([np.mean(x < .1) for x in d])))


def gyro_check(trajectory, imu, window=1.):
    """Compare SLAM rotation with the gyroscope, which constant-velocity SLAM ignores.

    A constant gyro offset is estimated and removed. Errors are per window.
    """
    if imu is None:
        return None
    t = trajectory.time_ns
    use = (imu.time_ns >= t[0]) & (imu.time_ns <= t[-1])
    if use.sum() < 10:
        return None
    seconds = (imu.time_ns-t[0])*1e-9
    dt = np.diff(seconds)
    mean = (imu.gyro[1:]+imu.gyro[:-1])/2
    r = Rotation.from_matrix(trajectory.pose[:, :3, :3])
    frame_s = (t-t[0])*1e-9
    starts = np.arange(0, frame_s[-1]-window, window)
    i, j = np.searchsorted(frame_s, starts), np.searchsorted(frame_s, starts+window)
    keep = (seconds[0] <= frame_s[i]) & (seconds[-1] >= frame_s[np.minimum(j, len(t)-1)]) & (j < len(t))
    i, j = i[keep], j[keep]
    if not len(i):
        return None
    slam = (r[i].inv()*r[j]).as_rotvec()

    def integrate(bias):
        out = []
        for a, b in zip(frame_s[i], frame_s[j]):
            step = np.clip(np.minimum(seconds[1:], b)-np.maximum(seconds[:-1], a), 0, dt)
            q = Rotation.identity()
            for v in ((mean-bias)*step[:, None])[step > 0]:
                q = q*Rotation.from_rotvec(v)
            out.append(q.as_rotvec())
        return np.array(out)

    span = (frame_s[j]-frame_s[i])[:, None]
    bias = np.median((integrate(np.zeros(3))-slam)/span, axis=0)
    error = np.degrees((Rotation.from_rotvec(integrate(bias)).inv()*Rotation.from_rotvec(slam)).magnitude())
    return dict(windows=len(i), window_s=window, rms_deg=float(np.sqrt(np.mean(error**2))), max_deg=float(error.max()),
                gyro_offset_deg_s=np.degrees(bias).tolist())


def agreement(first, second):
    """Difference between two runs on different beams: repeatability, not accuracy."""
    return errors(first, second)
