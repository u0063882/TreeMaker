import numpy as np

def unit(v):
    return v / np.linalg.norm(v)

def grow_line(origin, direction, length, step, rng, curvature=.12, upward=.04, half_width=None):
    """Incremental correlated directional perturbations; optional soft wall."""
    n = max(2, int(np.ceil(length/step)))
    ds = length/n
    p = np.asarray(origin, dtype=float).copy()
    d = unit(np.asarray(direction, dtype=float))
    points = [p.copy()]
    noise = np.zeros(3)
    for _ in range(n):
        noise = .8*noise + .2*rng.normal(size=3)
        bias = np.array([0., 0., upward])
        if half_width is not None:
            bias[1] -= .45*p[1]/half_width
        d = unit(d + curvature*noise + bias)
        p = p + ds*d
        points.append(p.copy())
    return np.array(points)

def taper(points, base, tip_fraction=.2):
    return base*np.linspace(1., tip_fraction, len(points))**1.1
