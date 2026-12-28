"""Preset loading and geometry specific to V-hedge and spindle training."""
from pathlib import Path
import numpy as np
import yaml
from scipy.interpolate import PchipInterpolator

PRESETS = Path(__file__).parent/"presets"


def load_preset(name, *, v_opening=None, scaffolds=None, leader_height=None):
    """Load a packaged preset, apply overrides and resolve dependent geometry."""
    cfg = yaml.safe_load((PRESETS/f"{name}.yaml").read_text())
    if leader_height is not None:
        if not np.isfinite(leader_height) or not 1.8 <= leader_height <= 5:
            raise ValueError("leader height must be between 1.8 and 5 m")
        cfg["height"] = float(leader_height)
    if v_opening is not None:
        if "v_system" not in cfg:
            raise ValueError("V opening applies only to v_hedge")
        cfg["v_system"]["opening"] = float(v_opening)
    if scaffolds is not None:
        if "spindle" not in cfg:
            raise ValueError("scaffold count applies only to spindle")
        cfg["spindle"]["scaffolds"] = [int(x) for x in scaffolds]
    if "v_system" in cfg:
        _resolve_v(cfg)
    if "spindle" in cfg:
        lo, hi = cfg["spindle"]["scaffolds"]
        if not 2 <= lo <= hi <= 6:
            raise ValueError("scaffold range must lie within 2 to 6")
    return cfg


def _resolve_v(cfg):
    """Derive leader control points and trellis from one V geometry.

    Each side follows the plane |y| = opening/2 * z/height, which posts, wires
    and bamboo share. Leaders spread from the stem, then join that plane.
    Posts form V frames with a crossbeam; bamboo poles stand in the soil.
    """
    v, height, fork = cfg["v_system"], cfg["height"], cfg["fork"]
    opening, spacing = v["opening"], v["leader_spacing"]
    if not np.isfinite([opening, spacing]).all() or not .6 <= opening <= 2.4 or spacing <= 0:
        raise ValueError("V opening must be between 0.6 and 2.4 m, spacing positive")
    slope = opening/2/height
    wire_gap = v["bamboo_radius"]+.004
    angle = np.arctan(slope)
    frac = np.array([0, .05, .15, .30, .60, 1.])
    along = np.array([0, .60, 1., 1.05, 1., 1.])
    join = np.array([0, .45, .85, 1., 1., 1.])
    across = join*slope*(fork+frac*(height-fork))
    axes, bamboo, wires, posts = [], [], [], []
    trellis = cfg["supports"]["trellis"]
    gap = .040  # supports sit just outside the leader plane
    for side in (-1, 1):
        for end in (-1, 1):
            x = end*spacing/2
            axes.append(dict(role="leader", attach=v["attach"], jitter=v["jitter"],
                controls=np.column_stack([x*along, side*across, frac]).tolist()))
            foot, top = -.05, height-.05
            bamboo.append(dict(start=[x, side*(slope*foot+gap), foot],
                               end=[x, side*(slope*top+gap), top],
                               radius=v["bamboo_radius"], foot_jitter=v["bamboo_foot_jitter"]))
        for z in trellis["wire_heights"]:
            wires.append(dict(z=z, y=side*(slope*z+gap+wire_gap)))
        # Posts stand outside the wires instead of intersecting them.
        shift = gap+wire_gap+trellis["post_radius"]+.004
        top = trellis["post_height"]
        posts.append([[side*shift, -.05], [side*(slope*top+shift), top]])
    beam = v["crossbeam_height"]
    reach = slope*beam+shift+.10
    posts.append([[-reach, beam], [reach, beam]])
    cfg["architecture"]["framework"] = axes
    cfg["supports"]["bamboo"] = bamboo
    trellis.update(wires=wires, posts=posts)
    v["inclination_deg"] = float(np.degrees(angle))


def _limb(origin, azimuth, reach, rise, rng, sag, wander):
    """Gently curved limb; reach is horizontal, rise is the initial angle."""
    u = np.linspace(0, 1, max(8, int(np.ceil(reach/.02))+1))
    side = wander*reach*(rng.normal()*u**2+rng.normal()*np.sin(np.pi*u)*.5)
    along = reach*u
    z = reach*np.tan(rise)*(u-sag*u**2)
    # Kinks from past pruning cuts: smooth irregular deviations, zero at the base.
    knots = np.linspace(0, 1, max(4, int(np.ceil(reach/.12))+1))
    kinks = np.vstack([np.zeros(2), rng.normal(0, .35*wander*reach, (len(knots)-1, 2))])
    kinks = PchipInterpolator(knots, kinks)(u)
    side = side+kinks[:, 0]
    z = z+kinks[:, 1]
    c, s = np.cos(azimuth), np.sin(azimuth)
    return origin+np.column_stack([c*along-s*side, s*along+c*side, z])


def _ellipse(azimuth, rx, ry):
    return 1/np.hypot(np.cos(azimuth)/rx, np.sin(azimuth)/ry)


def _attachment(branches, z):
    """Index of trunk or leader and nearest centreline node at height z."""
    parent = 0 if z <= branches[0]["points"][-1, 2] else 1
    return parent, int(np.argmin(np.abs(branches[parent]["points"][:, 2]-z)))


def crook(points, cfg, rng):
    """Horizontal irregularity from repeated heading cuts, zero at the base."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    knots = np.linspace(cfg["start"], s[-1], max(3, int((s[-1]-cfg["start"])/cfg["step"])+1))
    shift = np.cumsum(rng.normal(0, cfg["walk"], (len(knots), 2)), axis=0)
    shift += rng.normal(0, cfg["wobble"], shift.shape)
    shift[0] = 0
    knots, shift = np.r_[0, knots], np.vstack([np.zeros(2), shift])
    out = points.copy()
    out[:, :2] += PchipInterpolator(knots, shift, axis=0)(s)
    return out


def spindle_scaffolds(branches, cfg, rng):
    """Low permanent scaffolds: two along the row first, others fill gaps."""
    lo, hi = cfg["scaffolds"]
    n = int(rng.integers(lo, hi+1))
    zlo, zhi = cfg["scaffold_heights"]
    # Row-oriented pair first, as measured left and right; then across the row.
    heights = rng.permutation(zlo+(np.arange(n)+rng.uniform(.15, .85, n))*(zhi-zlo)/n)
    azimuths = np.deg2rad(np.array([180, 0, 90, 270, 45, 225])[:n]+rng.normal(0, 12, n))
    azimuths = azimuths*rng.choice([-1, 1])+rng.choice([0, np.pi])
    out = []
    for z, phi in zip(heights, azimuths):
        parent, k = _attachment(branches, z)
        reach = _ellipse(phi, *cfg["scaffold_reach"])*rng.uniform(.82, 1.12)
        points = _limb(branches[parent]["points"][k], phi, reach,
            np.deg2rad(rng.uniform(*cfg["scaffold_rise_deg"])), rng, rng.uniform(.0, .45), .085)
        out.append(dict(points=points, role="scaffold", parent=parent))
    return out


def spindle_laterals(branches, cfg, rng):
    """Renewable fruiting laterals on the leader, shortening towards the top."""
    leader = branches[1]
    top = leader["points"][-1, 2]
    start, stop = cfg["lateral_heights"][0], cfg["lateral_heights"][1]*top
    z = start+rng.uniform(0, .08)
    phi = rng.uniform(0, 2*np.pi)
    rx, ry = cfg["scaffold_reach"]
    out = []
    while z < stop:
        k = int(np.argmin(np.abs(leader["points"][:, 2]-z)))
        f = np.clip((z-start)/(stop-start), 0, 1)
        length = np.interp(f, [0, 1], cfg["lateral_lengths"])*rng.uniform(.75, 1.15)
        length *= _ellipse(phi, 1, .5+.5*ry/rx)
        radius = min(np.interp(f, [0, 1], [.011, .006])*rng.uniform(.8, 1.2), .6*leader["radii"][k])
        points = _limb(leader["points"][k], phi, length,
            np.deg2rad(rng.uniform(*cfg["lateral_rise_deg"])), rng, rng.uniform(-.2, .7), .20)
        out.append(dict(points=points, radii=np.linspace(radius, .4*radius, len(points)),
                        role="fruiting_branch", parent=1, carrier=True))
        phi += 2.39996+rng.normal(0, .3)
        z += rng.uniform(*cfg["lateral_spacing"])
    return out
