"""Phenomenological stationary measurement noise; not an optical model."""
import numpy as np

PROFILES = {
    "rev7": {"precision_mm": (8.,40.), "jitter_mm": 10.},
    "rev8": {"precision_mm": (2.5,15.), "jitter_mm": 4.},
    "ideal": {"precision_mm": (0.,0.), "jitter_mm": 0.},
}

# Range noise fitted to ground and low wood in seven stationary OS0-128 winter
# scans, 1.4-20 m: floor in mm and growth in mm per metre. One field, one day;
# larger ranges are extrapolated. See docs/orchard_background.md.
MEASURED_NOISE = (5.3, 1.3)
# Noise from received light, fitted to the same seven scans: floor in mm and
# growth in mm per metre at 1 % reflectivity (scale of 100 = white surface).
SIGNAL_NOISE = (3.75, 5.47)
NOISE_MODELS = ("constant", "measured", "signal")
# Spread between the constant range offsets of single beams, mm; one moving
# drive with one sensor. See docs/slam.md.
MEASURED_BEAM_OFFSET = 1.2


def range_sigma(ranges, noise="constant", jitter_mm=10., reflectivity=None):
    """Standard deviation of range noise in metres.

    constant gives jitter_mm at every range; measured grows with range (m);
    signal also grows as less light returns: sqrt(a^2 + b^2 r^2 / reflectivity),
    with the reflectivity in percent that the whole beam seems to have.
    """
    if noise not in NOISE_MODELS:
        raise ValueError("unknown noise model")
    if noise == "constant":
        if not np.isfinite(jitter_mm) or jitter_mm < 0:
            raise ValueError("invalid range jitter")
        return jitter_mm/1000
    if noise == "signal":
        if reflectivity is None:
            raise ValueError("signal noise requires reflectivity")
        floor, growth = SIGNAL_NOISE
        # Reflectivity below 0.5 % was not measured.
        return np.hypot(floor, growth*np.asarray(ranges, dtype=float)/np.sqrt(np.maximum(reflectivity, .5)))/1000
    floor, growth = MEASURED_NOISE
    return np.hypot(floor, growth*np.asarray(ranges, dtype=float))/1000


def beam_offsets(rings, spread_mm, seed=42):
    """Constant range offset of every beam in metres; a property of one sensor."""
    if not np.isfinite(spread_mm) or spread_mm < 0:
        raise ValueError("invalid beam offset")
    rng = np.random.default_rng(np.random.SeedSequence([seed, 4]))
    return rng.normal(0, spread_mm/1000, rings)


def perturb(reference, directions, *, jitter_mm, dropout, seed, frame,
            quantization_mm=1., min_range=.5, max_range=50.):
    """Perturb reported ranges along calibrated world-frame unit directions."""
    r = np.asarray(reference["true_range"])
    d = np.asarray(directions)
    if d.shape != (len(r),3) or not np.allclose(np.linalg.norm(d,axis=1),1):
        raise ValueError("expected unit ray directions")
    if not np.isfinite([jitter_mm,dropout,quantization_mm,min_range,max_range]).all() or jitter_mm<0 or quantization_mm<0 or not 0<=dropout<=1 or not 0<=min_range<max_range:
        raise ValueError("invalid noise parameters")
    rng=np.random.default_rng(np.random.SeedSequence([seed,frame]))
    measured=r+rng.normal(0,jitter_mm/1000,len(r))
    if quantization_mm:
        step=quantization_mm/1000
        measured=np.round(measured/step)*step
    keep=(rng.random(len(r))>=dropout)&(measured>=min_range)&(measured<=max_range)
    keys=("xyz","xyz_sensor","range","true_range","face_id","ring","column",
          "tree_id","branch_id","organ_type","support_id")
    out={k:np.asarray(reference[k])[keep].copy() for k in keys if k in reference}
    out["xyz"]=reference["xyz"][keep]+d[keep]*(measured[keep]-reference["range"][keep])[:,None]
    out.pop("xyz_sensor",None)
    out["range"]=measured[keep]
    out["range_image"]=np.full_like(reference["range_image"],np.nan,dtype=float)
    out["range_image"][out["ring"],out["column"]]=out["range"]
    out["reference_index"]=np.flatnonzero(keep)
    out["frame_id"]=frame
    return out
