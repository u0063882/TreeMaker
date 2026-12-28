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
NOISE_MODELS = ("constant", "measured")


def range_sigma(ranges, noise="constant", jitter_mm=10.):
    """Standard deviation of range noise in metres.

    constant gives jitter_mm at every range; measured grows with range (m).
    """
    if noise not in NOISE_MODELS:
        raise ValueError("unknown noise model")
    if noise == "constant":
        if not np.isfinite(jitter_mm) or jitter_mm < 0:
            raise ValueError("invalid range jitter")
        return jitter_mm/1000
    floor, growth = MEASURED_NOISE
    return np.hypot(floor, growth*np.asarray(ranges, dtype=float))/1000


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
