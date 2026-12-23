# TreeMaker

Procedural synthetic orchard geometry and labelled LiDAR simulation for GreenSpray research. The current working baseline is a mature leafless Conference pear orchard, with chandelier architecture as the most developed training system.

## Current capabilities
- Seeded statistical permanent wood and fruiting branches, continuous tapered branch tubes, irregular trunks and optional bark detail.
- Multi-row orchards with planting variation, uneven terrain, grass alleys and configurable 1 m bare-soil strips, bamboo, trellis wires and posts separating groups of four trees.
- Labelled VTP meshes and stationary OS0-128 first-hit point clouds, with optional sensor-specific beam angles and acquisition window.
- Embree CPU ray tracing (default stationary backend) and Numba alternative; height-based point-cloud visualization and benchmark timings.

The chandelier orchard and stationary Embree scan have been confirmed working by the project user on Windows. Spindle and V-hedge are provisional. The earlier rule-based and packaged prototypes remain available; the active Python scripts are in experimental/, backed by the consolidated architecture, geometry, scene and lidar subpackages in src/treemaker/.

- SDK-validated Ouster beam origins and sensor-frame projection for the project Rev7 metadata.
- Optional stochastic range noise, finite angular footprint and provisional material-dependent detection; interactive 3D frame playback.

## Installation
Python 3.11 recommended. From a terminal:
```bash
git clone https://github.com/u0063882/TreeMaker.git
cd TreeMaker
conda create -n treemaker python=3.11 pip -y
conda env config vars set PYTHONNOUSERSITE=1 -n treemaker
conda activate treemaker
python -m pip install -r requirements.txt
python -m pip install -e . --no-deps
python -m pip check
```
Alternatively use a Python 3.11 virtual environment and the same pip commands. Dependencies are compatibility ranges, not a tested lockfile. Record pip freeze for reproducibility.

## Quick start
From the repository root:
```bash
cd experimental
python statistical_orchard.py --bark
python stationary_scan.py
```
The first command generates an 8 x 8 orchard and opens PyVista; close the viewer before running the scanner. The scanner loads orchard_8x8.vtp and its JSON sidecar. It defaults to a level sensor 2 m above local terrain in the central alley. By default it uses experimental/default_os0.json, an editable synthetic OS0-like configuration. Use --idealized for the previous uniform radial model.

For a local Ouster metadata JSON:
```bash
python stationary_scan.py --calibration path/to/metadata.json
```
Metadata supplies beam angles, beam origins, lidar-to-sensor transform, native column count and acquisition window. Use --full-azimuth to override the window, --yaw to change orientation, --backend numba for the alternative backend, and --no-show for headless benchmarking.

For a smaller orchard use --rows 2 --count 3 --output small.vtp on the generator and --scene small.vtp on the scanner. Reopen an existing orchard with python statistical_orchard.py --load orchard_8x8.vtp.

For a material-aware stationary sequence (use the same scene and calibration throughout):
```bash
python stationary_scan.py --output stationary_calibrated --no-show
python footprint_scan.py --materials --output footprint_materials
python scan_viewer.py footprint_materials
```
Optical parameters are uncalibrated placeholders; grass is a terrain surface material, not blade geometry. See the experimental README for details.

## Research conventions
Metres; X along row, Y across row, Z up. Tree-local branch IDs must be paired with tree IDs. Supports and ground are separate from tree wood. Meshes are overlapping continuous branch tubes, not watertight unions. Preserve face order and labels when tracing.

Morphology is informed by qualitative orchard imagery and user-authorized aggregate manual circumference measurements, plus engineering priors. Do not reconstruct individual reference trees or tune against reserved real scans, labels or test performance. Keep real acquisition files private and split synthetic datasets by underlying tree identity. Sensor metadata may inform acquisition geometry; this does not establish optical fidelity.

## Documentation and development
- [Active workflow and technical limitations](experimental/README.md)
- [Current roadmap](TODO.md)
- [Agent instructions](AGENTS.md)
- [Original design specification (historical)](ideas.md)
- [Orchard background](docs/orchard_background.md)

Run python -m pytest from the root. The user confirmed 23 tests passing on Windows after package migration and environment isolation. Analytical backend agreement, statistical generation and scene labels are covered; representative full-orchard backend agreement and physical optical calibration remain open. The user subsequently confirmed SDK projection validation and stationary stochastic, footprint, material, grass and playback workflows. A fresh full test run is still needed. Moving acquisition now supports per-column poses and timestamps; next priorities are motion validation and viewer coloring. See [repository layout](docs/repository_layout.md).

## Repeatable moving experiments (PowerShell)

Run from `experimental/` with the treemaker environment activated. Generate the shared orchard once (or reuse it if already generated with the current 6 m terrain margin):

```powershell
python statistical_orchard.py --output orchard_grass.vtp --no-show
```

Straight drive, default single GPS and 180-degree side-looking acquisition:

```powershell
python multisensor_scan.py --scene orchard_grass.vtp --duration 5 --yaw 90 --terrain-following --output outputs/straight_180
python scan_viewer.py outputs/straight_180
```

Headland U-turn, observing the same central tree row from both sides (the current tested mounting orientation is +90 degrees):

```powershell
python multisensor_scan.py --scene orchard_grass.vtp --trajectory turn_example.yaml --yaw 90 --terrain-following --output outputs/headland_180
python scan_viewer.py outputs/headland_180
```

Full-azimuth comparison and moving optical experiment:

```powershell
python multisensor_scan.py --trajectory turn_example.yaml --full-azimuth --terrain-following --output outputs/headland_360
python multisensor_scan.py --trajectory turn_example.yaml --yaw 90 --terrain-following --mode optical --samples 16 --output outputs/headland_optical
python scan_viewer.py outputs/headland_optical
```

Dual GPS comparison:

```powershell
python multisensor_scan.py --trajectory turn_example.yaml --terrain-following --gnss-mode dual --output outputs/headland_dual
python scan_viewer.py outputs/headland_dual
```

Omit --full-azimuth for the metadata-defined approximately 180-degree window. --yaw changes the fixed sensor mount, not vehicle heading. The turn example automatically positions the vehicle beyond the row ends and uses half the row spacing as turn radius. Regenerate older orchards if the terrain-margin check fails. The current path is not collision-checked. The default segmented trajectory now uses continuous speed ramps between moving segments and 0.12 s temporal smoothing of position and heading; this latest change still needs runtime and IMU validation. Smoothing slightly modifies the nominal path and may soften explicit stop boundaries.

Modes: ideal (default geometric first hit), footprint (stochastic angular sub-rays), optical (footprint plus provisional material response). Vehicle mounts, vibration, wheelbase, track width and sensor rates are editable in vehicle.yaml. Terrain following is a smoothed four-wheel ground-height approximation, not suspension dynamics. Single GNSS is default; dual and disabled are optional. Moving outputs include per-column poses and timestamps, world/sensor/deskewed XYZ, semantic labels, IMU, GNSS, sensor and vehicle trajectories, and metadata. Viewer: Space play/pause, arrows step, R reset; optional --scene overlay. GNSS is local metric, not geodetic; optical and navigation noise are not physically calibrated.

## Managing generated outputs

Use a fresh empty output directory per run. Prefer outputs/ for disposable moving and optical sequences; keep orchard VTP and matching JSON sidecars, source files, YAML and private calibration separately. From experimental/, preview and remove the dedicated output directory when no results need retaining:

```powershell
Remove-Item -LiteralPath .\outputs -Recurse -WhatIf
# After checking the preview:
Remove-Item -LiteralPath .\outputs -Recurse
```

This permanently removes all contents of outputs, including NPZ, GIF and metadata files. Older experiment folders outside outputs must be reviewed individually before deletion. Standalone stationary NPZ/VTP exports are separate. Do not delete the experimental directory or private calibration. Never commit generated datasets or private sensor metadata.
