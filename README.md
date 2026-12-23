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

Run python -m pytest from the root. The user confirmed 23 tests passing on Windows after package migration and environment isolation. Analytical backend agreement, statistical generation and scene labels are covered; representative full-orchard backend agreement and physical optical calibration remain open. The user subsequently confirmed SDK projection validation and stationary stochastic, footprint, material, grass and playback workflows. A fresh full test run is still needed. Next priority: calibrated moving acquisition with per-column poses and timestamps. See [repository layout](docs/repository_layout.md).

## Editable sensor configuration and moving acquisition

The tracked experimental/default_os0.json is synthetic, not factory calibration or complete SDK metadata. Edit or copy it to change beam geometry, columns, frequency and acquisition window; --calibration selects an alternative file. Use identical geometry for stationary references and subsequent optical experiments. validate_ouster.py still requires genuine SDK-compatible metadata.

From experimental/:
```bash
python multisensor_scan.py --gnss-mode dual --output moving_dual
python scan_viewer.py moving_dual
```
Use --gnss-mode single for one antenna, --gnss-offset for the lever arm or dual beam centre, --baseline-length and --baseline-direction for the rigid dual baseline. Choose a new empty output directory for each run. Moving acquisition currently uses geometric first hits, local metric GNSS, provisional IMU/GNSS noise and optional sinusoidal vibration. It is not yet a validated physical navigation model.
