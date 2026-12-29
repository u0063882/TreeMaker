# Experimental TreeMaker — active orchard and LiDAR workflow

Install root requirements in an isolated Python 3.11 environment as described in the root README. Run commands from experimental/.

## Generate and inspect
```bash
python statistical_orchard.py --bark
python statistical_orchard.py --load orchard_8x8.vtp
```
Default 8 rows x 8 trees, 3.5 m row spacing, 1.5 m tree spacing, seed 42, chandelier. Use --preset spindle (central leader, 3-4 low scaffolds, one stake per tree, no wires) or --preset v_hedge (four leaders in two inclined planes, 3.2 x 1.0 m, V frames every six trees). Tree spacing, row spacing and post interval default to the preset. Spindle stakes and V frames, including crossbeams, are labelled post. --scaffolds MIN MAX sets the spindle scaffold count, --v-opening the distance between V planes at the leader tops, and --leader-height the nominal leader top. V posts, wires and bamboo follow the opening and height. Older spindle and V-hedge orchards cannot be reproduced from their seed. --rows, --count, --tree-spacing, --row-spacing, --seed, --output, --preview, --framework-only, --no-show, --no-supports and --no-ground control generation. Preview reduces mesh detail. Bark is optional. Ground amplitude defaults to 0.08 m; --ground-amplitude 0 gives flat ground. Planting jitter defaults to +/-0.10 m X, +/-0.05 m Y and row offset +/-0.04 m. --post-every defaults to four trees between posts (six for v_hedge), with end anchors retained. Trees and posts follow local terrain; wires remain straight. Grass covers terrain outside row-centred bare strips (total width 1 m by default); --bare-strip-width changes this and --no-grass restores all-soil terrain. Grass is a surface class, without blades or canopy height.

Tree seeds default to seed+index, so orchards with nearby --seed values share identical trees (seed 42 tree 1 equals seed 43 tree 0). Use --independent-tree-seeds for train/validation/test splits; existing orchards are unaffected.

Outputs: labelled binary VTP and JSON sidecar with generation settings and tree records. Keep both together. Meshes are overlapping continuous tubes, not watertight unions. Statistical diameter priors use aggregate circumference measurements (6 chandelier, 6 spindle, 7 V-hedge trees), not individual reconstructions. Other dimensions and fruiting rules are provisional. Chandelier is most developed.

## Stationary OS0
```bash
python stationary_scan.py --calibration path/to/metadata.json
```
Default scene orchard_8x8.vtp; --scene selects another. Default position is central alley midpoint, 2 m above local ground; --xy X Y and --height override. --yaw defaults to 90 degrees, level sensor. --backend embree (default) or numba; --no-show for benchmarking. --output selects output stem. Default metadata is default_os0.json beside the script: synthetic 128 beams, 2048 columns, 10 Hz, inclusive window 512–1536. Use --idealized for the previous uniform radial geometry. With metadata: beam altitude and azimuth angles, native columns and inclusive column window. --full-azimuth overrides window; --columns supports 512/1024/2048, native resolution required when retaining metadata window. Default range 0.3–50 m, no noise.

The project sensor metadata describes OS0-128, 2048x10 and columns 512–1536 inclusive (131,200 rays). Keep original metadata local. The idealized simulator uses +X azimuth zero and CCW azimuth toward +Y. Calibrated acquisition uses the Ouster clockwise encoder convention, beam origin offsets and lidar-to-sensor transform. validate_ouster.py compares projection against the official SDK XYZLut at 0.5, 1, 5 and 20 m; the user confirmed PASS for their Rev7 metadata with SDK 2.0.0 (optional local dependency). Stationary scans use a fixed pose; moving acquisition now implements per-column timing and poses. Dual returns remain unimplemented. Current yaw aligns the window boundary with the row under simulator conventions; verify physical mounting before claiming calibration fidelity.

Embree uses indexed float32 geometry; Numba uses a median-split BVH. Both return first geometric hits; no beam divergence, reflectivity or optical detection. Prepared scenes can be reused only for unchanged geometry. Preserve face order (Trimesh process=False). Analytical backend agreement is regression-tested; representative full-orchard comparison remains open.

Outputs stationary_scan.vtp and stationary_scan.npz: world and sensor XYZ (NPZ), range and true range, face ID, ring, column, organized range image (NaN for misses/inactive columns), pose, labels and benchmark timings. VTP point colors are displayed by world Z, not semantic truth. Labels: tree_id, branch_id (local to tree), organ_type (index into statistical_orchard.ROLES), support_id; nonapplicable IDs -1. Current statistical pipeline does not export support ownership. Mesh and cloud views are synchronized.

Benchmark reports loading/setup, acceleration build, cold and warm scans, throughput and total elapsed including exports. User-reported Numba baseline: 17,053,656 triangles, 131,200 rays, build 154.48 s, warm 0.34 s, 67,937 returns. User-reported Embree benchmark on the same triangle/ray counts: loading/setup 9.13 s, build 13.46 s, first scan 0.06 s, warm scan 0.06 s, throughput 2,128,464 rays/s, total 23.25 s, 67,937 returns. All semantic class counts match the earlier Numba run; pointwise agreement on the full orchard has not been established. Hardware and peak memory not recorded.

## Stationary stochastic and optical experiments
```bash
python stationary_scan.py --output stationary_calibrated --no-show
python stochastic_scan.py --profile rev7 --output flicker_rev7
python footprint_scan.py --materials --output footprint_materials
python scan_viewer.py footprint_materials
```
Use matching scene and reference via --scene and --reference when using a nondefault orchard. Output directories must be empty. Default sequences contain 20 frames at 10 fps. Viewer controls: Space pause/play, Left/Right step, R reset camera. Optional --scene overlays geometry. The user confirmed these workflows on Windows.

Stochastic profiles use provisional Rev7 10 mm and Rev8 4 mm Gaussian jitter defaults; Rev8 requires its own metadata for sensor-specific geometry. These are engineering settings, not verified datasheet precision curves. Footprint sampling uses 32 Gaussian angular sub-rays by default, 0.35 degree FWHM, 0.05 m range grouping, 0.1 minimum intercepted fraction, 10 mm jitter and 1 mm quantization. Initial beam diameter, waveform and dual returns are not modeled. Candidate samples are chosen uniformly, including misses.

--materials adds diffuse relative signal rho * abs(cos incidence) / range squared, averaged over all sub-rays in the candidate range group. Conditional acceptance probability is S/(S+S0), with --signal-threshold default 0.001. --material-json overrides organ-name reflectance values. Defaults: mature wood 0.30, fruiting wood 0.35, shoots and bamboo 0.45, posts 0.35, wire 0.20, soil 0.25, grass 0.55. All are unmeasured placeholders. Metal specularity and calibrated Ouster reflectivity/signal counts are not modeled. Frame NPZ files include material_reflectance, relative_signal and detection_probability when enabled, alongside geometry and labels. Grass is appended to ROLES; earlier class IDs are unchanged. The viewer colors by height, semantic class, reflectance or log10 relative signal (--color, or M to cycle through the fields stored in the frames).

Return selection: --returns strongest (footprint_scan.py, and multisensor_scan.py in footprint or optical mode) reports the target with the largest signal in the beam instead of a random one, and counts targets filling at least 3 % of it (--min-fraction). It ignores --signal-threshold and gives no flicker from a still sensor. The default stays random. Strongest is closer to real winter OS0 scans; see docs/orchard_background.md.

Range noise: --noise measured (same scripts and modes) uses a standard deviation of sqrt(5.3^2 + (1.3 r)^2) mm at range r in metres, fitted to real winter OS0 scans between 1.4 and 20 m, and ignores --jitter-mm. The default stays constant at --jitter-mm (10 mm).

Closest to a real OS0 (options, off by default): --returns strongest --noise signal --beam-offset-mm 1.2 --merge-depth 0.9, with --mode optical (multisensor_scan.py) or --materials (footprint_scan.py). Weak returns get noisier, beams get their own small offset, and close surfaces in one beam blend into floating points. Labels and true_range stay those of the selected surface. Sources and limits: docs/slam.md.

## Other scripts (legacy or inspection)
- framework_demo.py: rule-based architecture HTML, --full for fruiting branches.
- statistical_framework.py: statistical tree HTML inspection; --full, --count, --preset, --bark, --preview.
- architecture_viewer.py and architecture_editor.py: local manual image overlay/annotation, not calibrated reconstruction.
- demo.py: original single-tree rule-based mesh and scan, --legacy selects overlapping cylinders.
- orchard_demo.py: older multi-tree static scans, --supports optional.
- moving_demo.py: older discrete straight trajectory with frame timestamps, not integrated with statistical orchard; no intra-frame motion.
- growth.py, presets/, meshing.py, supports.py, fruiting_wood.py, lidar.py and trajectory.py are compatibility imports or legacy configuration copies; active implementations and statistical presets live under src/treemaker/.

Keep generated files and private references outside Git. See root TODO.md for current validation and development priorities.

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

Omit --full-azimuth for the metadata-defined approximately 180-degree window. --yaw changes the fixed sensor mount, not vehicle heading. The turn example automatically positions the vehicle beyond the row ends and uses half the row spacing as turn radius. Automatic start height follows the lidar Z offset in vehicle.yaml. Regenerate older orchards if the terrain-margin check fails. The current path is not collision-checked. The default segmented trajectory now uses continuous speed ramps between moving segments and 0.12 s temporal smoothing of position and heading; smoothing fades out at both ends so the vehicle starts and stops at rest without an acceleration spike. Noise-free IMU integration reproduces the trajectory in regression tests. Peak acceleration of the example turn is about 5.6 m/s^2, a property of the speed ramps rather than a measured tractor value. Smoothing slightly modifies the nominal path and may soften explicit stop boundaries.

Modes: ideal (default geometric first hit), footprint (stochastic angular sub-rays), optical (footprint plus provisional material response). Vehicle mounts, vibration, wheelbase, track width and sensor rates are editable in vehicle.yaml. Terrain following is a smoothed four-wheel ground-height approximation, not suspension dynamics. Single GNSS is default; dual and disabled are optional. Moving outputs include per-column poses and timestamps, world/sensor/deskewed XYZ, semantic labels, IMU, GNSS, sensor and vehicle trajectories, and metadata. Viewer: Space play/pause, arrows step, R reset; optional --scene overlay. GNSS is local metric, not geodetic; optical and navigation noise are not physically calibrated.

## Managing generated outputs

Use a fresh empty output directory per run. Prefer outputs/ for disposable moving and optical sequences; keep orchard VTP and matching JSON sidecars, source files, YAML and private calibration separately. From experimental/, preview and remove the dedicated output directory when no results need retaining:

```powershell
Remove-Item -LiteralPath .\outputs -Recurse -WhatIf
# After checking the preview:
Remove-Item -LiteralPath .\outputs -Recurse
```

This permanently removes all contents of outputs, including NPZ, GIF and metadata files. Older experiment folders outside outputs must be reviewed individually before deletion. Standalone stationary NPZ/VTP exports are separate. Do not delete the experimental directory or private calibration. Never commit generated datasets or private sensor metadata.

## SLAM and maps
slam.py estimates the driven path from a real Ouster recording or from a multisensor_scan.py output folder, and writes a point-cloud map, a map image and, with --gif, an animation. Method, results and limits: docs/slam.md.
```powershell
python slam.py outputs/headland_180 --output outputs/headland_180_slam --gif
python scan_viewer.py outputs/headland_180_slam
python scan_viewer.py outputs/headland_180_slam --finished
python scan_viewer.py outputs/<real result> outputs/headland_180_slam
```
scan_viewer.py plays a slam.py result as it builds up, or opens the finished map with --finished. Several results appear side by side at the same moment of their run. Colouring (M or --color): height, time (when a point was seen; clashing colours on one trunk mean drift), path (distance to the path), and for real recordings reflectivity, signal and near_ir. The ground is grey for the first three. D switches depth shading, which makes single trunks and branches stand out. To see single branches: zoom in, N hides the rows further than 2.5 m from the path, and S steps through the points as measured, sharp (pulled together across branches; for looking, not for measuring thickness) and only points hit three or more times. Maps made before sharpening was added must be made again. Points have a true width of 11 mm (ground 40 mm), so trees keep their thickness when zooming; + and - or --point-size (mm) change it. Far away, depth shading makes thin branches dark; D turns it off. O shows the removed people in pink, G hides the ground, End jumps to the finished map. H hides or shows the key list. The label above each map says REAL DATA or SIMULATED (from report.json). GPS (used automatically when a .h5 or .csv has the recording's name), second alignment round and people filter: docs/slam.md.
