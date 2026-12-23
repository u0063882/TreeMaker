# Experimental TreeMaker — active orchard and LiDAR workflow

Install root requirements in an isolated Python 3.11 environment as described in the root README. Run commands from experimental/.

## Generate and inspect
```bash
python statistical_orchard.py --bark
python statistical_orchard.py --load orchard_8x8.vtp
```
Default 8 rows x 8 trees, 3.5 m row spacing, 1.5 m tree spacing, seed 42, chandelier. Use --preset spindle or v_hedge for provisional alternatives. --rows, --count, --tree-spacing, --row-spacing, --seed, --output, --preview, --framework-only, --no-show, --no-supports and --no-ground control generation. Preview reduces mesh detail. Bark is optional. Ground amplitude defaults to 0.08 m; --ground-amplitude 0 gives flat ground. Planting jitter defaults to +/-0.10 m X, +/-0.05 m Y and row offset +/-0.04 m. --post-every defaults to four trees between posts, with end anchors retained. Trees and posts follow local terrain; wires remain straight.

Outputs: labelled binary VTP and JSON sidecar with generation settings and tree records. Keep both together. Meshes are overlapping continuous tubes, not watertight unions. Statistical diameter priors use aggregate circumference measurements (6 chandelier, 6 spindle, 7 V-hedge trees), not individual reconstructions. Other dimensions and fruiting rules are provisional. Chandelier is most developed.

## Stationary OS0
```bash
python stationary_scan.py --calibration path/to/metadata.json
```
Default scene orchard_8x8.vtp; --scene selects another. Default position is central alley midpoint, 2 m above local ground; --xy X Y and --height override. --yaw defaults to 90 degrees, level sensor. --backend embree (default) or numba; --no-show for benchmarking. --output selects output stem. Without metadata: 128 uniformly spaced elevations +/-45 degrees, 1024 columns, 360 degrees. With metadata: beam altitude and azimuth angles, native columns and inclusive column window. --full-azimuth overrides window; --columns supports 512/1024/2048, native resolution required when retaining metadata window. Default range 0.3–50 m, no noise.

The project sensor metadata describes OS0-128, 2048x10 and columns 512–1536 inclusive (131,200 rays). Keep original metadata local. The simulator uses +X azimuth zero, +Z up and CCW azimuth toward +Y; azimuth offsets are negated from metadata. Complete Ouster coordinate transforms, beam origin offset, firing timing and dual returns remain unimplemented. Current yaw aligns the window boundary with the row under simulator conventions; verify physical mounting before claiming calibration fidelity.

Embree uses indexed float32 geometry; Numba uses a median-split BVH. Both return first geometric hits; no beam divergence, reflectivity or optical detection. Prepared scenes can be reused only for unchanged geometry. Preserve face order (Trimesh process=False). Analytical backend agreement is regression-tested; representative full-orchard comparison remains open.

Outputs stationary_scan.vtp and stationary_scan.npz: world and sensor XYZ (NPZ), range and true range, face ID, ring, column, organized range image (NaN for misses/inactive columns), pose, labels and benchmark timings. VTP point colors are displayed by world Z, not semantic truth. Labels: tree_id, branch_id (local to tree), organ_type (index into statistical_orchard.ROLES), support_id; nonapplicable IDs -1. Current statistical pipeline does not export support ownership. Mesh and cloud views are synchronized.

Benchmark reports loading/setup, acceleration build, cold and warm scans, throughput and total elapsed including exports. User-reported Numba baseline: 17,053,656 triangles, 131,200 rays, build 154.48 s, warm 0.34 s, 67,937 returns. User-reported Embree benchmark on the same triangle/ray counts: loading/setup 9.13 s, build 13.46 s, first scan 0.06 s, warm scan 0.06 s, throughput 2,128,464 rays/s, total 23.25 s, 67,937 returns. All semantic class counts match the earlier Numba run; pointwise agreement on the full orchard has not been established. Hardware and peak memory not recorded.

## Other scripts (legacy or inspection)
- framework_demo.py: rule-based architecture HTML, --full for fruiting branches.
- statistical_framework.py: statistical tree HTML inspection; --full, --count, --preset, --bark, --preview.
- architecture_viewer.py and architecture_editor.py: local manual image overlay/annotation, not calibrated reconstruction.
- demo.py: original single-tree rule-based mesh and scan, --legacy selects overlapping cylinders.
- orchard_demo.py: older multi-tree static scans, --supports optional.
- moving_demo.py: older discrete straight trajectory with frame timestamps, not integrated with statistical orchard; no intra-frame motion.
- growth.py, presets/, meshing.py, supports.py, fruiting_wood.py, lidar.py and trajectory.py are compatibility imports or legacy configuration copies; active implementations and statistical presets live under src/treemaker/.

Keep generated files and private references outside Git. See root TODO.md for consolidation and moving acquisition priorities.
