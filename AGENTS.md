# Instructions for coding agents

Read README.md, experimental/README.md and TODO.md first. ideas.md and docs/orchard_background.md are historical design/background references; this file and the current roadmap supersede obsolete scope and reference-policy statements.

## Active implementation
- src/treemaker/architecture/ contains growth, statistical permanent wood, fruiting wood and packaged presets.
- src/treemaker/geometry/ contains branch meshing and supports; scene/orchard.py constructs labelled scenes and terrain.
- src/treemaker/lidar/ contains first-hit backends, Ouster projection, label transfer, discrete trajectories, stochastic noise, footprint and provisional material response.
- src/treemaker/slam/ runs the Ouster SDK SLAM on real and simulated recordings (experimental/slam.py). Current findings, open problems and which recordings may be opened: docs/slam.md. Update that file after each finding.
- experimental/statistical_orchard.py and stationary_scan.py plus stochastic_scan.py, footprint_scan.py, scan_viewer.py and validate_ouster.py remain the active Python scripts; retain compatibility wrappers and inspection tools. No dedicated console entry points are planned.
- Original package modules and legacy demos are retained for compatibility; do not delete without approval.
- Prioritize geometry and acquisition before seasonal growth or optical physics. Explicit pruning-cut geometry/labels are not required.

## Scientific and geometry conventions
- SI units, X along row, Y across row, Z up; explicit degrees versus radians and radius versus diameter.
- Seeded NumPy generators; preserve reproducibility and independent random streams for morphology, layout and terrain.
- Preserve tree ID, local branch ID, parentage, role, support ID and face-to-hit correspondence. Never silently reorder faces or merge labels. Supports and ground are not tree wood.
- Project data (photographs, depth maps, point clouds, LiDAR scans, manual measurements) may be used to learn general rules and to compare realism; permission given by the user in December 2026. The aim is trees that generalize, not copies of the recorded ones.
- Avoid overfitting: learn distributions and rules over many trees, never the geometry of one tree. Keep the held-out set fixed in the split file of experimental/compare_stereo.py, tune on the tuning set only, open the held-out set rarely, change few parameters, and report both sets. Data reserved for testing the final application stay out of tuning.
- Document image-informed and measurement-informed synthesis, sample sizes and provisional priors.
- Sensor metadata is permitted for acquisition configuration. Do not commit raw metadata with serial numbers/network settings, private photos, raw scans, individual measurement records, large generated meshes or secrets without explicit approval.
- Split synthetic datasets by underlying tree identity. Do not claim validated biological or optical realism.

## Engineering
Use library-first solutions, small modular functions, configurable defaults and headless tests. Preserve existing CLI compatibility where practical. Embree is the stationary default; Numba remains an alternative. Reuse prepared geometry across scans. Benchmark build, cold and warm scan times separately. Keep full geometry unless simplification is explicitly evaluated.
Keep grass and soil terrain classes distinct while preserving existing class IDs; both count as terrain for sensor placement. Grass is currently a surface material. Optical parameters are provisional and must remain optional. Maintain separate true and measured coordinates when adding noise; distinguish reflectance, received signal and reported reflectivity. Moving acquisition must eventually evaluate pose at column time, not merely frame time.

## Validation
Use an isolated Python 3.11 environment with PYTHONNOUSERSITE=1 for Conda. Review dependency changes before installation; pip check verifies compatibility, not security. Preliminary source screening is not a third-party security audit.
Test deterministic generation, geometry validity, label preservation, analytical ray hits, backend agreement, calibrated angle/window indexing, and pose conventions. Report actual tests and user-confirmed runs separately from untested changes. Update docs when defaults change. Keep changes focused and avoid destructive cleanup without approval.
