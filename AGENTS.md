# Instructions for coding agents

Read README.md, experimental/README.md and TODO.md first. ideas.md and docs/orchard_background.md are historical design/background references; this file and the current roadmap supersede obsolete scope and reference-policy statements.

## Active implementation
- experimental/statistical_framework.py and fruiting_wood.py generate mature winter trees; growth.py and presets provide reusable architecture rules.
- experimental/meshing.py sweeps continuous branch tubes; statistical_orchard.py builds labelled PyVista scenes with terrain and supports.
- experimental/lidar.py provides Numba and Embree first-hit backends; stationary_scan.py is the current calibrated scan entry point.
- Older src/treemaker and experimental demos remain runnable prototypes. Do not delete or migrate them without a deliberate compatibility plan.
- Prioritize robust geometry and acquisition before seasonal growth or detailed optical physics. Explicit pruning-cut geometry/labels are not required.

## Scientific and geometry conventions
- SI units, X along row, Y across row, Z up; explicit degrees versus radians and radius versus diameter.
- Seeded NumPy generators; preserve reproducibility and independent random streams for morphology, layout and terrain.
- Preserve tree ID, local branch ID, parentage, role, support ID and face-to-hit correspondence. Never silently reorder faces or merge labels. Supports and ground are not tree wood.
- User permits qualitative morphology and approximate proportions from orchard imagery and aggregate manual field measurements for statistical priors. No exact reference-tree reconstruction, reserved scan/annotation fitting or tuning against real test performance. Document image-informed and measurement-informed synthesis, small samples and provisional priors.
- Sensor metadata is permitted for acquisition configuration. Do not commit raw metadata with serial numbers/network settings, private photos, raw scans, individual measurement records, large generated meshes or secrets without explicit approval.
- Split synthetic datasets by underlying tree identity. Do not claim validated biological or optical realism.

## Engineering
Use library-first solutions, small modular functions, configurable defaults and headless tests. Preserve existing CLI compatibility where practical. Embree is the stationary default; Numba remains an alternative. Reuse prepared geometry across scans. Benchmark build, cold and warm scan times separately. Keep full geometry unless simplification is explicitly evaluated.
Maintain separate true and measured coordinates when adding noise; distinguish reflectance, received signal and reported reflectivity. Moving acquisition must eventually evaluate pose at column time, not merely frame time.

## Validation
Test deterministic generation, geometry validity, label preservation, analytical ray hits, backend agreement, calibrated angle/window indexing, and pose conventions. Report actual tests and user-confirmed runs separately from untested changes. Update docs when defaults change. Keep changes focused and avoid destructive cleanup without approval.
