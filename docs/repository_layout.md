# Repository inventory and consolidation

Current baseline: statistical orchard and stationary Embree scan in experimental/. Keep commands working during migration.

| Group | Files | Action |
|---|---|---|
| Active CLI | statistical_orchard.py, stationary_scan.py | Preserve |
| Morphology | statistical_framework.py, fruiting_wood.py, growth.py, presets/ | Migrate together after regression tests |
| Geometry and sensor | meshing.py, supports.py, lidar.py | Migrate with label and backend tests |
| Trajectory | trajectory.py | Reuse for future moving acquisition |
| Inspection | architecture_editor.py, architecture_viewer.py, framework_demo.py | Retain as research utilities |
| Legacy | demo.py, orchard.py, orchard_demo.py, moving_demo.py, rules.yaml | Keep until replacements tested |
| Original package | src/treemaker/, examples/chandelier.py | Preserve API until explicit migration |
| Tests | tests/ | Retain and expand |
| Reference | experimental/reference_graph.json | Manually created 2D reference annotation; not a statistical generator input. Retain pending decision on local archival. |

## Proposed package structure

src/treemaker/ with architecture, geometry, scene and lidar modules/subpackages, packaged presets, thin CLI entry points and examples. Avoid duplicating active logic. Move one dependency group at a time; retain compatibility wrappers until tests and Windows smoke runs pass.

## Git hygiene

Generated mature_tree.html removed from current tree; history unchanged. Ignore common generated mesh, point cloud and visualization files and local acquisition metadata. Use experimental/outputs/ or an external directory for arbitrary output stems and JSON sidecars; keep private references in experimental/private/ or outside the repo. Ignore rules are not a security boundary and do not untrack existing files.

No raw sensor metadata or raw scans were present in the inspected tracked tree. Do not publish these or private photos. No source files removed during this inventory.

## Migration gates

1. Analytical first-hit and backend agreement tests.
2. Statistical tree, terrain and post layout regression tests.
3. Move shared modules and presets with compatibility wrappers.
4. Move CLI orchestration, verify existing Windows commands and package installation.
5. Archive obsolete demos only after replacements work; tag baseline before moving acquisition.
