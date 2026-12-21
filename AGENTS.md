# Instructions for coding agents

Read README.md, ideas.md (current implementation specification), and docs/orchard_background.md (historical literature background). Current scope and independence policy in ideas.md supersede earlier calibration suggestions.

## Scope and design
- Implement a single mature winter tree in one hierarchical procedural construction pass. Do not implement annual growth cycles, foliage or LiDAR prematurely.
- Support free_spindle, chandelier and v_hedge via shared branch generator and configurable training constraints. One, three and four permanent leaders respectively; V has two per side.
- Keep skeleton persistent and independent of generation, meshing, visualization and export. Support future imported skeletons, shoot growth, pruning and separate scene objects for physical supports; training targets are optional abstract curves/planes.
- Preserve stable branch IDs, parentage, attachment arc length, centerlines, radii, role, wood class, branch order and pruning ends. Keep role and age independent; do not invent exact ages. Preserve semantic and instance labels on meshes and later point clouds.

## Scientific conventions
- SI units; X along row, Y across row, Z up, trunk base origin. Explicit angle units; distinguish diameter from radius.
- Use explicit parameter objects and seeded NumPy Generator, no global random state. Record resolved parameters, seed, tree identity and generator version.
- Treat unknown values as configurable engineering priors, not empirical distributions. Document sources and assumptions. Use natural asymmetry and coupled biological/geometric constraints.
- Never use reserved GreenSpray scans, labels, derived statistics or publications reporting those measurements to fit or tune generation. Do not tune against real test performance. Use independent literature and domain randomization; split synthetic data by underlying tree identity.
- Do not claim calibrated biological realism or sensor fidelity.

## Library-first implementation
Use NumPy, SciPy, PyVista/VTK, PyYAML and pytest initially. Prefer existing library functionality over custom numerical, geometric, meshing, visualization and I/O algorithms. Use PyVista variable-radius tube filter with absolute radii, verify with tests. Add Trimesh/Manifold3D, Open3D or other dependencies only when needed. Keep optional backends modular. Avoid GUI requirements in core and tests.
Use small typed functions/dataclasses, src/treemaker/, tests/, examples/, packaged presets and pyproject.toml. Avoid unnecessary abstractions. Implement orchard-specific logic ourselves. Keep labelled VTP output and skeleton metadata. Document overlap, watertightness and volume/area limitations; never silently lose labels.

## Validation and workflow
Test deterministic generation and variation across seeds, connected acyclic skeleton, correct leader counts, valid attachments, positive radii, finite vertices, valid face indices, nondegenerate triangles, absolute tube radius, architecture constraints and label preservation through export. Include headless tests and runnable examples. Report tests actually run and limitations. Keep changes focused, update docs when defaults change. Do not commit raw scans, private photos, large generated meshes or secrets without explicit approval.
