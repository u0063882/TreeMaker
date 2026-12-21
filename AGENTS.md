# Instructions for coding agents

## Project intent

TreeMaker is a scientific synthetic orchard geometry generator, not a decorative tree renderer. Read README.md and docs/orchard_background.md before implementing architecture changes.

## Scope

Prioritize a single mature winter tree. Support free_spindle, chandelier and v_hedge. Do not implement foliage, orchard scenes or LiDAR prematurely. Keep future seasonal extensions possible.

## Scientific conventions

- SI units (metres, radians internally where appropriate); document angle units at interfaces.
- Right-handed frame: X along row, Y across row, Z up; trunk base at origin.
- Distinguish literature measurements, field observations, engineering priors and calibrated parameters. Never invent empirical evidence.
- Use explicit parameter objects and seeded NumPy random generators; avoid global random state.
- Preserve branch IDs, parentage, centerlines, radii and pruning information.
- Enforce one dominant spindle axis, three chandelier leaders, and four V leaders (two per side). Use soft spatial constraints and natural asymmetry.
- Keep skeleton generation, meshing, visualization, export and sensor simulation independent.
- Document mesh junction limitations, watertightness and volume validity.

## Implementation conventions

Proposed layout: src/treemaker/, tests/, examples/, docs/. Prefer small typed functions and dataclasses. NumPy is a candidate core dependency; evaluate trimesh and Open3D for mesh and point-cloud tasks before adding them. Avoid unnecessary dependencies and GUI requirements in core code. Establish pyproject.toml and pytest when implementation starts.

## Validation

Test deterministic generation for a fixed seed, variation across seeds, connected acyclic skeletons, correct leader counts, positive radii, finite vertices, valid face indices, nondegenerate triangles, and architecture-specific spatial bounds. Include headless tests and examples. Report tests actually run and any limitations.

## Workflow

Keep changes focused. Update documentation when changing parameter meanings or defaults. Do not silently replace measured values with assumptions. Do not commit raw scans, private field photos, large generated meshes or secrets without explicit approval. Avoid claiming biological realism or sensor fidelity before validation.
