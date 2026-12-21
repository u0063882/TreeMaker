# TreeMaker

Procedural synthetic orchard tree geometry for mesh, point-cloud and machine-learning research, motivated by GreenSpray.

## Initial scope
Generate a single mature, leafless Conference pear tree in one stochastic construction pass. Support Belgian free spindle, three-armed chandelier (candlestick), and four-leader V-hedge. Represent permanent wood, laterals, spurs, retained young shoots and winter pruning cuts. No annual growth simulation, foliage or LiDAR in the first milestone.

## Design
Persistent semantic skeleton → variable-radius branch meshes → labelled visualization/export. Track branch IDs, parentage, attachment locations, roles, wood class, radii and pruning ends. Use metres, X along row, Y across row, Z up, origin at trunk base. Explicit random seeds and configurable priors. Future shoot growth and pruning operate on the skeleton; imported support structures remain independent scene objects.

## Scientific independence
Synthetic generation must not use reserved GreenSpray scans, labels or derived statistics for calibration or tuning. Use independent literature and documented engineering assumptions with domain randomization. Reserve real data for independent evaluation; split synthetic scans by underlying tree identity.

## Planned stack
NumPy, SciPy, PyVista/VTK, PyYAML; pytest for development. Reuse library tube meshing, visualization and I/O. Optional later: Trimesh/Manifold3D and Open3D.

## Documentation
- [Implementation specification and initial parameter priors](ideas.md)
- [Orchard background](docs/orchard_background.md)
- [Coding agent instructions](AGENTS.md)

## Roadmap
1. Semantic skeleton, generic incremental branch generator and PyVista tube meshing.
2. Free spindle with mature branches, spurs and pruning cuts; categorical visualization.
3. Chandelier and V-hedge presets; reproducibility and geometry tests.
4. Labelled export and synthetic populations.
5. Later: support geometry, shoot growth, seasonal foliage, orchard scenes and virtual LiDAR.

Status: documentation only; implementation and dependencies not yet installed or tested.
