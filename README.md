# TreeMaker

Procedural generation of synthetic orchard tree geometry for mesh and point-cloud research, motivated by GreenSpray.

## Scope

Model Belgian pear orchard training systems: free spindle, three-armed chandelier (candlestick), and four-leader V-hedge. Represent winter (bare wood), spring (developing canopy), and summer (full canopy) as related states of the same tree.

The first milestone is a single mature, leafless tree with reproducible stochastic geometry. No foliage, orchard scene, or sensor simulation is required for this milestone.

## Design

Generate a rooted woody skeleton under training-system constraints, then construct tapered curved branch surfaces. Preserve branch identity, parentage, radii and generation parameters. Keep mesh generation, surface sampling and future LiDAR ray casting separate.

Use metres, a right-handed coordinate system (X along row, Y across row, Z up), and explicit random seeds.

## Documentation

- [Orchard background and modelling assumptions](docs/orchard_background.md)
- [Development instructions](AGENTS.md)

## Roadmap

1. Parameter schema and skeleton generator for each training system.
2. Triangle meshes, visualization, geometry validation and export.
3. Ground-truth surface point clouds and metadata.
4. Seasonal foliage and shoot development.
5. Multi-tree orchard scenes and sensor simulation.

Status: documentation only. Python implementation and dependencies have not yet been established.
