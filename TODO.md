# TreeMaker roadmap

## Working baseline
- [x] Continuous tapered branch tubes and labelled mesh export.
- [x] Statistical chandelier permanent framework, fruiting wood, gnarly trunks and optional bark.
- [x] Multi-row orchard, planting jitter, uneven terrain, bamboo, wires and posts between groups of four trees.
- [x] Stationary OS0 first-hit scans with local terrain height, beam angle metadata, native columns and acquisition window.
- [x] Parallel Numba and optional Embree backend (stationary default); height-based visualization and timing.
- [x] User-confirmed Windows orchard and stationary Embree execution. Embree benchmark recorded: 13.46 s build, 0.06 s warm scan, 23.25 s total for 17,053,656 triangles and 131,200 rays.

## P1 — Stabilize and consolidate
- [x] Analytical first-hit and backend agreement regression tests.
- [ ] Compare backends on representative full orchard.
- [x] Statistical generator, terrain, post layout and raycasting regression tests; 23 tests user-confirmed passing.
- [ ] Expand end-to-end stationary scanner coverage.
- [x] Record user-reported Embree build/warm timings and matching semantic counts.
- [ ] Record benchmark hardware, package versions and peak memory.
- [x] Review ignore rules and migrate stable architecture, geometry, scene and LiDAR modules with compatibility wrappers.
- [x] Align dependency declarations and isolate Conda from user-site packages.
- [ ] Review remaining legacy scripts and duplicate presets before removal; retain compatibility for now.
- [ ] Complete dependency provenance and vulnerability review; preliminary source screening completed.
- [x] Address reported Numba and PyVista warnings; user confirmed successful run.
- [ ] Evaluate persistent acceleration cache only if useful.

## P2 — Calibrated moving acquisition
- [ ] Implement complete Ouster coordinate transforms, beam origin offsets and verified azimuth/column conventions.
- [ ] Integrate current statistical orchard and Embree with trajectory acquisition; reuse prepared scene.
- [ ] Add per-column timestamps and continuous pose evaluation, world/sensor coordinates and deskew reference.
- [ ] Optional seeded six-DOF vibration, bumps and true versus nominal pose; disabled by default.
- [ ] Export GreenSpray-compatible datasets with reproducible metadata.

## P3 — Sensor realism
- [ ] Material IDs and independent NIR reflectance priors for bark, young wood, bamboo, metal, soil and future foliage.
- [ ] Distinguish intrinsic reflectance, received signal and calibrated reflectivity.
- [ ] Beam footprint/divergence, incidence, partial interception, detection thresholds, range noise, dropout, quantization and dual returns.
- [ ] Preserve ideal geometry-only mode; validate on analytical and independent controlled targets.

## P4 — Orchard diversity and seasons
- [ ] Refine spindle and V-hedge permanent architecture and fruiting wood; configurable leader counts.
- [ ] Improve attachment spacing, collision avoidance, taper and correlated variation; move hardcoded priors into validated configuration.
- [ ] Refine support dimensions and optional ties/crossbars; ground vegetation and tracks.
- [ ] Add buds, blossoms, leaves, shoots, fruit and seasonal growth after winter baseline.
- [ ] Junction blending/watertight union only if required; explicit cut-face labels out of scope.

## Research and dataset generation
- [ ] Batch independent orchard seeds and acquisition scenarios; split by underlying tree identity.
- [ ] Document aggregate measurement sources, sample sizes, engineering assumptions and generator versions.
- [ ] Keep reference photos, individual records, raw scans and private metadata local. No exact reference-tree reconstruction or real test-performance tuning.

Earlier discrete moving_demo.py is a legacy proof of concept, not integrated with the current statistical orchard or per-column motion. Historical development notes remain in Git history.
