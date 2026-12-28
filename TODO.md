# TreeMaker roadmap

## Working baseline
- [x] Continuous tapered branch tubes and labelled mesh export.
- [x] Statistical chandelier permanent framework, fruiting wood, gnarly trunks and optional bark.
- [x] Multi-row orchard, planting jitter, uneven terrain, bamboo, wires and posts between groups of four trees.
- [x] Stationary OS0 first-hit scans with local terrain height, beam angle metadata, native columns and acquisition window.
- [x] Parallel Numba and optional Embree backend (stationary default); height-based visualization and timing.
- [x] User-confirmed Windows orchard and stationary Embree execution. Embree benchmark recorded: 13.46 s build, 0.06 s warm scan, 23.25 s total for 17,053,656 triangles and 131,200 rays.

- [x] User-confirmed SDK projection validation for Rev7 metadata, stochastic and footprint sequences, optional material detection, interactive playback and grass/soil terrain.

## P1 — Stabilize and consolidate
- [x] Analytical first-hit and backend agreement regression tests.
- [x] Compare backends on a 3 x 4 preview orchard (1.0M triangles, 262,144 rays): identical hits, no range difference above 1 mm.
- [ ] Compare backends on representative full orchard.
- [x] Statistical generator, terrain, post layout and raycasting regression tests; 23 tests user-confirmed passing.
- [ ] Run full regression suite again; add grass boundary, optical response and end-to-end stationary coverage.
- [x] Record user-reported Embree build/warm timings and matching semantic counts.
- [ ] Record benchmark hardware, package versions and peak memory.
- [x] Review ignore rules and migrate stable architecture, geometry, scene and LiDAR modules with compatibility wrappers.
- [x] Align dependency declarations and isolate Conda from user-site packages.
- [ ] Review remaining legacy scripts and duplicate presets before removal; retain compatibility for now.
- [ ] Complete dependency provenance and vulnerability review; preliminary source screening completed.
- [x] Address reported Numba and PyVista warnings; user confirmed successful run.
- [ ] Evaluate persistent acceleration cache only if useful.

## P2 — Calibrated moving acquisition
- [x] Implement Ouster coordinate transforms, beam origin offsets and column conventions; SDK XYZLut comparison user-confirmed for Rev7 metadata.
- [ ] Verify physical mounting and future Rev8 metadata.
- [x] Integrate current statistical orchard and Embree with trajectory acquisition; reuse prepared scene.
- [x] Add per-column timestamps and continuous pose evaluation, world/sensor coordinates and deskew reference.
- [ ] Optional seeded six-DOF vibration, bumps and true versus nominal pose; configurable in vehicle.yaml.
- [ ] Define shared continuous ground-truth six-DOF trajectory and synchronized sensor clock; derive velocity, acceleration and angular velocity consistently.
- [ ] Simulate integrated OS0 IMU: body-frame specific force including gravity, angular velocity, configurable sampling, mounting transform, noise, bias and bias drift. Verify sensor conventions and rates against local metadata/documentation before claiming device fidelity.
- [ ] Simulate external GNSS receiver: configurable synthetic geographic origin and local-to-geodetic transform, antenna lever arm, position/velocity observations, configurable rate, correlated errors, outages and optional RTK accuracy profiles. Do not imply integrated OS0 GNSS.
- [x] GNSS configuration 1: single antenna with fixed XYZ lever arm in OS0 sensor frame.
- [x] GNSS configuration 2: rigid dual-antenna beam with fixed baseline length, configurable baseline direction and beam-center XYZ offset in OS0 sensor frame. Derive both antenna lever arms; preserve true baseline under six-DOF motion. Export both antenna observations and optional baseline-constrained heading corrected for mounting orientation. Model shared and differential errors separately; heading available at standstill, not full three-axis attitude from one baseline. Mounting dimensions and rates remain configurable, not measured defaults.
- [ ] Export synchronized LiDAR, IMU, GNSS and exact ground-truth trajectory with timestamps, coordinate frames, units, extrinsics and reproducible metadata; adapt to GreenSpray formats after inspecting actual schemas.
- [x] Validate stationary gravity, steady turn, lever arms and strapdown reconstruction analytically.
- [ ] Validate clock alignment against recorded data.

- [x] Add terrain-following vehicle trajectory and segmented straight/arc/stop paths.
- [x] Implement moving footprint and optical acquisition, automatic headland placement and continuous junction speed.
- [x] Regression-test heading, continuous speed, endpoints and IMU derivatives, with mounting and terrain following.
- [ ] Replace nominal speed ramps with measured vehicle acceleration limits; check stop softening (about 9 mm of residual motion).

## P3 — Sensor realism
- [x] Provisional organ-based NIR reflectance, including grass and soil; configurable overrides.
- [x] Separate intrinsic reflectance and relative received signal; optional signal-dependent detection.
- [x] Approximate angular footprint, incidence, partial interception, stochastic range noise, dropout and quantization.
- [x] Preserve ideal geometry-only mode; interactive 3D sequence playback.
- [x] Add semantic, NIR reflectance and relative signal coloring to viewer.
- [ ] Validate optical priors and detection on independent controlled targets; calibrated reflectivity, signal counts, specular response, initial beam diameter and dual returns remain deferred.
- [x] Optional signal-dependent range noise, beam offsets and merging of close surfaces, fitted to tuning scans (docs/slam.md).
- [ ] Close the rest of the gap with real moving scans: jitter while driving, wind, twig density.

## P4 — Orchard diversity and seasons
- [x] Four-leader V-hedge and bush-spindle informed by literature, aggregate measurements and photographs, with configurable opening, height and scaffold count.
- [ ] Compare spindle and V-hedge with field measurements; measure V opening, leader spacing, scaffold length and fruiting-wood density.
- [ ] Improve attachment spacing, collision avoidance, taper and correlated variation; move hardcoded priors into validated configuration.
- [ ] Refine support dimensions and optional ties/crossbars; ground vegetation geometry and tracks.
- [x] Grass terrain material and configurable 1 m bare-soil strips.
- [ ] Add buds, blossoms, leaves, shoots, fruit and seasonal growth after winter baseline.
- [ ] Junction blending/watertight union only if required; explicit cut-face labels out of scope.

## Requested additions (28 December 2026)
Details, existing tools and checks are in docs/next_steps.md, steps 8-13. Prefer existing open-source tools over new code.
- [ ] Unpruned winter trees: learn from the December 2024 ZED images, with many thin upright young shoots.
- [ ] Formal branch generation rules, L-system or similar, building on the existing `productions` in the presets.
- [ ] Compare winter, spring and summer point clouds to measure canopy swelling, then use it in mesh generation.
- [x] SLAM on moving recordings, real and simulated, based on the Ouster SDK, with map image and GIF (docs/slam.md). Checked on four winter drives: two chandelier (one unseen), one V-hedge and one spindle (both unseen).
- [x] SLAM: remove the operator and other moving objects from the map; optional GPS placement and correction (docs/slam.md).
- [ ] Viewer: draw points with a physical size in metres, so zooming does not change how thick trees look.
- [ ] SLAM: check accuracy with surveyed targets.
- [ ] SLAM: spring drives, more GPS drives with fix quality and antenna position, loop closure on long drives.
- [ ] Belgian grape vineyard as an extra system, as mesh and point cloud.
- [ ] LiDAR reflectance returns that match what the real sensor reports.

## Research and dataset generation
- [x] Optional independent tree seeds; sequential default shares trees between nearby orchard seeds.
- [x] Batch orchards and one acquisition scenario in tree-disjoint splits (generate_dataset.py).
- [x] Pooled comparison with photographs and depth maps, with a fixed held-out set (compare_stereo.py; compare_silhouettes.py for RGB only).
- [ ] Vary trajectories and sensor settings within a dataset. See docs/next_steps.md.
- [ ] Document aggregate measurement sources, sample sizes, engineering assumptions and generator versions.
- [ ] Keep reference photos, individual records, raw scans and private metadata local. Learn general rules only; tune on the tuning set and keep the held-out set for reporting.

Current prototype: continuous moving acquisition, optional sinusoidal vibration, single/dual GNSS, IMU, 180/360 degree acquisition, editable default OS0 JSON, navigation viewer and diagnostics. Vehicle frame and rigid mounts implemented; runtime validation pending. Terrain following, moving footprint/optical modes, automatic headland placement and single-GNSS default are implemented. The user confirmed headland execution with regenerated terrain. Continuous junction speed, heading smoothing and IMU derivatives are regression-tested. Next: grass boundary and optical regression coverage, then measured vehicle dynamics. Keep stationary optical models optional and avoid claiming calibrated optical fidelity.

Earlier discrete moving_demo.py is a legacy proof of concept, not integrated with the current statistical orchard or per-column motion. Historical development notes remain in Git history.
