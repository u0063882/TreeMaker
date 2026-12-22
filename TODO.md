# TreeMaker development roadmap

Baseline: user reports the original chandelier and experimental growth/LiDAR demos work locally. Keep this baseline runnable while improving the shared engine.

## P1 — Continuous woody geometry
- [ ] Replace overlapping cylinder segments with continuous variable-radius swept tubes along each branch.
- [ ] Smooth centerlines and taper while preserving attachment positions, natural irregularity and pruning ends.
- [ ] Use stable transported frames and avoid degenerate triangles; distinguish smooth individual branches from optional junction blending or watertight union.
- [ ] Preserve branch IDs and organ classes through meshing and export.
- [ ] Test radius accuracy, mesh continuity, label preservation and ray intersections; compare before/after renders.

## P2 — More accurate, reusable tree growth rules
- [ ] Separate species, training architecture and reusable growth behaviours from the generic engine.
- [ ] Improve chandelier leader bends, branching angles, taper, lateral hierarchy, spur complexes, pruning stubs and mature/one-year wood distinctions.
- [ ] Improve spatial avoidance, attachment spacing and correlated tree-level variability.
- [ ] Move remaining hardcoded morphology parameters into validated rule configurations.
- [ ] Demonstrate free spindle and V-hedge through rules without modifying core engine.
- [ ] Use independent horticultural literature and engineering priors; never calibrate against GreenSpray scans, annotations, derived statistics or real test performance.

## P3 — More realistic OS0-128 LiDAR
- [ ] Support sensor-specific beam elevation/azimuth calibration, beam origin offsets and scan timing using manufacturer metadata.
- [ ] Model beam divergence/footprint, partial interception of thin branches, reflectance and incidence-dependent detection, range noise and dropout.
- [ ] Explore multiple returns, intensity and range quantization; document assumptions and sensor-generation-specific capabilities.
- [ ] Support moving sensor trajectories and per-column timestamps, motion distortion and optional deskew.
- [ ] Add ground, supports, wires, multiple trees and arbitrary imported meshes.
- [ ] Preserve organized scans, sensor/world coordinates, semantic and instance labels, and reproducible metadata.
- [ ] Validate against analytical targets and independent controlled experiments; distinguish ideal geometric truth from simulated measurements.

## Cross-cutting
- [ ] Consolidate experimental and original implementations into shared package modules without breaking working examples.
- [ ] Add regression tests and reproducible visual examples for each milestone.
- [ ] Keep synthetic splits separated by underlying tree identity and reserve GreenSpray for independent evaluation.

Suggested order: continuous geometry first, then refine growth rules, then increase LiDAR fidelity. Geometry and sensor development may proceed independently where interfaces permit.

## v0.2 progress
- Continuous swept tubes with transported frames and per-face branch labels implemented in experimental/meshing.py; legacy mesher retained via demo.py --legacy.
- Added analytical geometry tests; execution pending. Original centerlines preserved, junction blending is deferred and explicit cut-face labels are out of scope.
- Both demo modes write the same output names; copy outputs before comparing.

## Scope decision — working baseline first
User confirmed continuous meshing runs locally and looks smoother. Prioritize a robust end-to-end generator and scanner over complex features. Next: modest centerline improvements only if needed, configurable realistic tree architecture, basic calibrated beam geometry, reproducible scans and regression tests. Defer junction blending, watertight unions, detailed optical return physics and seasonal simulation until the baseline is robust. Explicit human pruning-cut geometry and labels are not required; retain architectural effects of orchard training. Keep existing working examples runnable.

## v0.3 initial progress
- Added configurable two-axis leader targets, trunk radius, leader radius ratio, along-row envelope and optional height-dependent lateral taper.
- Added chandelier, spindle and V-hedge starter presets and CLI seed selection. These are engineering starting points, not validated biological models.
- Added architecture and reproducibility tests; runtime validation pending. Default rules.yaml remains the baseline.

- Added parent-relative insertion directions, configurable angular progression and jitter, minimum spacing within each production on a parent, and correlated tree-level height/radius/density/length variation to the three presets. Legacy rules remain unchanged. Angle applies to initial direction before growth steering; spacing is not global collision prevention. Provisional parameters, runtime validation pending.

## Orchard pipeline progress
- Added multi-tree scene composition, independent deterministic tree seeds, flat ground, configurable spacing and multiple static sensor positions, semantic/instance exports and metadata. Added placement/label tests; runtime validation pending. User notes current architecture shapes are far from realistic; prioritize pipeline first and revisit geometry separately. Moving scan timing remains pending.

## Permanent framework and support architecture
- [ ] Replace endpoint-only architecture with configurable permanent framework, scaffolds, mature laterals, spur complexes and young shoots.
- [ ] Add independent support configuration per training system: upright leader supports for chandelier, central stake for spindle, inclined bamboo for V-hedge; optional row posts, wires and crossbars.
- [ ] Keep supports optional, separately labelled and included in ray intersections; never label supports as tree wood.
- [ ] Derive quantitative geometry and support priors from independent sources, not GreenSpray acquisition photographs. Four user-provided photographs are archival references only, excluded from fitting, tuning and synthetic generation. Do not publish acquisition images without confirming permission.

## Moving acquisition progress
- Implemented straight constant-speed discrete scan sequences, frame timestamps, cached scene BVH, labelled frame exports and combined visualization. Regression tests added; execution pending. Intra-frame motion remains deferred; next add optional architecture-specific supports and batch generation.

## Future sensor motion perturbations (deferred)
- [ ] Design a time-dependent six-degree-of-freedom sensor pose interface: nominal trajectory plus configurable translation and rotation perturbations, evaluated at acquisition time (eventually per column/ray).
- [ ] Add optional seeded, temporally correlated vibration, shaking, pitch/roll/yaw oscillations and occasional bumps; configurable amplitudes, frequencies and correlation times. Default disabled.
- [ ] Keep true perturbed pose separate from nominal/estimated pose; export both with timestamps to enable distorted reconstruction and ground-truth deskew comparisons.
- [ ] Test zero-perturbation equivalence and reproducibility. Do not implement now; prioritize supports and basic pipeline. Use independent engineering priors, not GreenSpray measurements.

## Support implementation progress
- Optional bamboo, end posts and wires implemented with separate support IDs and optional tree ownership. Both orchard demos accept --supports. Provisional layouts only; tests added, execution pending. Next priority: realistic permanent woody frameworks and architecture-specific scaffold rules, before further sensor complexity.

## Material reflectance and OS0 radiometry
- [ ] Add independent configurable material IDs and near-infrared reflectance properties to scene faces (wood, bamboo, posts, wires, soil, future foliage); propagate to hit labels.
- [ ] Separate intrinsic material reflectance, simulated received signal and sensor-reported calibrated reflectivity; do not conflate these channels.
- [ ] Later model range, incidence angle, beam footprint, material scattering, detection thresholds, noise and sensor calibration; preserve ideal geometry-only mode.
- [ ] Use independent material literature and OS0 documentation, not GreenSpray scans, to establish priors. Do not assign unsupported numerical reflectance values. Prioritize tree architecture before detailed radiometry.

## Architecture revision 1
- Implemented configurable control-point permanent axes, staggered attachments, taper and scaffold production for chandelier; framework-only HTML inspection and regression test added. Execution and morphology review pending. Next refine scaffold distribution, fruiting wood and spur complexes; then spindle and V-hedge (including configurable four-axis V variant). No GreenSpray measurements used.

## Reference policy clarification and mature wood revision
User permits qualitative morphology and approximate proportions/diameter inference from supplied orchard imagery; no exact tree reconstruction or test-performance tuning. Earlier strict image exclusion is superseded for morphology only. Document image-informed synthesis rather than claiming full independence. Added provisional mature taper, correlated radius variation, local swellings, clustered fruiting sites, spurlets and terminal renewal shoots. Validation pending.

## Coarse-to-fine architecture workflow
- Manual RGB projection viewer implemented; validate trunk and permanent axes first, then primary scaffolds, then smaller growth. Keep reference photos local. Compare multiple trees and broad proportions rather than fitting individual skeletons. Viewer execution and visual validation pending.
