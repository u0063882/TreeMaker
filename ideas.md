# TreeMaker — implementation ideas and specification

## Decision and scope
Generate a mature, dormant Conference pear in one hierarchical construction pass, not an annual biological simulation. Grow individual centerlines incrementally with stochastic directional rules. Represent the effects of winter pruning directly. Later shoot growth and pruning are optional operators on an existing skeleton. No leaves, roots, sensor simulation or annual growth engine in v0.1.

## Scientific independence
Use independent published horticultural knowledge and engineering priors. Do not fit, inspect for parameter tuning, or derive generator inputs from reserved GreenSpray scans, annotations or statistics, including publications reporting those same experimental measurements (e.g. Sánchez-Fernández et al.). Do not tune against real test performance. Split synthetic datasets by underlying tree identity, not scan. Record seed, resolved parameters, generator version and stable tree identity. Earlier background calibration suggestions are superseded by this policy. Independent external evidence may refine priors; no claims of calibrated realism.

## Data model
Use typed dataclasses and NumPy arrays. Tree holds branches, metadata, seed and resolved configuration. Branch has stable integer ID, parent ID (None for root), attachment arc length in metres on parent, centerline Nx3, radii N (metres), role, wood class, end type and optional metadata. Derive branch order from topology; continuation of trunk into leader does not increase botanical order. Roles: trunk, leader, scaffold, lateral, spur, shoot. Wood class: mature, one_year, unknown. End type: natural, pruned. Age optional, never infer exact age from morphology. Split an axis into connected segments if wood class changes; distinguish continuation from lateral attachment. Keep IDs stable when adding shoots. Pruning stub is a short branch with pruned end, not necessarily a separate biological role. Tree skeleton is persistent and independent of mesh backend and generation method.

## Construction
1. Sample tree-level dimensions and maturity/branch density factors with numpy.random.Generator.
2. Grow common trunk and permanent leaders. Use shared branch generator and training targets, not rigid Tree subclasses.
3. Populate mature scaffolds and laterals using conditional lengths, insertion angles, azimuths, parent diameter and attachment height. Limit recursion to two lateral orders initially.
4. Populate suitable mature wood with simple spurs and small branched spur complexes. Optionally add retained one-year shoots.
5. Apply spatial limits, finite-radius heading cuts and short pruning stubs. Preserve natural asymmetry. Do not claim a simulated pruning history.
6. Mesh and label. Keep generation independent of visualization.

Branch generator: step along a normalized weighted direction combining previous tangent, upward bias, optional training target, correlated random perturbation and optional avoidance. Use bounded turns, positive radii and smooth taper. Sample attachment by arc length with minimum spacing, not vertex count. Stop at target length or constraints. Use bounded retries; reject severe unintended intersections, allow intended parent overlap. Start simple; spatial indexing only as needed. For spindle, taper lateral length with normalized height above clear trunk; for walls constrain distance from training plane. Use parent radius to cap child radius. Do not enforce pipe model as exact biology.

## Initial parameter priors
All numbers below are configurable engineering priors unless explicitly identified as literature-informed. They are not fitted distributions. Sample bounded uniform or triangular distributions initially, with shared tree-level factors; enforce coupled geometry constraints. Dimensions in metres, angles in degrees at configuration interface, diameters below are NOT radii.

| Parameter | Free spindle | Chandelier | V-hedge |
|---|---|---|---|
| Height range (default) | 2.8–3.6 (3.2) | 2.8–3.5 (3.2) | 2.3–3.0 (2.75) |
| Permanent leaders | 1 | 3 | 4 |
| Clear trunk/fork height | 0.5–1.0 | 0.5–0.9 | 0.5–0.8 |
| Basal diameter | 0.08–0.18 | 0.08–0.18 | 0.08–0.18 |
| Along-row envelope | 1.0–1.8 | 1.0–1.6 | 0.8–1.3 |
| Across-row envelope | 0.6–1.2 | 0.3–0.8 | 1.2–2.0 |
| Leader inclination from vertical | 0–8 | 0–12 after bend | 15–30 outward |
| Nominal row × tree spacing | 3.5 × 1.5 | 3.5 × 1.5 | 3.2 × 1.0 |

Leader counts and nominal planting configurations are literature-informed; spindle and V height ranges are informed by independent background literature. Chandelier height and all fine geometry remain assumptions. Planting spacing is metadata, not a hard crown boundary.

Spindle: one dominant axis, 2–5 larger low scaffolds, row-biased azimuth, shorter upper laterals. Chandelier: three upright leaders in soft XZ plane, outer leaders offset 0.35–0.55 m from central leader; basal bends and fork heights vary. V: four leaders, two per side, separated along X; y approximately ±(z-fork_z)*tan(angle). Derive opening from height/fork/angle or derive angle from opening; reject incompatible combinations. Soft envelopes permit limited excursions but prevent gross violations.

| Organ | Basal diameter (m) | Length (m) |
|---|---|---|
| Leader | 0.03–0.10 | determined by target height |
| Scaffold/mature lateral | 0.01–0.05 | 0.15–1.00 |
| Secondary lateral | 0.004–0.020 | 0.05–0.40 |
| Mature spur | 0.004–0.015 | 0.02–0.12 |
| New spur | 0.002–0.006 | 0.01–0.05 |
| Retained one-year long shoot | 0.003–0.010 | 0.10–0.45 |

Additional provisional defaults: mature lateral density 3–6 per metre of eligible leader (lower scaffolds counted separately); secondary density 2–5 per metre of eligible mature lateral; spur density 8–20 per metre of eligible mature wood; spur complexes 1–3 short child axes, probability 0.25; retained long shoots 0–2 per metre; pruning stubs 0–2 per metre, length 0.01–0.06 m. Lateral insertion angle 40–85 degrees relative to parent tangent, child base radius at most 0.65 parent local radius; natural tip radius 0.15–0.4 base radius (positive floor), cut tip retains finite local radius. These are exploratory values, not empirical findings. Densities are expected rates, not mandatory counts; enforce attachment spacing and parent size. Avoid excessive complexity and runaway recursion. Start with centerline steps 0.02–0.05 m for structural axes, 0.003–0.01 m for spurs, adaptive to curvature/length; 12 tube sides initially. Test and revise based on synthetic geometry checks, not held-out real data.

## Libraries and meshing
Core: NumPy, SciPy, PyVista (VTK), PyYAML. pytest for development. Use PyVista polyline + point radius scalars + tube(scalars="radius", absolute=True, n_sides=12, capping=True).triangulate(). Verify API and absolute radius behavior with a straight known-radius test. Use library interpolation, rotations, spatial queries and mesh I/O. Avoid custom tube extrusion. Attach integer branch_id, organ_type, wood_class, branch_order, tree_id and pruning-cut face flag (only actual cut faces); local radius as point data if reliable. Parent ID via skeleton lookup or cell data. Preserve labels when combining meshes; test. Use VTP as labelled native format, JSON/NPZ for skeleton and metadata, PLY/OBJ optional interoperability with documented label loss. PyVista viewer supports categorical coloring and skeleton overlay. Separate capped tubes overlap at junctions: not a watertight union, no reliable total external area/volume or unbiased surface sampling. Later consider Trimesh + Manifold3D for union, test label transfer; Open3D for ray casting. PlantGL/OpenAlea are optional alternatives, not required dependencies.

## Scene and future extensions
Scene objects independent of Tree; support posts, bamboo, wires, ties and arbitrary imported meshes with transforms, units, object IDs and semantic classes. Physical support geometry is separate from optional training curves/planes. Do not require support meshes to generate a tree. Later shoot growth, foliage, pruning, LiDAR and orchard scenes operate on persistent skeletons and scene objects.

## Suggested layout and first milestone
src/treemaker/{model,branch,generator,training,meshing,visualization,io,scene}.py; presets/ for YAML; tests/ and examples/. Keep modules small and combine if simpler. Establish pyproject.toml and editable install, package presets. Start with model, branch generator, spindle framework and tube mesh; then laterals, spurs and pruning; then chandelier and V. Provide runnable example/CLI with system, seed, optional height and output directory, interactive view opt-in and headless export. Proposed API generate_tree(system="free_spindle", seed=42), mesh_tree(tree), show_tree(tree, color_by="organ_type"). No code exists yet.

Acceptance: same seed/config/version yields same skeleton; different seeds vary; connected acyclic topology, correct leader counts, valid attachments, positive finite radii, finite vertices, nondegenerate faces, correct absolute tube radius, plausible dimensions and wall constraints, semantic labels survive VTP roundtrip. Test all three systems across several seeds, no GUI required for tests. Record limitations. First implementation need not solve smooth junctions or sensor simulation.

## Research starting points
See docs/orchard_background.md for Belgian architecture literature (verify full texts before claiming precise empirical values). Procedural inspiration: Runions et al. 2007 https://www.algorithmicbotany.org/papers/colonization.egwnp2007.pdf ; Palubicki et al. 2009 https://algorithmicbotany.org/papers/selforg.sig2009.html ; Prusinkiewicz & Lindenmayer https://algorithmicbotany.org/papers/abop/abop.pdf . Domain randomization: Tobin et al. https://arxiv.org/abs/1703.06907 . PyVista tube API: https://docs.pyvista.org/api/core/_autosummary/pyvista.PolyDataFilters.tube.html . These inspire the design; no full biological model is required.
