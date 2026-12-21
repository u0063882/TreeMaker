# Belgian orchard architecture: background and modelling specification

## Scope and evidence

Initial reference: mature Conference pear (Pyrus communis), on quince rootstock. This is a working species assumption, not confirmation of the photographed cultivar. Focus on dormant, pruned, individual trees. The supplied winter photographs show irregular woody axes, short fruiting spurs, pruning stubs, trained leaders and support structures. They are qualitative references, not calibrated measurements. Supports are not part of the tree mesh.

## Literature findings

Belgian pear production uses Quince C and Quince Adams, with intensive systems often reaching 2,500–3,000 trees/ha [1]. A pcfruit trial established in 2002 compared seven Conference systems and was reported after twenty years [2,3].

| System | Row spacing (m) | In-row spacing (m) | Nominal trees/ha | Evidence |
|---|---:|---:|---:|---|
| Free spindle | 3.5 | 1.5 | 1905 | [3,4] |
| Free spindle (denser) | 3.5 | 1.25 | 2286 | [5] |
| Three-armed chandelier | 3.5 | 1.5 | 1905 | [3] |
| V-hedge | 3.5 | 1.25 | 2286 | [4] |
| Intensive V-hedge | 3.2 | 1.0 | 3125 | [3] |

Density = 10000 / (row spacing * tree spacing), rounded. Excludes headlands.

### Free spindle

One dominant upright axis, lower scaffolds and smaller upper laterals. Belgian sources describe different spindle variants: a row-oriented free spindle with two principal laterals [4], and a related bush-spindle with 3–5 substantial branches originating 0.5–1 m above ground [6]. The latter study measured nine-year-old trees at 3.40 ± 0.11 m. A grower reference gives approximately 3 m height [7]. Do not conflate all spindle variants; make scaffold count configurable.

### Three-armed chandelier (candlestick)

Three leaders per tree are explicitly documented in the Belgian trial [2,3]. Model a common basal trunk with three predominantly vertical axes distributed along the row. The precise branching height, leader spacing, whether outer arms originate at identical heights, and mature height are not established by the accessible trial abstracts. The planar form is a modelling interpretation requiring confirmation against field measurements.

### V-hedge

Four permanent leaders from a common stem, two per side of the row [1,6]. Bamboo supports and wires guide them into inclined planes; pruning restricts large side branches. The geometry study measured height 2.75 ± 0.10 m [6]. A grower reference describes roughly 2.5 m [7]. Nursery heading at 0.70–0.80 m is reported [1], but is not a measurement of mature fork height. An Australian extension guide describing Belgian practice reports a 2 m height and 1.4 m opening [8]; this is an alternative configuration, not necessarily the same trees as [6].

## Provisional simulation parameters

The following are engineering priors, NOT measured Belgian population distributions. Ranges are initial configurable bounds; defaults are illustrative. Height priors for spindle and V are informed by [6,7]. All diameter, angle, width and spur priors require calibration.

| Parameter | Spindle | Chandelier | V-hedge |
|---|---|---|---|
| Height (m) | 2.8–3.6 | 2.8–3.5 | 2.3–3.0 |
| Default height (m) | 3.2 | 3.2 | 2.75 |
| Permanent leaders | 1 | 3 | 4 |
| First scaffold/fork height (m) | 0.5–1.0 | 0.5–0.9 | 0.5–0.8 |
| Basal trunk diameter (m) | 0.08–0.18 | 0.08–0.18 | 0.08–0.18 |
| Along-row envelope width (m) | 1.0–1.8 | 1.0–1.6 | 0.8–1.3 |
| Across-row envelope width (m) | 0.6–1.2 | 0.3–0.8 | 1.2–2.0 |
| Leader inclination from vertical | 0–8° | 0–12° after basal bends | 15–30° outward |
| Short spur length (m) | 0.02–0.12 | 0.02–0.12 | 0.02–0.12 |

Envelope widths are soft constraints, not planting distances. Adjacent trees may overlap along rows. For V geometry, derive plane slope from fork height and target opening (or vice versa); do not independently sample incompatible dimensions. Chandelier outer leader spacing can initially be 0.35–0.55 m from central leader. No field-calibrated probability distributions are available yet.

## Coordinate system and shape constraints

X along row; Y across row; Z vertical. Origin at trunk base. SI units.

- Spindle: one continuous dominant axis; row-biased lower scaffold azimuths; taper lateral lengths with height; retain irregular smaller shoots.
- Chandelier: three axes in a soft XZ plane; outer arms bend away from trunk then turn upward; vary fork heights and curvature without losing three-leader topology.
- V-hedge: two axes per side, constrained near planes y = ±(z - fork_height)*tan(angle) above the fork. Separate same-side axes along X to avoid coincident geometry. Use soft deviations from the planes and preserve a common trunk.

## Generation strategy

1. Sample tree-level parameters using a seeded random generator.
2. Create trunk and permanent leader centerlines using curved polylines or splines.
3. Generate scaffold branches, secondary branches, short fruiting spurs and occasional pruning stubs. Condition branch placement, length, direction and taper on branch order, height and training envelope.
4. Apply pruning-like limits and reject severe unintended intersections. Do not enforce artificial mirror symmetry.
5. Sweep tapered cross sections along centerlines using stable transported frames. Cap exposed tips; distinguish cut ends from natural tapered tips.
6. Retain skeleton IDs, parent relationships, radius profiles, pruning state and parameters. Separate branch meshes are acceptable initially if explicitly documented; do not claim a watertight union or unbiased wood volume when junctions overlap.
7. Validate topology, dimensions, finite coordinates, triangle areas, seed reproducibility and system constraints. Export mesh and metadata; later sample by triangle area or ray cast from sensor poses.

This is constrained stochastic synthesis of a mature pruned tree, not yet a mechanistic annual growth model. Later growth simulation can build on the same representation.

## Seasonal extension

Winter: woody structure and spurs, no leaves. Spring: emerging leaves and new shoots. Summer: expanded foliage and shoot growth. Preserve persistent woody IDs and geometry across seasonal states, with explicit additions or pruning events. No leaf-area or phenology values are assumed yet.

## Calibration priorities

Measure tree height, trunk diameter at a defined height, fork heights, leader angles and spacing, branch diameter/length distributions by order, spur density, crown envelopes and pruning state. Record cultivar, rootstock, age and spacing. Confirm chandelier topology and distinguish free spindle from bush-spindle. Use scans and field measurements to replace priors; retain source and uncertainty per parameter.

## References

1. Deckers et al. (2017), High density pear planting in Belgium. https://doi.org/10.17660/ActaHortic.2017.1177.15
2. Vercammen, Gomand & Bylemans (2024), Twenty years’ experience with different planting systems for Conference pears. https://doi.org/10.17660/ActaHortic.2024.1403.2
3. Vercammen (2011), Different planting systems for Conference pear. https://doi.org/10.17660/ActaHortic.2011.903.97
4. Soil Service of Belgium hosted thesis, introduction, planting systems (PDF p. 17). https://www.bdb.be/files/sci201509.pdf#page=17
5. Janssens et al., Effects of regulated deficit irrigation on pear trees cv. Conference under temperate zone climate. https://www.bdb.be/files/sci200903.pdf
6. KU Leuven repository geometry study, section 2.2, Training systems (PDF p. 6). https://lirias.kuleuven.be/retrieve/fe90e6ba-39f4-4ef6-9510-c78eb627fbbf#page=6
7. Conference Pear, cultivation overview (industry source). https://pears-conference.com/en/teelt.htm
8. Horticulture Innovation Network, Training systems, V Hedge section (extension guide). https://www.hin.com.au/__data/assets/pdf_file/0010/17893/Training-systems.pdf#page=8

Evidence reviewed from accessible abstracts and indexed PDF excerpts; full-text verification and field calibration remain outstanding.
