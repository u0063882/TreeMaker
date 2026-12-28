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

## Implemented spindle and V-hedge presets (December 2026)

Evidence: literature, aggregate manual circumferences (pcfruit, winter), and winter 2024 ZED X photographs with depth maps. Presets hold general rules; no individual tree is copied. Photographs are divided into a tuning and a held-out set.

| Feature | V-hedge | Spindle | Evidence |
|---|---|---|---|
| Planting | 3.2 x 1.0 m | 3.5 x 1.5 m | project slide |
| Permanent wood | 4 leaders, two per side | 1 leader, 3-4 low scaffolds | [1,4,6,7], photographs |
| Leader / scaffold origin | 0.63-0.75 m | 0.50-0.80 m | [1,6], photographs |
| Tree height, simulated mean | leaders 2.3 m, young wood to about 2.7 m | about 3.2 m | photographs: median top 2.8 m and 3.3 m; [6]: 2.75 m and 3.40 m |
| Opening at leader tops | 1.15 m | - | depth maps; [8] gives 1.4 m |
| Posts | V frame with crossbeam every 6 trees, diameter 7.5 cm | one stake per tree, diameter 7.2 cm, about 2.1 m | measured diameters; form from photographs |
| Bamboo | diameter 2.9 cm, from soil to leader top | none | measured diameter; form from photographs |
| Wires | two per side, 0.88 and 2.20 m | none | photographs |

V-hedge leader diameters at 10 cm from the stem and at 1.6 m height are sampled jointly (r=0.89, n=7 trees). Some trunk circumferences include loose netting, so trunk diameter may be biased upwards. Chandelier bamboo (3.0 cm) and post (8.7 cm) diameters also follow the measurements; see below for further chandelier changes.

Photographs further motivate long, nearly horizontal spindle scaffolds, a crooked leader above the stake, pruning knuckles with tufts of short twigs, and upright forked wood at the leader tops. Assumptions remain for V leader spacing along the row (0.5 m, half the tree spacing), all branch lengths, angles and densities, knuckle size, and crossbeam height. One field and one winter are represented.

The chandelier preset was also revised: leaders end near 2.9 m instead of 3.2 m, the fork is at 0.68 m, and bamboo poles are tied to the leaders and end at 2.8 m. The earlier version is available from Git (tag v0.1.0-winter-baseline).

Comparison with experimental/compare_stereo.py, 12 synthetic views per system. Cover is the summed absolute difference of wood cover by height (1.9-3.6 m) relative to the photographs; width is the difference in apparent wood width classes.

| System | Usable tuning / held-out photographs | Cover, tuning | Cover, held-out before | Cover, held-out now | Width, held-out now |
|---|---|---|---|---|---|
| Spindle | 10 / 5 | 0.12 | 0.17 | 0.15 | 0.05 |
| Chandelier (before height taper) | 6 / 6 | 0.20 | 0.59 | 0.22 | 0.06 |
| V-hedge | 7 / 2 | 0.17 | 0.42 | 0.33 | 0.07 |

Held-out photographs show the same rows on the same day and partly the same trees, so they detect overfitting to single images but not to this field. A different field or year is the real test. Stereo depth thickens thin branches; ground is assumed level. An earlier comparison with an assumed camera (740 px, 1.7 m high) was biased and is superseded: the measured camera is 770 px and 1.4-1.5 m high, about 2.7 m from the row line. For the V-hedge the front leaders are about 1.8-2.2 m from the camera.

Chandelier height taper (28 December 2026): side wood now shortens towards the top (height_taper 0.3; previously 0). Tuning set only, 12 synthetic views per run; the held-out set has not been rerun for this version.

| Orchard seeds | Cover, before / after | Excess 2.4-2.7 m, before / after | Width, before / after | Top height, before / after (photographs 3.26 m) |
|---|---|---|---|---|
| 101-104, used to choose the value | 0.21 / 0.12 | 38 % / 22 % | 0.05 / 0.10 | 3.17 / 3.06 m |
| 201-204, new | 0.21 / 0.12 | 43 % / 23 % | 0.06 / 0.10 | 3.15 / 3.04 m |

The value is tuned on six photographs, not measured on branches. It trades a poorer wood-width match, with too little wood thinner than 2.5 cm, for a better cover match. Stronger tapers (0.5, 0.7) and a lower share of long branches (15, 10, 7 % instead of 22 %) made width worse without a clear overall gain.

Chandelier bamboo, read by eye on the same six photographs (n=37 pole tops, 36 offsets; poles may repeat between photographs): top 2.78 m (SD 0.12), 0.12 m above the upper wire (SD 0.03), wire at 2.66 m. Preset heights (2.80 and 2.65 m) agree. Along-row distance between pole and leader axes at 2.4 m is 4.1 cm (SD 2.6) against 1.3 cm simulated; correcting this alone raises the excess to 48 %, so it is not applied yet.

Remaining differences: chandelier wood cover is about 20 % too high between 2.4 and 2.7 m, and V-hedge cover is too high at 2.0-2.2 m; spindle low limbs carry less wood than in the depth maps.

Literature disagrees on scaffold number (two [4], 3-5 [6], 4-6 [7]); use --scaffolds. Reference [6] could not be re-read in full; its figures come from the earlier review and an indexed excerpt.

## Comparison with real stationary LiDAR (28 December 2026)

Seven tuning scans of the winter 2024 chandelier rows (OS0-128, 2048x10, about 180 degree window, 11 frames each) against three simulated positions in a flat synthetic block with the same beam geometry, 1.77 m sensor height and about 3.0 m to the facing row. Nine scans remain unopened as held-out set (experimental/private/lidar_split.json, local only). Values are percentages of all rays unless stated.

| Statistic | Real mean (range) | Ideal | Footprint, random | Optical, random | Optical, strongest, 16 samples |
|---|---|---|---|---|---|
| Rays with a return | 60.4 (58.6-63.5) | 55.8 | 53.0 | 40.3 | 61.5 |
| Points above 0.3 m | 25.2 (22.7-27.3) | 15.4 | 15.3 | 9.5 | 23.8 |
| Facing row | 10.4 (7.5-12.4) | 6.0 | 5.9 | 5.5 | 10.5 |
| Returns at 10-20 m | 6.1 (5.2-7.0) | 6.9 | 6.4 | 0.6 | 6.1 |
| Returns at 20-60 m | 1.0 (0.9-1.1) | 1.2 | 0.6 | 0.0 | 0.5 |
| Intermittent pixels | 2.6 (2.0-3.6) | 0 | 19.4 | 39.9 | 0 |

The minimum target share of 3 % was chosen from 3, 10 and 25 % on these scans; it is tuned, not measured. Agreement depends on both trees and sensor model, so it does not validate either alone. Remaining differences: no intermittent pixels, too few returns beyond 20 m, slightly too many at 4-10 m.

Range noise: --noise measured gives sigma = sqrt(5.3^2 + (1.3 r)^2) mm at range r (m), rounded from a joint fit to ground and wood below 1.2 m in the same seven scans (1.4-20 m; pixels with more than 150 mm spread excluded). Fitting on six scans and predicting the seventh gives 15 % error, against 52 % for constant noise. Frames are uncorrelated, which points to sensor noise rather than slow wind motion. Beyond 20 m the curve is extrapolated. The default stays 10 mm at all ranges.

| Median frame-to-frame noise (mm) | Real mean (range) | Simulated, measured noise |
|---|---|---|
| Ground 1-3 m | 5.8 (5.6-5.9) | 6.4 |
| Ground 3-6 m | 6.5 (6.3-6.9) | 7.5 |
| Ground 6-12 m | 10.1 (8.9-12.7) | 11.3 |
| Above 0.3 m, 1-3 m | 7.8 (6.6-9.4) | 6.3 |
| Above 0.3 m, 3-6 m | 9.7 (9.1-10.3) | 7.3 |
| Above 0.3 m, 6-12 m | 15.1 (14.3-16.0) | 11.7 |

Wood is noisier than ground in the real scans, mainly higher in the trees; edges and thin twigs are a likely cause and are not modelled.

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
