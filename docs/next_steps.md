# Next steps in detail

Ordered by expected value for GreenSpray. Each step names its check, so that it can be closed on evidence. TODO.md remains the full list.

## 1. Test on another field or year
The strongest check against overfitting. Run compare_stereo.py on winter photographs of a row or year that never informed a preset, using its own split file with everything held out.
- Check: differences close to those in docs/orchard_background.md. Much larger ones mean that presets describe one field, and variation between orchards should be widened.

## 2. Close the remaining gaps, on the tuning set only
- Chandelier: height taper 0.3 reduced the excess wood cover between 2.4 and 2.7 m from about 40 % to 20-25 %, which is accepted for now. Optional: thinner side branches (base diameter 1.6-3.6 cm is assumed), then poles about 4 cm beside the leaders. See docs/orchard_background.md.
- Spindle: more fruiting wood on low limbs.
- V-hedge: retake a few photographs with level camera and visible ground; only two held-out ones are usable.
- Change one rule at a time, and open the held-out set once at the end.

## 3. Measure what is still assumed
One hour in the field for each system, about ten trees each:
- V-hedge: distance between leader planes at 1.0 and 2.4 m; distance between leaders along the row; crossbeam height.
- Spindle: number, length and height of low scaffolds; stake height.
- All: number of side branches and spurs on a marked 0.5 m of leader; tree height.
- Check: replace the corresponding prior, record mean, SD and n in docs/orchard_background.md. Do not store individual trees in the repository.

## 4. Compare with real LiDAR on aggregate statistics
Split scans by row into tuning and held-out sets, as for photographs, and keep the application test data out. Compare returns by height, return share of wood, ground and supports, range noise on a post, and nearest-neighbour spacing.
- Done for seven winter chandelier tuning scans; --returns strongest was added as a result (docs/orchard_background.md). --noise measured adds range-dependent noise from the same scans. Open: intermittent returns, extra noise on thin wood, spindle and V-hedge, then the held-out scans once.
- Check: report per statistic for synthetic ideal, footprint and optical modes. This shows which sensor effects matter before modelling more of them.

## 5. First training dataset
```powershell
python generate_dataset.py outputs/dataset_v1 --orchards 8 2 2 --orchard-args "--rows 4 --count 8 --bark" --scan-args="--trajectory turn_example.yaml --terrain-following --mode optical --samples 16"
```
- Start with --orchards 1 0 1 to measure disk space and time.
- Report results per training system, and train on two systems while testing on the third to see how well a model generalizes.
- Compare training on ideal and optical scans, tested on real data.

## 6. Vehicle dynamics
Replace nominal speed ramps (about 5.6 m/s2 peak in the example turn) with limits from recorded tractor data; use Allan variance of the real IMU for noise and bias drift.

## 7. Leaves and fruit
The project measures three moments per year, so foliage matters for spraying. Suggested order: leaves as single oriented quads on spurs and shoots with a target leaf area, then fruit, then growth between dates. Keep woody geometry and IDs identical between dates, so that the same tree can be followed through the season.
- Check: leaf area per tree and canopy porosity against literature or field values.

# Requested additions (28 December 2026)

Not yet ranked against steps 1-7. Only step 11 has been started; the user gave it first priority. Use existing open-source tools where they fit; check licence and dependencies before installing any, because this repository is public.

## 8. Unpruned winter trees
The end-of-season recordings of 10 December 2024 (ZED snapshots and point clouds) show trees before pruning, with many thin young shoots standing upright.
- First decide which images are for tuning and which stay held out. They come from a different winter than the February 2024 photographs, and new seasons were meant to be held out entirely.
- Add pruning state as an option (pruned stays the default): more and longer one-year shoots, upright, on leaders and side wood.
- Check: shoot count, length and angle, and wood cover by height, against the tuning images; default output unchanged.

## 9. Formal branch generation rules
The presets already hold grammar-like rules: each entry in `productions` gives parent types, spacing, angle, length and radius. What is missing is a written definition, repeated growth over years, and pruning and tying as explicit steps.
- Candidates: [L-Py](https://github.com/openalea/lpy), an L-system framework in Python (GPL-compatible CeCILL licence according to its README), and [lpy_treesim](https://github.com/OSUrobotics/lpy_treesim), which builds on it for trellised fruit trees with derive, tie and prune steps and labelled meshes. No licence was found on the lpy_treesim page, so ask its authors before reusing code; the approach can be studied.
- First write down the present rules as a grammar. Then make one small trial in a separate environment before choosing between L-Py and extending the present generator.
- Check: fixed seeds stay reproducible, tree and branch IDs, parents and roles are kept, and wood cover is no worse than now. Supports steps 7, 8 and 12.

## 10. Canopy swelling from winter to summer
Snapshot scans exist for all three systems in winter, spring and summer 2024.
- Fix the spring and summer tuning and held-out scans before opening them.
- Measure per system and season: canopy width and height, returns by height, and how far the beam passes into and through the row. Compare averages over many trees, since scans of different dates may not show the same trees.
- Candidate: [py4dgeo](https://github.com/ssciwr/py4dgeo) for distances between point clouds of two dates. It needs aligned clouds, so it is only useful where the same trees can be matched.
- Use the measured growth to set leaf and shoot amounts in step 7.
- Check: simulated winter-to-summer change against tuning scans, then the held-out scans once.

## 11. SLAM on moving recordings
First version done: `experimental/slam.py` for real and simulated recordings. Method, results and data used are in docs/slam.md.
- Works with unchanged settings on winter chandelier, spindle and V-hedge and on one summer drive with GPS. People are filtered out of the map.
- Simulated branches were too clean. Signal noise, beam offsets and merging of close surfaces are now options and close over half of the blur gap (docs/slam.md). Left: extra jitter while driving (more sensor sway in vehicle.yaml, wind), then twig density.
- A second round over the whole drive halves the largest error in simulation; on the real 14:26 drive the gain is about 2 mm. A more realistic simulated sensor gives a largest error of 6 cm. Next check: a few surveyed targets in the orchard, as real accuracy is still unknown.
- GPS can place the map or correct slow drift. On the summer drive the GPS seems to wander by tens of centimetres, so correction needs a better GPS log (fix quality, antenna position) and a longer drive to be of use.
- Long drives: loop closure with the same pose optimizer. Repeating rows look alike, so check for slips along the row.

## 12. Belgian grape vineyard
A new system next to chandelier, spindle and V-hedge, using the same mesh, label and scan steps.
- Decide first: training method (vertical shoot positioning with Guyot pruning is a likely start, but this is an assumption), season, and whether field data are available.
- Needed: trunk and cane shape, row and plant spacing, posts and wires. Take them from literature or measurements and record the source.
- Check: geometry and label tests, plus a scan with the existing LiDAR pipeline. Realism stays unverified until there are real vineyard data.

## 13. LiDAR reflectance returns
Reflectance per material and signal strength are already simulated, but the values are provisional and not comparable with sensor output.
- Read reflectivity, signal and near-infrared from the winter tuning scans, against range and angle, for ground, wood, posts and wires. Near-infrared is mostly ambient light, so treat it separately.
- Then fit material values and the signal curve, and export the same fields as the sensor. Keep this optional and keep current defaults.
- Related gaps: intermittent returns, too few returns beyond 20 m and extra noise on thin wood.
- Check: distribution by material and range against tuning scans, then the held-out scans once. Without targets of known reflectance this matches the sensor output, not true material reflectance.

## 14. Meshes from point clouds (proposal, 28 December 2026; nothing built)
What exists: the user's Rhino 8 ShrinkWrap route (15 mm edges, -5 mm offset, smoothing 1, point inflation, then 75 % fewer faces) and earlier research on open alternatives, both in the GreensprayAI repository (docs/rhino_reference.md, docs/shrinkwrap_research.md).
- Measured truth: RefManualMeasurements.xlsx, circumferences of 6-7 trees per system at fixed places (trunk at 30 cm, branches 10 cm from the trunk, leader at 1.6 m; trunks may include netting). It is stored with the field trial of 10 December 2024, so it belongs with the December scans (Data/2024/miscellaneous), one growing season after the February scans. The copy in GreensprayAI is identical to the original.
- Rows: V-hedge 11 in both the measurements and the February scans; spindle measured in row 7, scanned in rows 6 and 7; chandelier noted as "6 (doublecheck, same row as always)" while the scans are in row 7. An earlier note says there is no exact link between measured trees and scans, and no list says which tree each December scan shows. Possible key: posts are listed as pole 1 and 5 (chandelier) and pole 1 and 7 (V-hedge), which suggests trees were numbered from a post; the direction is not stated. Until the user confirms this, compare averages per system only.
- Choose the point treatment on the February tuning scans, then test it once on the December scans.
- Two products: a closed canopy envelope (CGAL Alpha Wrap, or Rhino itself as reference) and wood with true thickness (centre lines with fitted radii, using the existing tube mesher). A wrap encloses noise, so it cannot give branch thickness by itself.
- Order: first measure diameters from static tuning scans with measured, sharp, 3+ hits and sharp 3+ hits points. Then both meshes on simulated scans, where the truth is known, then on real tuning scans.
- Learned methods: Shape As Points (objects, grid up to 256), NoKSR, NKSR and Axolotl3D were not trained on trees. Smart-Tree (MIT, predicts centre line and radius per point, trained on synthetic trees) fits better, as TreeMaker can produce its labels. Try it only against the simple baseline.
