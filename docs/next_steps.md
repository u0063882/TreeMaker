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
