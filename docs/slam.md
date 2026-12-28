# SLAM on moving recordings

Status 28 December 2026: one set of settings works on simulated drives, on winter drives in all three training systems (27 February 2024) and on one summer drive with GPS (16 July 2026). There is no surveyed truth, so accuracy on real data is unknown; only repeatability is measured. The full development notes, with rejected ideas, are in this file at commit a775909.

## Use
From `experimental/`, for a recording (pcap/osf) or a folder written by multisensor_scan.py:
```powershell
python slam.py <recording.pcap or scan folder> --output outputs/slam_run --gif
```
Needs `ouster-sdk` (2.0.0 tested). Writes report.json, trajectory.tum, column_poses.npz, map.ply/.vtp, map.png and map.gif. `--repeatability` adds two runs on separate halves of the beams.

People and other moving things are removed from the map and saved as moving.vtp; `--keep-moving` leaves them in.

GPS is optional and never used inside SLAM. A .h5 or .csv with the same name as the recording (a -000 ending is ignored), or gnss.npz in a simulated folder, is used automatically to place the map; `--no-gps` prevents that. A file with another name must be given:
```powershell
python slam.py <recording.pcap> --output outputs/slam_gps --gps <file.csv or .h5> --gps-use align
```
- `--gps-use compare` only reports, `align` (default) places the map on GPS without changing its shape, `correct` also bends the path slowly in the horizontal plane. Use `correct` only with GPS that is better than SLAM.
- File: time (s), lat, lon and optionally alt; the names in the GreenSpray .h5 files work, but .h5 needs `h5py`. A simulated folder's gnss.npz also works.
- `--gps-clock search` finds the time difference from the speed pattern, if both recordings started within 3 s of each other. `--antenna X Y Z` is the antenna in the sensor frame.
- Coordinates become metres east and north around the median GPS position; that position is in report.json, so do not share that file without thinking.

## Structure (src/treemaker/slam/)
| File | Role |
|---|---|
| recording.py / simulated.py | Same interface for real and simulated frames, IMU and (simulated) truth |
| engine.py | Runs a recording through the SDK engine or gyro.py |
| gyro.py | Gyroscope motion compensation on SDK matching parts (default) |
| trajectory.py | Column poses, export, errors against truth |
| refine.py | Second round: fits every sweep to scans of other moments (`--no-refine` skips it) |
| sharpen.py | Extra positions pulled together across branches, for the viewer (`--no-sharpen` skips it) |
| checks.py | Hidden returns, gyroscope, beam-half agreement |
| mapping.py / render.py | Measured-point map; map image and GIF |
| moving.py | Finds people and other moving things by looking through the places where they stood |
| gps.py | Reads GPS; compares, places or corrects a finished path |
| viewer.py | Interactive playback or finished map, used by experimental/scan_viewer.py |

Adapted from `dynamic/` in the GreensprayAI repository. Not taken over: stationary registration, meshing, Rhino export, leaf/wood colours and GitHub publishing.

## Method and why
1. **Matching with the gyroscope** (gyro.py). The sensor sways up to 2.3 degrees within one 50 ms sweep. The SDK engine alone corrects that one sweep late: jumps of 0.25 m on 14:26, and a slip of 11 degrees on the spindle drive. With the gyroscope, sideways jitter fell from 20 to 4.5 mm; the accelerometer gives about 4 mm.
2. **Ground at most 20 % of the matching points.** Beam rings on smooth ground look the same everywhere. Largest error on the simulated U-turn: 0.30 to 0.09 m.
3. **Second round** (refine.py). Every sweep is matched once more to scans at least 6 s earlier or later; kept only if hidden points fit better. That check chooses the result, so it is not fully independent.
4. **People filter** (moving.py). A place is empty if most scans that could see it look straight through it; only body-sized groups are removed, from the map only.
5. **Map** (mapping.py). 1 cm detail on standing things scanned from within 8 m, 4 cm elsewhere, with a `hits` count per point.
6. **Sharp view** (sharpen.py). Points move towards the middle of their neighbours within 4 cm, across a branch and never along it. For looking only: twigs collapse to their centre line.

Matching voxel 0.15 m, range 1-25 m; 0.05-0.1 m matched worse. About 0.2 s per frame. Let the sensor stand still for a second at the start and end: simulated drives that start at 1 m/s lose 0.15-0.3 m.

## Results
| Simulated U-turn, about 21 m | Cleaner sensor (`--noise measured`) | Realistic sensor (all options below) |
|---|---|---|
| Largest error | 3.8 cm | 6.2 cm |
| Error per 5 m | 1.1 cm, 0.08 deg | 1.6 cm, 0.11 deg |
| Hidden points at another moment, median | 7.9 mm | 9.2 mm |

Before the second round the cleaner sensor gave 7.4 cm; the SDK engine alone 36 cm.

| Real drive | Length | Largest speed: SDK engine / ours | 1-4 Hz movement x/y/z: SDK / ours / accelerometer (mm) |
|---|---|---|---|
| Chandelier 14:26 (tuning) | 20.6 m | 2.8 / 0.93 m/s | not listed |
| Chandelier 15:19 (test) | 20.6 m | 1.8 / 1.4 m/s | 18,19,24 / 7,6,9 / 5,6,9 |
| V-hedge 15:05 (test) | 10.6 m | 4.7 / 1.0 m/s | 30,20,20 / 5,5,6 / 4,4,5 |
| Spindle 12:35 (test) | 19.6 m | 3.7 / 0.6 m/s | 43,31,4 / 4,4,3 / 3,3,2 |

- Two runs on separate halves of the beams differ at most 7.3 cm on 14:26 and 1.6 cm on 15:19.
- Rows come out parallel within 0.7 degrees, 3.1-3.6 m apart.
- The loop in 15:19 (18-30 s) is real, not drift: the sensor goes about 3 m into the next alley and turns back.
- Thin pieces on 14:26 seen again after more than 10 s are shifted 15 mm (median), 29 mm (90 %). Constant distance or clock errors do not explain this.
- Summer drive with GPS: speed correlation 0.99, length 23.6 against 23.8 m, distance to GPS 0.16 m (median), 0.47 m at most. Probably the GPS wanders, as trees fit worse after bending the path to it. Antenna position and fix quality are unknown. GPS height only sets the level of the map.

People filter: standing points within 30 cm of the path fell from 75,198 to 59 (14:26), 99,168 to 337 (spindle), 8,047 to 962 (V-hedge) and 3,003 to 1,007 (15:19). Points above 2.2 m wrongly removed: 0-1.1 %. It misses people seen only briefly or at the very end.

## Can single branches be told apart?
Yes, when they are a few centimetres apart; twigs look thicker than they are, mostly through beam width.

| Simulated U-turn, near the path, cleaner sensor | Measured | Sharp | 3+ hits |
|---|---|---|---|
| Points more than 15 mm off the true wood | 22 % | 7 % | 4 % |
| True wood with a point within 15 mm | 99.5 % | 89 % | 53 % |

3+ hits was measured before the second round. On the real 14:26 drive the sharp view gains less: two halves of the scans agree within 3.8 mm (median, was 6.3), but 7.8 % of the points are more than 15 mm apart (was 6.2 %). The user finds that 3+ hits often looks more real there (28 December 2026). Dropping weak edge hits (Demol et al. 2022, Silva Fennica 10550) removes stray points without moving any, so it may suit diameters better; not built in.

## Sensor effects in the simulation
Options of multisensor_scan.py and footprint_scan.py, all off by default:
- `--noise signal`: standard deviation sqrt(3.75^2 + 5.47^2 r^2 / reflectivity) mm, r in m, reflectivity in percent. Fitted to the seven chandelier tuning snapshots; typical error 10 % on a scan left out of the fit, against 40 % for noise from range only. Needs `--mode optical` or `--materials`, whose reflectances are provisional.
- `--beam-offset-mm 1.2`: constant offset per beam; the two halves of 14:26 agree (correlation 0.89). One sensor.
- `--merge-depth 0.9`: surfaces close together in one beam blend into one point between them, fading to zero at this depth. Floating points at gaps of 0.12-0.8 m in the tuning snapshots: 32-40 %; simulated 35-47 %, and 9-14 % without the option.

Stationary noise in 12 classes of range and reflectivity differs from the tuning snapshots by 16 % on average (was 26 %); weak returns at 3-6 m are still 39 % too quiet.

Same simulated drive, effects added one at a time:
| | Jitter, all / bright returns | Floating | Blur, thinnest direction | Line-shaped when sharpened |
|---|---|---|---|---|
| Range-only noise | 6.5 / 6.0 mm | 0.4 % | 10.7 mm | 48 % |
| + signal noise | 6.1 / 4.9 mm | 0.5 % | 11.3 mm | 48 % |
| + beam offsets | 6.2 / 4.9 mm | 0.6 % | 11.3 mm | 48 % |
| + merging | 6.9 / 5.1 mm | 2.5 % | 13.0 mm | 28 % |
| Real 14:26 | 9.2 / 7.7 mm | 2.5 % | 14.6 mm | 12 % |

Merging matters most, beam offsets hardly. Bright returns jitter about 5 mm with a still sensor and 7.7 mm on the drive, so the rest probably comes from driving (path wobble, timing) or moving branches. Denser or rougher real twigs were not separated.

The simulated drive (from `experimental/`, any recent chandelier scene; output folder must be empty):
```powershell
python multisensor_scan.py --scene outputs/chandelier.vtp --trajectory uturn_example.yaml --terrain-following --mode optical --returns strongest --samples 16 --noise signal --beam-offset-mm 1.2 --merge-depth 0.9 --output outputs/sim_uturn_newnoise
```

## Open
- True accuracy: a few surveyed targets in the orchard.
- The remaining sim-to-real gap: jitter while driving, wind, twig density.
- Viewer: point size follows the zoom but not a physical size, so trees look fatter from far away. Draw points with a fixed size in metres.
- Loop closure on long drives; people who are seen only briefly; GPS with fix quality and antenna position.

## Data used
| Recording | Status |
|---|---|
| Winter chandelier 14:08 (standing, 5 s) and 14:26 | Tuning |
| Winter chandelier 15:19:45, V-hedge 15:05:09, spindle 12:35:00 and 12:38:43 (standing, 7 s) | Opened once as a test; do not tune on them |
| Summer 16 July 2026 with GPS | Example from the user; only the clock search and GPS default were chosen with it |
| Winter chandelier 15:19:08, other V-hedge drives, spindle 12:08:59, all spring, summer 2024 and 2025 drives | Unopened; ask the user first |
