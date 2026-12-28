# SLAM on moving recordings

Status 28 December 2026: works on one simulated U-turn, winter drives in all three systems (27 February 2024) and one summer drive with GPS (16 July 2026), all with the same settings. People are filtered from the map, and GPS can place the map. There is no surveyed truth.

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

## Findings
- Start and end with the sensor standing still for a second or more. The engine assumes standstill at first: simulated drives that start at 1 m/s lose 0.15-0.3 m in the first frames.
- Matching voxel 0.15 m, range 1-25 m. Real drive, first 25 s, rotation error against the gyroscope per second: 0.30 degrees at 0.15 m, 0.31 at 0.3 m, 0.63 at 0.1 m, 1.8 at 0.05 m.
- Motion compensation is essential: without it that error is 2.7 degrees.
- The SDK engine alone on the simulated U-turn (21.6 m): end error 0.02 m, largest 0.36 m, 0.038 m and 0.35 degrees per 5 m.
- The earlier .osf result beside the real 14:26 recording gives 5.53 m from start to end; ours gives the same. There is no surveyed truth.
- The 14:08 recording is stationary (5 s); final settings report 0.4 mm of movement.
- With the SDK engine alone, some frames of the real drive jump up to 0.25 m sideways and back within 0.1 s, which the accelerometer rules out. Cause: the sensor sways in yaw by up to 2.3 degrees within one 50 ms sweep, and constant-velocity compensation is one sweep late (yaw error 0.81 degrees against 0.70 of real yaw motion). Smoothing the path made the result worse, as the fast rotations are real.
- Remedy, now the default (`deskew="gyro"`, gyro.py): the gyroscope gives rotation within and between sweeps, on top of the SDK's matching parts. Sideways jitter (1-4 Hz) on the first 25 s fell from 20 to 4.5 mm; the accelerometer gives about 4 mm.
- Ground points hold the estimate back: beam rings on smooth ground look the same wherever the sensor is. Limiting ground to 20 % of the matching points (`ground_share`) cut the largest error on the simulated U-turn from 0.30 to 0.09 m and the error per 5 m from 3.7 to 1.6 cm; 5 % gives the same.

## Results with the final settings
| | SDK engine | Gyro and ground limit |
|---|---|---|
| Simulated U-turn: end / largest error | 0.02 / 0.36 m | 0.01 / 0.07 m |
| Simulated: error per 5 m | 3.8 cm, 0.35 deg | 1.5 cm, 0.15 deg |
| Winter 14:26: path length, top speed | 27.6 m, 2.8 m/s | 20.6 m, 0.93 m/s |
| Winter: beam halves apart at end / at most | 5.1 / 12.4 cm | 1.2 / 7.3 cm |
| Winter: rotation against gyroscope | 0.31 deg | 0.27 deg |

With gyro but without the ground limit the beam halves differ less (0.9 / 3.3 cm). The limit was kept for its clear gain against simulated truth. Beam-half agreement is repeatability, not accuracy; the gyroscope is no longer an independent check, as the default method uses it. Speed: about 0.2 s per frame, twice the recording time.

## Unseen drive (winter 15:19:45, settings unchanged)
39.4 s, probably hand-held: the sensor moves between about 1.2 and 1.7 m above the ground, turns up to 8.9 degrees between frames and is already moving in the first second.

| | SDK engine | Gyro and ground limit |
|---|---|---|
| Path length, top speed | 26.6 m, 1.8 m/s | 20.6 m, 1.4 m/s |
| Beam halves apart at end / at most | 1.9 / 3.9 cm | 1.0 / 1.6 cm |
| Movement at 1-4 Hz, x/y/z (accelerometer 5/6/9 mm) | 18/19/24 mm | 7/6/9 mm |
| Hidden returns, rms | 62.1 mm | 57.2 mm |
| Rotation against gyroscope, rms | 0.62 deg | 0.58 deg |

- The map shows six straight rows, parallel within 0.6 degrees and 3.4-3.55 m apart. The 14:26 map gives six rows, 3.4-3.6 m apart, also parallel within about 0.6 degrees. The SDK engine alone gives almost the same rows here; the gain is in the path and in point placement per frame.
- Floor cells seen in the first and last third of the drive differ by 1.8 cm in height (median, 102 cells).
- The gyroscope offset was learned during the drive (0.90, -1.24, -0.55 degrees/s) and matches the one measured at standstill in the 14:26 recording (0.87, -1.25, -0.56), so a standing start helps but is not essential.
- The loop in this path (18-30 s) looks like drift but is real: the sensor goes about 3 m into the next alley, turns and comes back. Heading from the gyroscope alone stays within 1.6 degrees of SLAM over the whole drive; the SDK engine, without IMU, started fresh at 17 s gives the same loop within 0.14 m (ours within 0.06 m); trees mapped after 17 s lie 3 cm (median) from those mapped before.
- Points touching the path near (1.7, 4.5) first appear in the last 1.5 s, about 27 s after the sensor passed. Probably a person walking into view; moving objects are not filtered from the map.

## Winter V-hedge drive, 15:05:09 (settings unchanged, 34 s)

| | SDK engine | This version |
|---|---|---|
| Path length | 17.2 m | 10.6 m |
| Top speed | 4.7 m/s | 1.0 m/s |
| 1-4 Hz movement x/y/z (accelerometer 4/4/5 mm) | 30/20/20 mm | 5/5/6 mm |
| Hidden returns | 59.6 mm | 53.7 mm |
| Difference from gyroscope (used by this version, so not independent) | 2.05 deg | 0.48 deg |

Seven rows, 3.1-3.55 m apart, parallel within 0.7 degrees. Both versions end within 1.1 cm of each other but differ by up to 46 cm on the way. No surveyed path. Results: outputs/slam_vhedge_1505. The beam-halves check was not run.

## Winter spindle drive, 12:35:00 (settings unchanged, 79 s)

| | SDK engine | This version |
|---|---|---|
| Path length | 39.6 m | 19.6 m |
| Top speed | 3.7 m/s | 0.6 m/s |
| 1-4 Hz movement x/y/z (accelerometer 3/3/2 mm) | 43/31/4 mm | 4/4/3 mm |
| Hidden returns | 59.2 mm | 52.0 mm |
| Largest heading difference from the raw gyroscope, sampled every 5 s | 11.3 deg | 0.3 deg |

- The SDK engine slips by about 11 degrees near 65-70 s, while the gyroscope shows no such turn, and stays wrong until the end (0.5 m from this version). This version uses the gyroscope, so its own agreement is not independent.
- Trees scanned after 58 s fit those mapped in the first 25 s best without any shift (search step 6 cm). The sensor had gone up one alley and back down another. Rows are 3.5 m apart.
- An apparent extra row in the driven alleys is about 150,000 points, 0.7-1.6 m high, that move along with the sensor at about 1.5 m: most likely the operator or a companion. Moving things need filtering before maps are used for tree measurements or row detection.
- The saved map keeps the first point seen in each voxel. Do not use it to compare early and late scans; build the late map separately.

## People filter (moving.py)
A place is empty if most scans that could see it look straight through it; only body-sized groups of such places are removed. The ready-made DUFOMap uses the same idea but has no Windows build for Python 3.11. Tuned on 14:26 and simulation only; the others are tests, do not tune on them.

| Drive | Standing points within 30 cm of the path: before / left | Above 2.2 m wrongly removed |
|---|---|---|
| Simulated U-turn with an added walking cylinder | 98 % of the cylinder removed (share 0.7; 97 % at the final 0.85); no tree point beyond 15 cm of it | 0 |
| Winter 14:26 (tuning) | 75,198 / 59 | 0.34 % |
| Spindle 12:35 | 99,168 / 337 | 1.1 % |
| V-hedge 15:05 | 8,047 / 962 | 0.01 % |
| Winter 15:19 | 3,003 / 1,007 | 0 |
| Summer 16 July 2026 | 7,576 / 4,860 (may include leaves and grass) | 0 |

- Nothing fixed can stand on the path and nobody is taller than 2.2 m, so both columns need no labels. On 14:26 about 1 % of the points in the rows may be wood removed by mistake.
- It misses people who are seen only briefly or arrive at the very end, as no other scan looks through that place. The filter cleans the map only; SLAM itself still sees the people.

## Summer drive with GPS, 16 July 2026 (61 s, 1024x10, leaves on)
- SLAM and GPS agree on speed (correlation 0.99, clock shift 0.15 s) and on length: 23.6 against 23.8 m. This is the first outside check on real data.
- After placing the map, SLAM is 0.16 m (median) and at most 0.47 m from GPS. The SDK engine gets lost near the end: up to 3.5 m from GPS.
- Probably the GPS wanders: trees seen early and late fit along the row within 0-6 cm with SLAM alone, but are about 30 cm apart after bending the path to GPS (sigma 0.03 m). Across the row this test says little, as both sides of a leafy hedge are seen. The antenna position and fix quality are unknown; fitting an antenna offset does not explain the gap.
- `correct` on simulation with added drift (0.15 deg and 1 cm per metre) and 3 cm GPS noise: largest error 0.16 to 0.04 m, error per 5 m 0.74 to 0.47 deg.
- GPS height only sets the level of the map. Bending the path to it made simulation worse, because the starting tilt is only known to about 1 degree.

## Are small branches sharp?
Yes, SLAM aligns them; the first maps lost them by keeping one point per 4 cm. Maps now keep 1 cm on standing things scanned from within 8 m (`--map-detail`), 4 cm elsewhere, and a `hits` count per point.

Simulated U-turn (chandelier, noise fitted to real scans), distance of a return to the true surface of its own branch, median / 95 %:
| | Exact range, true path | Sensor noise, true path | Sensor noise, SLAM path |
|---|---|---|---|
| All tree wood | 4 / 18 mm | 6 / 21 mm | 7 / 22 mm |
| Spurs | 5 / 21 mm | 7 / 23 mm | 9 / 26 mm |

The rest is mostly beam width: a return counts on the beam axis, also when only its edge touches a twig.

| Map near the path | Share of true wood with a point within 15 mm | Points more than 15 mm off |
|---|---|---|
| 4 cm (before) | 36 % | 48 % |
| 1 cm (now) | 87 % | 26 % |
| 1 cm, 3 or more hits (S twice in the viewer) | 53 % | 4 % |

Thin straight pieces found within 0.5 s and seen again more than 10 s later are shifted by 8 mm (median) in simulation with SLAM, 9 mm with the true path, and 15 mm on the real 14:26 drive (90 %: 30 mm; 50 pieces). This only counts pieces that reappear within 6 cm, and includes seeing the other side of a branch. So branches a few centimetres apart can be told apart; twigs look thicker than they are.

## Second round over the whole drive (refine.py)
SLAM fits a sweep only to what came before. Afterwards every sweep is matched once more, without people, to scans at least 6 s earlier or later. Neighbouring sweeps share one slow correction. The result is kept only if points hidden from both rounds fit better between moments more than 10 s apart, so that check chose the result and is not fully independent.

| | First round | With second round |
|---|---|---|
| Simulated U-turn, largest error | 7.4 cm | 3.8 cm |
| Simulated, error per 5 m | 1.5 cm, 0.15 deg | 1.1 cm, 0.08 deg |
| Simulated, tilt or turn at the end | 0.34 deg | 0.13 deg |
| Real 14:26, thin pieces seen again: median / 90 % | 16.9 / 30.9 mm | 15.1 / 28.7 mm |
| Real 14:26, hidden points at another moment: median | 9.3 mm | 9.0 mm |
| July drive with GPS, hidden points: median | 19.2 mm | 18.9 mm |

- Largest correction 1.0-1.4 cm. Distance to GPS in July stays 0.16 m. Extra time on 14:26: under half a minute.
- Settings were tried on the simulated U-turn and 14:26 only. More rounds or other smoothing changed little.
- What is left on 14:26 is not a constant distance error (-4 mm) or clock error (-2 ms): removing both does not reduce the shift. Before the second round, pieces seen from the same side again after more than 10 s shifted 15 mm, from the other side 21 mm (simulation 11 and 10.5 mm). Wind, sensor sway and range errors are possible causes, none shown.

## Sharper branches (sharpen.py, key S)
map.vtp keeps the measured points and gets an extra `sharp_shift` per standing point. Points move towards the middle of their neighbours within 4 cm, across a branch and never along it, two rounds (anisotropic mean shift, expected spread 12 mm). It is for seeing branches, not for measuring thickness: twigs collapse to their centre line.

| Simulated U-turn, standing points near the path | Measured | Sharp |
|---|---|---|
| Distance to true wood, median | 8.4 mm | 5.1 mm |
| Points more than 15 mm off | 22 % | 7 % |
| True wood with a point within 15 mm | 99.5 % | 89 % |

| Two halves of the scans (blocks of 2 s), sharpened separately | Simulated | Real 14:26 |
|---|---|---|
| Distance between halves, median | 5.9 to 2.9 mm | 6.3 to 3.8 mm |
| More than 15 mm apart | 2.9 to 1.7 % | 6.2 to 7.8 % |
| Firm wood (4+ hits) of the other half within 15 mm | 100 to 86 % | 100 to 91 % |
| Surroundings of a point that look like a line | 2 to 46 % | 0.1 to 16 % |

- The real drive gains less: branches there are blurred more to begin with (14.7 against 10.7 mm in the thinnest direction), partly by the shift between moments.
- Pulling harder (5 cm) looks thinner still, but gets further from the true wood and loses more of it.
- Tried and not used: dropping weak edge hits (below 0.4-0.8 of the brightest return within 5 cm in the same scans, after Demol et al. 2022, Silva Fennica 10550). Alone it cuts stray points in simulation from 26 to 17-19 % for 1-5 % less cover; on top of pulling it does not help. It may still be the better choice for measuring diameters, as it moves nothing. Keeping only the best visit per 20 cm loses too much wood.
- The settings were chosen on the simulated U-turn and 14:26 only. The simulated signal strength is a provisional model.

## What real branches show and the simulation does not
User observation, 28 December 2026: on real maps the 3+ hits view often looks more real than the sharp view, which looks far better on simulation. So the sharpening results on simulation above are optimistic. Compared on 14:26 and the simulated U-turn, standing points at 1-5 m:

| | Real | Simulated |
|---|---|---|
| Depth jitter against other sweeps within 1 s | 9.3 mm | 6.4 mm |
| Same, weak returns (reflectivity 1) / bright (22) | 15.0 / 7.6 mm | 7.3 / 5.9 mm |
| Path wobble per sweep, by 30 degree direction | 3.3 mm | 0.9 mm |
| Fixed offset per laser beam | 1.3 mm | 0 |
| Points floating between a front and a back branch, one sweep | 2.0 % | 0.4 % |
| Reflectivity 5 / 50 / 95 % | 1 / 13 / 33 | 2 / 13 / 28 |

The simulated noise depends on range only. Adding the effects to the simulated points (approximate, before thinning and sharpening):
| | Thinnest direction | Line-shaped when sharpened |
|---|---|---|
| Simulation | 10.7 mm | 46 % |
| + noisier weak returns | 11.8 mm | 46 % |
| + path wobble and beam offsets | 12.1 mm | 45 % |
| + slow 1 cm shift between visits | 12.7 mm | 33 % |
| + floating points (rough stand-in) | 12.8 mm | 32 % |
| Real 14:26 | 14.6 mm | 12 % |

About half of the gap is explained, mostly by the slow shift for sharpening. The rest is unknown: wind, denser or rougher twigs in the real trees and more scans per place in the real drive were not separated. One drive only.

## Sensor effects added as options (28 December 2026)
For multisensor_scan.py and footprint_scan.py; all off by default:
- `--noise signal`: standard deviation sqrt(3.75^2 + 5.47^2 r^2 / reflectivity) mm, r in m, reflectivity in percent. Fitted to frame-to-frame noise in the seven chandelier tuning snapshots; typical error 10 % on a scan left out of the fit, against 40 % for noise that depends on range only. Needs `--mode optical` (or `--materials`), whose reflectances are provisional.
- `--beam-offset-mm 1.2`: constant offset per beam. Offsets in the first and second half of 14:26 agree (correlation 0.89). One sensor.
- `--merge-depth 0.9`: surfaces close together in one beam blend into one point between them, fading linearly to zero at this depth. Read from edges in the tuning snapshots: 39-40 % floating points at gaps of 0.12-0.4 m, 32 % at 0.6-0.8 m, 19 % at 0.8-1.2 m. Simulated: 35-40, 47 and 10 % (9-14 % without the option at 0.12-0.8 m). A hard limit of 0.7 m fitted worse.

Stationary noise against the tuning snapshots in 12 classes of range and reflectivity: average difference 26 % before, 16 % now; largest 71 % before, 39 % now (weak returns at 3-6 m, still too quiet).

Same simulated U-turn and rays, SLAM path of the earlier run, added one at a time; wood only in simulation:
| | Jitter, all / bright returns | Floating | Blur, thinnest direction | Line-shaped when sharpened |
|---|---|---|---|---|
| Range-only noise (before) | 6.5 / 6.0 mm | 0.4 % | 10.7 mm | 48 % |
| + signal noise | 6.1 / 4.9 mm | 0.5 % | 11.3 mm | 48 % |
| + beam offsets | 6.2 / 4.9 mm | 0.6 % | 11.3 mm | 48 % |
| + merging | 6.9 / 5.1 mm | 2.5 % | 13.0 mm | 28 % |
| Real 14:26 | 9.2 / 7.7 mm | 2.5 % | 14.6 mm | 12 % |

Merging matters most, beam offsets hardly. Bright returns jitter 7.7 mm on the real drive but only about 5 mm when the sensor stands still, so what is left there comes from driving (path wobble, timing) or moving branches, not from range noise.

SLAM on the new drive (second round included): largest error 6.2 cm (was 3.8), 1.6 cm and 0.11 degrees per 5 m (was 1.1 cm and 0.08). Earlier simulated accuracies in this file use the cleaner noise and are therefore optimistic.

## Data used

- Winter V-hedge 15:05:09: opened once as a test of another system; do not tune on it.
- Winter spindle 12:38:43: opened once; a standing recording of 7 s (gyroscope and accelerometer show no movement). SLAM stays within 4 mm between both versions and returns to its start, but this says nothing about moving. 
- Winter spindle 12:35:00: opened once as a test; do not tune on it.
- Summer 16 July 2026 with GPS (local folder 20260721, given by the user as GPS example): SLAM settings were not tuned on it; the clock search and the GPS default were chosen with it.

The winter chandelier SLAM recordings of 14:08 and 14:26 were opened for tuning, and 15:19:45 once as a test; do not tune on it. 15:19:08, the other V-hedge drives and spindle 12:08:59 are unopened; ask the user before using them.
