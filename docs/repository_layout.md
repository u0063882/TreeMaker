# Repository layout and consolidation

The validated winter baseline is tagged v0.1.0-winter-baseline. The user confirmed 23 tests passing after the package migrations and Conda environment isolation.

| Location | Purpose |
|---|---|
| src/treemaker/architecture/ | Growth, statistical framework, fruiting wood and active YAML presets |
| src/treemaker/geometry/ | Continuous branch meshes and supports |
| src/treemaker/scene/ | Statistical orchard, terrain and semantic labels |
| src/treemaker/lidar/ | Raycasting, Ouster projection, stochastic noise, footprint, materials, label transfer and discrete trajectories |
| src/treemaker/slam/ | SLAM, second round, people filter, GPS, maps, sharpening and map viewer (docs/slam.md) |
| experimental/slam.py | Active SLAM script for real and simulated recordings |
| experimental/multisensor_scan.py | Active moving LiDAR, IMU and GNSS simulation |
| experimental/turn_example.yaml, uturn_example.yaml | Example drives; the second is the SLAM benchmark |
| experimental/statistical_orchard.py | Active orchard generation, export and viewer script |
| experimental/stationary_scan.py | Active stationary OS0 script |
| experimental/stochastic_scan.py, footprint_scan.py | Stationary stochastic and optical sequence generation |
| experimental/scan_viewer.py | Interactive 3D playback of scan frames and registered SLAM maps |
| experimental/validate_ouster.py | Optional SDK projection comparison |
| experimental/statistical_framework.py | Statistical tree inspection |
| experimental/architecture_editor.py, architecture_viewer.py, framework_demo.py | Research inspection tools |
| experimental/demo.py, orchard.py, orchard_demo.py, moving_demo.py, rules.yaml | Legacy proof-of-concept workflow |
| experimental/growth.py, fruiting_wood.py, meshing.py, supports.py, lidar.py, trajectory.py | Compatibility imports |
| experimental/presets/ | Legacy configuration copies; active statistical presets are packaged |
| Original src/treemaker modules and examples/chandelier.py | Original prototype API, retained |
| tests/ | Regression tests |

No dedicated console commands are planned. Keep existing Python scripts. Legacy files and reference_graph.json are retained pending explicit archival decisions. The graph is not a statistical generator input. Do not edit duplicate presets expecting the active statistical pipeline to change.

## Git hygiene

Generated mature_tree.html was removed from the current tree; history unchanged. Keep generated outputs and private references outside Git. Ignore rules are not a security boundary and do not untrack existing files. Never commit raw calibration metadata, scans or individual field records without approval.

## Remaining work

Review legacy dependencies before deleting files, verify full-orchard backend agreement, record benchmark hardware and memory, rerun regression tests including grass and optical response, and implement calibrated moving acquisition. Embree timings and earlier warnings are already documented. The user confirmed the newer stationary workflows; optical parameters remain unvalidated placeholders. Preliminary source screening and dependency consistency checks do not constitute a comprehensive security audit.
