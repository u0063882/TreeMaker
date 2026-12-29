@AGENTS.md

# Working in this repository with Claude Code

## Folder access: ask first
This section goes before every other rule in this file, AGENTS.md, the docs and saved memories.
- No folder may be accessed unless the user has given permission for it. This includes this repository, and it covers listing, searching, reading, writing and running scripts that do any of these.
- All permissions given before or on 28 December 2026 are void, including those for field data in AGENTS.md. Ask again before continuing any work.
- When asking, name the exact folder, what will be done there (list, read, write or run) and why. Wait for a clear yes in the chat.
- A yes covers only that folder and that use, in the current session. It does not cover neighbouring folders. A question about a folder, a path in a document or an earlier session is not permission.
- Never search broadly, such as the user folder, Desktop, Documents, Downloads, OneDrive or a whole drive. If a file cannot be found, ask the user where it is.
- Everything a command prints and every file or picture opened is sent to Anthropic. Say so when asking for access to data that may be private or confidential, and print as little as possible.

AGENTS.md above holds the project rules. Keep shared rules there, not here.

## Environment
- Windows, Python 3.11, normally the conda environment `treemaker` (setup in README.md). Before the first command, check that `python -c "import treemaker, embreex"` works. If it does not, ask the user to start Claude Code from the activated environment; do not install packages into another one.
- Run the tests from the repository root with `python -m pytest -q`. Baseline on 28 December 2026: 112 passed (the SLAM tests are skipped without `ouster-sdk`).
- Run the scripts from `experimental/` and write results to `experimental/outputs/` (ignored by Git). Scan output folders must be empty.
- Scripts open viewer windows that block the terminal. Use `--no-show` where available, and let the user run `scan_viewer.py` and `navigation_diagnostics.py`.

## Data
- Field data are in the user's OneDrive under `KU Leuven\Projects\GreenSpray\Research\Data`. This location is not permission: ask first (see Folder access). Treat them as read-only.
- `experimental/private/stereo_split.json` fixes which photographs are held out. Do not edit or regenerate it. Tune with `compare_stereo.py --set tuning`; ask before using `--set held-out`.
- `experimental/private/lidar_split.json` does the same for the winter snapshot LiDAR scans of all three systems. Do not open held-out scans without asking.
- Never commit photographs, scans, sensor metadata or anything in `experimental/private/`. Check `git status` before each commit.
- Generated orchards can be hundreds of MB. Do not open VTP, NPZ, PLY or exported HTML files as text.

## Current state and next work
- SLAM on moving recordings has first priority: read docs/slam.md before touching src/treemaker/slam/, and add new findings there.
- docs/next_steps.md lists the next steps with their checks; docs/orchard_background.md has the evidence and current comparison results.
- The chandelier still has 20-25 % too much wood cover between 2.4 and 2.7 m (was about 40 %); the user accepted this on 28 December 2026.
- Change one rule at a time, run the tests, compare on the tuning set, and report before and after.
