# TreeMaker

Procedural synthetic orchard tree geometry for mesh, point-cloud and machine-learning research, motivated by GreenSpray.

## Initial scope
Generate a single mature, leafless Conference pear tree in one stochastic construction pass. Support Belgian free spindle, three-armed chandelier (candlestick), and four-leader V-hedge. Represent permanent wood, laterals, spurs, retained young shoots and winter pruning cuts. No annual growth simulation, foliage or LiDAR in the first milestone.

## Design
Persistent semantic skeleton → variable-radius branch meshes → labelled visualization/export. Track branch IDs, parentage, attachment locations, roles, wood class, radii and pruning ends. Use metres, X along row, Y across row, Z up, origin at trunk base. Explicit random seeds and configurable priors. Future shoot growth and pruning operate on the skeleton; imported support structures remain independent scene objects.

## Scientific independence
Synthetic generation must not use reserved GreenSpray scans, labels or derived statistics for calibration or tuning. Use independent literature and documented engineering assumptions with domain randomization. Reserve real data for independent evaluation; split synthetic scans by underlying tree identity.

## Planned stack
NumPy, SciPy, PyVista/VTK, PyYAML; pytest for development. Reuse library tube meshing, visualization and I/O. Optional later: Trimesh/Manifold3D and Open3D.

## Installation

Python 3.11 is the recommended starting version. Git and either Conda (Miniconda/Miniforge) or Python with pip are required. Choose one environment setup below; do not install into your global Python environment.

Clone the repository:

```bash
git clone https://github.com/u0063882/TreeMaker.git
cd TreeMaker
```

### Option A — Conda

```bash
conda create -n treemaker python=3.11 pip -y
conda activate treemaker
python -m pip install -r requirements.txt
```

This uses Conda for environment isolation and pip for the same dependency specification as Option B.

### Option B — pip and venv

With Python 3.11 installed, create a virtual environment (use the Python 3.11 executable if your default Python differs):

```bash
python -m venv .venv
```

Activate it on Linux/macOS:

```bash
source .venv/bin/activate
```

Or on Windows PowerShell:

```powershell
.\.venv\Scripts\Activate.ps1
```

Then install:

```bash
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

If PowerShell blocks activation, use the environment directly: `.\.venv\Scripts\python.exe -m pip install -r requirements.txt`.

### Verify the environment

```bash
python --version
python -m pip check
python -c "import numpy, scipy, pyvista, yaml, pytest; print('Dependencies OK'); print('PyVista:', pyvista.__version__)"
```

Optional interactive graphics smoke test (requires a graphical desktop):

```bash
python -c "import pyvista as pv; pv.Sphere().plot()"
```

VTK is installed transitively by PyVista. On headless systems, skip the interactive graphics test; rendering may require platform-specific OpenGL/EGL or display configuration. Import and dependency checks do not require a GUI.

To update dependencies after pulling changes, reactivate your environment and rerun `python -m pip install -r requirements.txt`. The requirements use initial compatibility ranges, not a tested lockfile. For reproducible experiments, record the resolved environment with `python -m pip freeze`.

Install TreeMaker in editable mode:

```bash
python -m pip install -e .
```

## First example: chandelier

```bash
python examples/chandelier.py --seed 42 --show
```

Omit --show for headless mesh and skeleton export. Use --height 3.2, --output output, or --color-by wood_class (also branch_id, branch_order, is_pruning_cut). Outputs are chandelier.vtp and chandelier.json. The initial prototype uses overlapping branch tubes, not a watertight union.

Run tests with:

```bash
python -m pytest
```

## Documentation
- [Implementation specification and initial parameter priors](ideas.md)
- [Orchard background](docs/orchard_background.md)
- [Coding agent instructions](AGENTS.md)

## Roadmap
1. Semantic skeleton, generic incremental branch generator and PyVista tube meshing.
2. Free spindle with mature branches, spurs and pruning cuts; categorical visualization.
3. Chandelier and V-hedge presets; reproducibility and geometry tests.
4. Labelled export and synthetic populations.
5. Later: support geometry, shoot growth, seasonal foliage, orchard scenes and virtual LiDAR.

Status: initial chandelier prototype committed; runtime verification pending. Free spindle and V-hedge are not yet implemented.

## Experimental rule-based growth and OS0-128 LiDAR

From the repository root, with the treemaker environment activated:

```bash
python -m pip install -r requirements.txt
cd experimental
python demo.py
```

Open `experimental/scene.html` in a browser after generation (or `scene.html` from inside the experimental directory). The demo writes its mesh, skeleton, point clouds, labels and figures beside the script. Generated outputs are ignored by Git. See [experimental/README.md](experimental/README.md) for sensor conventions and limitations. This prototype is separate from the original PyVista implementation.
