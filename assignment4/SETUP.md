# Assignment 4 setup

## Course source

The 26 starter files came from `assignments/assignment4/` at commit
`1cd6d42ee0a7b8adfe08984eee5f0d184ff606a2` on the course repository's `main`
branch. The official README replaced the local placeholder.
[Pinned course starter](https://github.com/LCSR-CIIS/CIS_I_Course/tree/1cd6d42ee0a7b8adfe08984eee5f0d184ff606a2/assignments/assignment4)

`course_support/` contains 33 Python files copied from the same commit with their
upstream paths and contents preserved. The simulator imports the official
`assignments.assignment2.src.robot`. Its package initializer also imports
Assignment 1 and 2 support modules. The frame types in `data_types` use
`src/uncertainty_networks` from the course repository.

## Use the existing environment

Run these commands from the project root on Linux.

```bash
cd assignment4
source .venv/bin/activate
unset PYTHONPATH
python -m pytest tests/test_simulation.py -q
python -m notebook notebooks/assignment4_template.ipynb
```

Use a separate terminal for this environment if another project needs
`PYTHONPATH`. The host shell adds ROS packages through that variable. In Jupyter,
choose the Python 3 kernel from the Assignment 4 environment.

## Recreate the environment

The course specifies Python 3.9 or newer. The setup below was verified on Linux
with Python 3.13.11. From `assignment4/`, create the virtual environment,
install the course requirements, and configure Python to find `course_support/`
within this environment.

```bash
python3 -m venv .venv
source .venv/bin/activate
unset PYTHONPATH
python -m pip install -r requirements.txt
python - <<'PY'
import os
import sys
import sysconfig
from pathlib import Path

assert sys.prefix != sys.base_prefix, "Activate the Assignment 4 environment first."
support = Path("course_support").resolve(strict=True)
site_packages = Path(sysconfig.get_path("purelib"))
relative_path = os.path.relpath(support, site_packages)
(site_packages / "cis_assignment4_course_support.pth").write_text(
    relative_path + "\n", encoding="utf-8"
)
PY
python -m pip check
python -m pytest tests/test_simulation.py -q
```

The verified package versions were NumPy 2.5.5, SciPy 1.18.1, Matplotlib 3.11.2,
ipykernel 7.4.0, Notebook 7.6.6, and pytest 9.2.0.

## Setup verification

- **Verified.** The simulator imported the pinned course robot and frame
  packages, created the robot at rest, and built all eight anatomy structures.
- **Verified.** The official simulator suite passed all 28 tests in 0.46 s of
  wall-clock time. `pip check` found no broken requirements with `PYTHONPATH` cleared.
- **Verified.** The notebook's import cell and Step 0 ran in the Assignment 4
  Jupyter kernel, including both anatomy plots.
- **Not run.** Pytest discovered all 19 student tests. Student tests and notebook
  Steps 1–7 require the student controller TODOs.
