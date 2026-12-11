# Assignment 4 submission contents

- The executed notebook is in [notebooks/assignment4_template.ipynb](notebooks/assignment4_template.ipynb). It contains the approach, gain and cooperative-control formulations and the original validation and plotting cells.
- The required time trace is in [notebooks/results/trajectory.csv](notebooks/results/trajectory.csv). It contains 5,239 data rows with timestamps, pose, joint state, simulator flags and the logged distances to the eight structures. Distances are recorded during cooperative control.
- [REPORT_NOTES.md](REPORT_NOTES.md) records the methods, parameters, workflow, comparisons and limitations. The [profile results](report_evidence/validation_profiles.csv) list the 23 validation inputs and measured outcomes.
- The archive includes the controller, TA simulator and evaluation tools, official tests and pinned course support sources.

Follow [SETUP.md](SETUP.md#recreate-the-environment) from the extracted Assignment 4 directory to install the course requirements and configure the support imports. With that environment active, launch the notebook or run the original tests from the Assignment 4 directory.

~~~bash
python -m notebook notebooks/assignment4_template.ipynb
python -m pytest -q tests/test_simulation.py tests/test_student.py
~~~

The required program outputs and notebook rationale follow the assignment handout and starter README. Lecture citations refer to the course materials. The compact figures and tables are from the final production runs. The full tuning and validation evidence is retained in the development workspace.
