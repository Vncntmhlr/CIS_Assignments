# Assignment 3 report artifacts

- `CIS_Assignment3_Overleaf.zip`: uploadable, self-contained Overleaf project.
- `CIS_Assignment3_Overleaf/main.tex`: editable report source; choose XeLaTeX.
- `output/pdf/CIS_Assignment3_Report.pdf`: compiled report for review/submission.
- `evidence/`: sanitized measured inputs, source hashes and report checks.
- `build_assets.py`: development-only reproduction of vector figures and data tables.

From `assignment3/`, regenerate assets with:

```bash
MPLCONFIGDIR=/tmp/a3_matplotlib PYTHONPATH=. venv/bin/python report/build_assets.py
```

The Overleaf project itself requires only its `.tex`, `.bib` and figure files.
The cover reuses Assignment 2's format with blank author IDs/signatures.
The report uses existing verified results; generating it does not change the
runtime code, original notebook, or code upload ZIP.
