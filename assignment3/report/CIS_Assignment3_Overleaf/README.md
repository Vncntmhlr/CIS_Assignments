# CIS I Assignment 3 — Overleaf report

Upload the supplied ZIP as a new Overleaf project, choose **XeLaTeX**, and
set `main.tex` as the main document. Recompile until citations and references
settle; Overleaf runs BibTeX automatically. The source was compiled locally
with Tectonic 0.17.0 (XeTeX), and every PDF page was visually checked.

## Contents

- `main.tex`: complete English report, using the Assignment 2 cover format.
- `references.bib`: handout, TA starter, verified course slides and code provenance.
- `figures/*.pdf`: six vector figures generated from actual geometry and saved measurements.
- `tables/data.tex`: measured values and complete sample records as generated LaTeX macros.

The two detailed workflow diagrams are editable TikZ code inside `main.tex`.
No external image service, Python installation, shell escape, or file outside
this project is needed to compile the report.

## Personal fields

Names, JHED IDs and signature lines on the cover are intentionally blank;
edit `\teammemberone` and `\teammembertwo` near the top of `main.tex`.
The contribution table states only contributions supported by the project
record. Complete any additional author-specific material yourself in line
with the course rules; no personal signatures or unverified roles are invented.

## Numbers and evidence

The report separates the four-session practice batch from the final submitted
notebook's two fresh sessions. Its main final-fit records use
`submission/verification/headless_report.json` in the development repository:
112/132 tips used, 20 MAD flags, surface RMS 0.146305 mm, predicted RMS
0.079516 mm, actual RMS 0.071 mm as printed by the original final cell.
Those 20 flags are not asserted to be 20 true outliers. The earlier stepwise
session used 114 tips and has its own separately reported truth scores.

The body includes full mathematical derivations and assumptions, two control-flow
diagrams, six concise pseudocode algorithms, test methods/results, all 33 patch
counts, all 132 measured sample records, the final transformation and covariance,
and measured limitations. Synthetic tests, deterministic offline replay and
practice-server observations are explicitly distinguished. Same-seed differences
and the limited probabilistic calibration of covariance are retained.

The narrative report is separate from the code-submission ZIP. Development
scripts, tests, environments, logs and compiler caches are not part of this
Overleaf project.
