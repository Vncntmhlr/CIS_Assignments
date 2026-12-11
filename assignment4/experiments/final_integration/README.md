# Final Assignment 4 integration and evidence

The [review archive](submission/CIS_I_Assignment_4.zip) is built from the integrated Assignment 4 source. It contains the executed notebook, its required trajectory CSV, the original tests, the pinned support modules and compact report evidence. The earlier [Step 7 refinement](../step7_refinement/README.md) and [follow-up study](../step7_refinement/follow_up/README.md) retain all experimental configurations, patches, raw traces, plots and logs.

Run these commands from the repository root with the configured Assignment 4 environment. The notebook runner uses a fresh Jupyter kernel with local IPC sockets. It saves the executed notebook in place and its original export cell writes the trajectory CSV.

~~~bash
study=assignment4/experiments/final_integration
py=assignment4/.venv/bin/python
env -u PYTHONPATH -u A4_STUDENT PYTHONDONTWRITEBYTECODE=1 \
  "$py" "$study/execute_notebook.py"
env -u PYTHONPATH -u A4_STUDENT PYTHONDONTWRITEBYTECODE=1 \
  "$py" "$study/validate_production.py"
MPLBACKEND=Agg MPLCONFIGDIR="$PWD/$study/evidence/matplotlib" \
  "$py" "$study/analyze_production.py"
"$py" "$study/build_submission.py"
(cd assignment4 && env -u PYTHONPATH -u A4_STUDENT \
  .venv/bin/python -m pytest -q tests/test_simulation.py tests/test_student.py)
~~~

The replay uses the 15 fixed development profiles and 8 previously frozen held-out profiles with the unchanged TA entry points and default timeouts. The analysis compares all 23 trajectory arrays against the approved isolated results and checks the notebook CSV against the production nominal run at its export precision.

- [Official tests](evidence/official_pytest.log) and [clean notebook execution](evidence/notebook.log)
- [Production replay log](evidence/validation.log), [profile table](report_evidence/validation_profiles.csv) and [consistency check](evidence/consistency.log)
- [Protected source check](evidence/protection_check.log) and [extracted archive test](evidence/submission_smoke.log)
- [Report notes and figures](../../REPORT_NOTES.md#step-7--final-production-controller-and-verification)
