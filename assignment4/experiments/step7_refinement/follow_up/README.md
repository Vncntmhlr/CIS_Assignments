# Step 7 follow-up reproduction

[Study report](FOLLOW_UP_REPORT.md) · [Per-run results](evidence/tables/comparison_by_run.csv) · [Suite comparisons](evidence/tables/suite_summary.csv)

The runner materializes protected local starter files and the student baseline from commit `d3701beb4fd38480f02456a0c65a7f61bb1c5fff` into `evidence/copies/`. It writes one patch per variant under `evidence/patches/`. Patch paths are relative to `assignment4/`. The comparison baseline `base025` already includes the previous Step 7 recommendation of 0.25 mm for non-stopper fixtures. Both stopper margins are 0.05 mm. The handout's 0.2 mm stop requirement and 300 s default cooperative timeout apply throughout. All long runs execute the original TA approach and cooperative entry points.

## Reproduce the study

Run these commands from the repository root with the existing Assignment 4 Python environment. To rerun everything with empty results, set `out="$study_abs/evidence_reproduction"`. Existing results are reused when present and the patch generator verifies the copy's configuration.

```bash
study=assignment4/experiments/step7_refinement/follow_up
py=assignment4/.venv/bin/python
study_abs="$PWD/$study"
py_abs="$PWD/$py"
out="$study_abs/evidence"
"$py" "$study/run_study.py" --out "$out" --suite diagnostic --variants base025
copy="$out/copies/base025"
(cd "$copy" && PYTHONPATH="$copy:$copy/course_support" PYTHONDONTWRITEBYTECODE=1 \
  OPENBLAS_NUM_THREADS=1 "$py_abs" "$study_abs/diagnose.py" "$out/runs/base025" "$out/tables")
"$py" "$study/run_study.py" --out "$out" --suite screen --variants \
  stiff_000 stiff_005 stiff_020 stiff_035 cap_050 cap_150 cap_250 shaft brake_3
"$py" "$study/run_study.py" --out "$out" --suite screen --variants \
  adaptive_narrow adaptive_wide adaptive_early static_pair detour_wide detour_early intent_pair intent_pair_relaxed
"$py" "$study/run_study.py" --out "$out" --suite development --variants \
  base025 brake_3 adaptive_wide wide_brake_3 wide_shaft wide_shaft_brake_3 static_pair \
  intent_pair intent_shaft intent_shaft_brake_3 guarded_shaft guarded_shaft_brake_3
"$py" "$study/run_study.py" --out "$out" --suite fresh --variants base025 guarded_shaft guarded_shaft_brake_3
"$py" "$study/run_study.py" --out "$out" --suite official --variants base025 guarded_shaft guarded_shaft_brake_3 --tests --notebook
```

The [configuration](config.json) defines the initial factors and all fresh force profiles. [Additional variants](selected_variants.json) record the adaptive and combined trials. [Final validation selection](final_validation.json) was recorded before any fresh trajectory was run. The environment and input file hashes are in [environment.log](evidence/environment.log). The 15-case development suite contains the five notebook profiles, six previous tuning profiles, three previous timeouts, and a stronger +y push.

## Reproduce controlled geometry and intent checks

```bash
for variant in base025 shaft guarded_shaft_brake_3; do
  copy="$out/copies/$variant"
  output="$out/probe/$variant"
  mkdir -p "$output"
  (cd "$copy" && PYTHONPATH="$copy:$copy/course_support" PYTHONDONTWRITEBYTECODE=1 \
    OPENBLAS_NUM_THREADS=1 "$py_abs" "$study_abs/shaft_probe.py" "$output") > "$output/run.log" 2>&1
done
copy="$out/copies/shaft"
(cd "$copy" && PYTHONPATH="$copy:$copy/course_support" PYTHONDONTWRITEBYTECODE=1 \
  OPENBLAS_NUM_THREADS=1 "$py_abs" "$study_abs/../shaft_check.py") > "$out/probe/shaft/jacobian_check.log" 2>&1
"$py" "$study/shaft_timing.py" --out "$out"
copy="$out/copies/guarded_shaft"
(cd "$copy" && PYTHONPATH="$copy:$copy/course_support" PYTHONDONTWRITEBYTECODE=1 \
  OPENBLAS_NUM_THREADS=1 "$py_abs" "$study_abs/intent_check.py" "$out/tables/intent_check.json")
MPLCONFIGDIR="$out/matplotlib" "$py" "$study/analyze_followup.py" --out "$out"
```

`shaft_probe.py` starts from rest in a two-structure diagnostic scene with only the original tube and D and executes 20 controller periods. It exercises near-wall shaft positions that the standard vertical approach does not produce. The exact inserted radius is the larger radius at the tip or the moving rim intersection in these probes. `shaft_timing.py` feeds the same 501 nominal states and desired increments to both controllers in four process pairs, alternating order. It measures CPU time for the constrained controller calculation. The slower host runs are retained separately if the timing study is repeated.

## Evidence layout

- `evidence/runs/VARIANT/CASE/` contains `trajectory.npz`, `metrics.json`, `controller_cpu.json` and `run.log`. Every attempted long trial, including timeouts, has its partial or complete trajectory. Nominal runs also store `optimizer.json`.
- Trajectory arrays have an `approach_` or `cooperative_` prefix. The suffixes are `t` for simulated time, `p` and `R` for tool pose, `q` and `qdot` for joint state, `d` for signed structure distances, and `rc` for simulator flags.
- `evidence/probe/` records the 36 tilted starts for each isolated shaft option and the recommended combination. Each probe trace has columns `t, x_tube, y_tube, z_tube, inserted_radius, q[0:6], qdot[0:6]`.
- `evidence/timing/` holds raw CPU sample arrays and paired summaries. `evidence/runs/VARIANT/` holds the unchanged pytest and notebook cell logs when requested.
- `evidence/tables/` and `evidence/figures/` contain analysis outputs. Durations in comparison tables are simulated cooperative seconds. CPU and run times are recorded separately.
