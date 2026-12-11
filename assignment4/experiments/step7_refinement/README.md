# Step 7 experiment record

The production baseline is `dev/vincent` at `d3701beb4fd38480f02456a0c65a7f61bb1c5fff`. The experiment runner reads the tracked code, notebook, tests and course dependencies at that commit. It writes isolated copies and patches under `evidence/`. It uses the existing Assignment 4 Python environment. Each subprocess places the isolated source and course support ahead of the shared environment and checks the import locations. The simulator, loops, tests, evaluator and timeouts are the TA originals.

[Findings and recommendation](REFINEMENT_REPORT.md) · [Proposed patch](evidence/patches/margin_250.diff) · [Baseline and recommended candidate data](evidence/tables/baseline_candidate.csv)

## Reproduce

Run these commands from the repository root with the environment described in [Assignment 4 setup](../../SETUP.md). Set `--out` to a new directory under this folder for a clean rerun. Existing trial directories with metrics are reused by default.

```bash
a4_exp="$PWD/assignment4/experiments/step7_refinement"
a4_python="$PWD/assignment4/.venv/bin/python"
a4_out="$a4_exp/reproduction"
unset PYTHONPATH

"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants baseline --suite tuning --tests --notebook
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants margin_000 margin_025 margin_075 margin_100 margin_150 margin_250 margin_500 margin_1000 margin_2000 shaft brake_3 round_075 rise_15 quintic --suite screen
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants baseline quintic --suite approach
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants margin_quintic margin_quintic_brake3 --suite tuning
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants margin_quintic --suite official --tests --notebook
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants baseline margin_quintic --suite holdout
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants margin_250 --suite tuning --tests --notebook
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants margin_250 --suite holdout
"$a4_python" "$a4_exp/run.py" --out "$a4_out" --variants baseline margin_250 --suite confirmation
MPLCONFIGDIR="$a4_out/matplotlib" "$a4_python" "$a4_exp/analyze.py" --out "$a4_out" --candidate margin_250
```

The nominal scenario and the four notebook force profiles are in `official`. Six additional profiles are available for tuning. The six-case screen is a fixed subset of those two groups. Seven profiles in `holdout` were withheld until the quintic combination was frozen. The clearance-only configuration was fixed separately given the handout's uniform-motion wording, then checked on the same seven profiles for a paired comparison and on three fresh confirmation profiles. No parameters were changed using either set of validation outputs. The exact forces and all angular rates and phases are in [config.json](config.json). Constant vectors have a downward component and norm below 5 N. Wobble forces have constant 5 N magnitude and tilt from the negative tube axis by at most 0.60 rad. Their phases use the simulator clock, so a change in approach duration also changes the phase at cooperative entry.

Run the independent shaft derivative check inside the isolated shaft copy.

```bash
(
  cd "$a4_out/copies/shaft"
  PYTHONPATH="$PWD:$PWD/course_support" PYTHONDONTWRITEBYTECODE=1 \
    "$a4_python" "$a4_exp/shaft_check.py" > "$a4_out/shaft_jacobian.log"
)
```

To regenerate the final-state diagnostics for any variant with failed held-out trials, use its own copy and run `diagnose_stalls.py` with its corresponding `runs/<variant>` directory as the only argument. It prints CSV. It reconstructs the binding fixture rows and joint bounds from the last command interval.

## Evidence

- `evidence/runs/<variant>/<case>/trajectory.npz` contains the full logged time, pose, joint positions, velocities, distances and flags for each phase. Files from failed runs contain the full partial trajectory. The corresponding `metrics.json` and `run.log` preserve failure reasons and available measurements.
- `optimizer.json` records the hand force, each structure's speed cap, combined gain, desired and actual target velocities and constraint slack for each nominal controller call. Actual tip velocity comes from consecutive measured positions.
- `evidence/tables/` contains the per-run results, paired baseline/candidate results, time-window and depth-matched peak comparisons, and final-state diagnostics for held-out timeouts.
- `evidence/patches/` contains all source diffs against the pinned version, including rejected variants. `evidence/copies/` contains the corresponding isolated sources. `evidence/plots/` contains the derived figures.
- `evidence/harness_retry/` preserves the initial baseline run artifacts and logs from a NumPy scalar JSON serialization issue. The baseline was fully rerun after the serialization fix. The retry data is excluded from comparisons.

A run earns **PASS** only when both official evaluations pass, the trajectory completes and no command flags are raised. The official evaluator's speed tolerance is preserved. The supplemental radial shaft metric uses the exact maximum radius of the centerline segment inside the finite tube at each logged pose. Jerk is the second difference of logged joint velocity divided by the squared 20 ms period. For comparisons across prismatic and rotary joints it is normalized by each joint's acceleration limit, giving units of 1/s. Internal anatomy clearance is the minimum over S2 through S7. Wall and stopper clearance have separate checks. Reported durations are simulated unless marked wall-clock.
