"""Materialize pinned, isolated copies and run one refinement batch."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from difflib import unified_diff
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CONFIG = json.loads((HERE / "config.json").read_text())
FILES = ("src", "tests", "course_support", "notebooks/assignment4_template.ipynb", "requirements.txt")
STUDENT = Path("src/student")


def replace(source, old, new):
    count = source.count(old)
    if count != 1:
        raise ValueError(f"Expected one patch location, got {count}: {old[:70]}")
    return source.replace(old, new)


def variant_sources(base, factors):
    edits = {}
    if "margin" in factors:
        path = STUDENT / "virtual_fixtures.py"
        source = (base / path).read_text()
        source = replace(source, "MINIMUM_CLEARANCE_MM = 0.05",
                         f"MINIMUM_CLEARANCE_MM = {factors['margin']!r}\nSTOPPER_BASE_CLEARANCE_MM = 0.05")
        edits[path] = replace(
            source,
            "            bounds.append(CLEARANCE_CONSUMPTION * max(distance - MINIMUM_CLEARANCE_MM, 0.0))",
            "            margin = STOPPER_BASE_CLEARANCE_MM if structure.type == \"D\" else MINIMUM_CLEARANCE_MM\n"
            "            bounds.append(CLEARANCE_CONSUMPTION * max(distance - margin, 0.0))",
        )
    if "brake" in factors or "round_width" in factors:
        path = STUDENT / "gains.py"
        source = (base / path).read_text()
        if "brake" in factors:
            source = replace(source, "BRAKING_ACCEL_MM_S2 = 5.0",
                             f"BRAKING_ACCEL_MM_S2 = {factors['brake']!r}")
        if "round_width" in factors:
            source = replace(source, "from math import inf, sqrt", "from math import expm1, inf, sqrt")
            source = replace(
                source, "    braking_speed = sqrt(",
                f"    transition_width = {factors['round_width']!r}\n"
                "    braking_distance += transition_width * expm1(-braking_distance / transition_width)\n"
                "    braking_speed = sqrt(",
            )
        edits[path] = source
    if factors.get("shaft") or "rise" in factors:
        path = STUDENT / "cooperative.py"
        source = (base / path).read_text()
        if factors.get("shaft"):
            source = replace(source, "from .gains import kappa_combined",
                             "from .gains import kappa_combined\nfrom .shaft_rows import shaft_constraints")
            source = replace(
                source, "    lb, ub = joint_motion_bounds(state.q, state.qdot, limits, dt)",
                "    shaft_G, shaft_h = shaft_constraints(scene, p_R, tool_axis, J_p, J_angular, CLEARANCE_CONSUMPTION)\n"
                "    G, h = np.vstack((G, shaft_G)), np.concatenate((h, shaft_h))\n"
                "    lb, ub = joint_motion_bounds(state.q, state.qdot, limits, dt)",
            )
            edits[STUDENT / "shaft_rows.py"] = (HERE / "shaft_rows.py").read_text()
        if "rise" in factors:
            source = replace(
                source, '    problem.add_objective(J_p, dp_desired, name="desired tip displacement")',
                "    current_speed = np.linalg.norm(J_p @ state.qdot)\n"
                f"    max_rise_displacement = (current_speed + {factors['rise']!r} * dt) * dt\n"
                "    desired_norm = np.linalg.norm(dp_desired)\n"
                "    if desired_norm > max_rise_displacement:\n"
                "        dp_desired = dp_desired * (max_rise_displacement / desired_norm)\n"
                '    problem.add_objective(J_p, dp_desired, name="desired tip displacement")',
            )
        edits[path] = source
    if factors.get("quintic"):
        path = STUDENT / "approach.py"
        source = (base / path).read_text()
        first = source.index("RAMP_FRACTION =")
        last = source.index("POSE_WEIGHTS =", first)
        source = source[:first] + "PEAK_NORMALIZED_SPEED = 15.0 / 8.0\nNORMALIZED_ACCELERATION = 10.0 / np.sqrt(3.0)\n" + source[last:]
        first = source.index("    if u < RAMP_FRACTION:")
        last = source.index("\n\ndef approach_step", first)
        edits[path] = source[:first] + "    return u**3 * (10.0 + u * (-15.0 + 6.0 * u))\n" + source[last:]
    return edits


def make_copies(variants, out, base_sha):
    copies = out / "copies"
    pristine = copies / "pristine"
    if not pristine.exists():
        archive = subprocess.check_output(
            ["git", "archive", base_sha, "--", *[f"assignment4/{p}" for p in FILES]], cwd=ROOT,
        )
        with tarfile.open(fileobj=io.BytesIO(archive)) as snapshot:
            snapshot.extractall(pristine, filter="data")
    base = pristine / "assignment4"
    for name, options in variants.items():
        destination = copies / name
        if destination.exists():
            if json.loads((destination / "factors.json").read_text()) != options:
                raise ValueError(f"{name} already uses a different factor set. Use a new variant ID.")
        else:
            shutil.copytree(base, destination)
            (destination / "factors.json").write_text(json.dumps(options, indent=2) + "\n")
        edits = variant_sources(base, options)
        fragments = []
        for path, updated in edits.items():
            old_path = base / path
            original = old_path.read_text() if old_path.exists() else ""
            fragments.extend(unified_diff(original.splitlines(True), updated.splitlines(True),
                                          f"a/{path}" if original else "/dev/null", f"b/{path}"))
        patch_path = out / "patches" / f"{name}.diff"
        patch = "".join(fragments)
        if patch_path.exists() and patch_path.read_text() != patch:
            raise ValueError(f"Patch for {name} changed. Use a new ID or output directory.")
        for path, updated in edits.items():
            (destination / path).write_text(updated)
        patch_path.write_text(patch)
    return copies


def environment(copy):
    env = dict(os.environ)
    env.update(PYTHONPATH=os.pathsep.join((str(copy), str(copy / "course_support"))),
               PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1",
               OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", MPLBACKEND="Agg")
    env.pop("A4_STUDENT", None)
    return env


def trial(task):
    name, case, profile, copy, destination = task
    destination.mkdir(parents=True, exist_ok=True)
    metrics = destination / "metrics.json"
    if not metrics.exists():
        with (destination / "run.log").open("w") as log:
            cmd = [sys.executable, str(HERE / "trial.py"), str(destination), case, json.dumps(profile)]
            run = subprocess.run(cmd, cwd=copy, env=environment(copy), stdout=log, stderr=subprocess.STDOUT)
        if run.returncode:
            print(f"{name}/{case}: worker exited {run.returncode}; see {destination / 'run.log'}", flush=True)
            return False
    data = json.loads(metrics.read_text())
    if data["force"] != profile:
        raise ValueError(f"Cached force profile for {case} differs. Use a new output directory.")
    print(f"{name}/{case}: {data['status']} {data.get('cooperative',{}).get('duration','')} {data.get('error') or ''}", flush=True)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variants", nargs="+", required=True)
    parser.add_argument("--suite", choices=("official", "screen", "tuning", "holdout", "confirmation", "nominal", "approach"), default="screen")
    parser.add_argument("--cases", nargs="+", help="Explicit case selection within the requested suite")
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--out", type=Path, default=HERE / "evidence")
    parser.add_argument("--tests", action="store_true")
    parser.add_argument("--notebook", action="store_true", help="Run the original notebook evaluation cells")
    args = parser.parse_args()
    extra = HERE / "selected_variants.json"
    variants = dict(CONFIG["variants"])
    if extra.exists():
        variants.update(json.loads(extra.read_text()))
    chosen = {k: variants[k] for k in args.variants}
    profiles = CONFIG["official"] | CONFIG["tuning"]
    suites = {"official": list(CONFIG["official"]), "screen": CONFIG["screen"],
              "tuning": list(profiles), "holdout": list(CONFIG["holdout"]),
              "confirmation": list(CONFIG["confirmation"]),
              "nominal": ["nominal"], "approach": ["approach"]}
    profiles.update(CONFIG["holdout"])
    profiles.update(CONFIG["confirmation"])
    profiles["approach"] = {}
    cases = args.cases or suites[args.suite]
    if not set(cases) <= set(suites[args.suite]):
        parser.error("--cases must be in the selected suite")
    out = args.out.resolve()
    (out / "patches").mkdir(parents=True, exist_ok=True)
    copies = make_copies(chosen, out, CONFIG["baseline"])
    tasks = [(name, case, profiles[case], copies / name, out / "runs" / name / case)
             for name in chosen for case in cases]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        worker_failures = [task for task, completed in zip(tasks, pool.map(trial, tasks)) if not completed]
    if worker_failures:
        raise SystemExit(f"{len(worker_failures)} workers failed before writing metrics. See run.log.")
    if args.tests:
        for name in chosen:
            tests = out / "runs" / name / "official_pytest.log"
            with tests.open("w") as log:
                cmd = [sys.executable, "-m", "pytest", "-q", "tests/test_simulation.py", "tests/test_student.py"]
                completed = subprocess.run(cmd, cwd=copies / name, env=environment(copies / name),
                                           stdout=log, stderr=subprocess.STDOUT)
            print(f"{name} original pytest suite: exit {completed.returncode}", flush=True)
            if completed.returncode:
                raise SystemExit(completed.returncode)
    if args.notebook:
        for name in chosen:
            env = environment(copies / name)
            env.update(IPYTHONDIR=str(out / "ipython" / name), MPLCONFIGDIR=str(out / "matplotlib"))
            output = out / "runs" / name / "official_notebook.log"
            with output.open("w") as log:
                cmd = [sys.executable, str(HERE / "notebook_check.py")]
                completed = subprocess.run(cmd, cwd=copies / name, env=env, stdout=log, stderr=subprocess.STDOUT)
            print(f"{name} original notebook: exit {completed.returncode}", flush=True)
            if completed.returncode:
                raise SystemExit(completed.returncode)


if __name__ == "__main__":
    main()
