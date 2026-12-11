"""Run the frozen 23-profile suite against the workspace implementation."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
REFINEMENT = HERE.parent / "step7_refinement"
FOLLOW_UP = REFINEMENT / "follow_up"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--out", type=Path, default=HERE / "evidence" / "runs")
    args = parser.parse_args()
    output = args.out.resolve()
    previous = json.loads((REFINEMENT / "config.json").read_text())
    follow_up = json.loads((FOLLOW_UP / "config.json").read_text())
    frozen = json.loads((FOLLOW_UP / "final_validation.json").read_text())
    development_names = follow_up["diagnostic"] + ["hold_plus_y_strong"]
    cases = (
        previous["official"] | previous["tuning"]
        | {name: previous["holdout"][name] for name in development_names}
        | {name: follow_up["fresh"][name] for name in frozen["held_out_cases"]}
    )
    assert len(cases) == 23
    environment = os.environ.copy()
    environment.pop("A4_STUDENT", None)
    environment.update(
        PYTHONPATH=os.pathsep.join((str(PROJECT), str(PROJECT / "course_support"))),
        PYTHONDONTWRITEBYTECODE="1", OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1",
        MKL_NUM_THREADS="1", MPLBACKEND="Agg", MPLCONFIGDIR=str(output.parent / "matplotlib"),
    )

    def run(item):
        case, force = item
        destination = output / case
        destination.mkdir(parents=True, exist_ok=True)
        command = [sys.executable, str(FOLLOW_UP / "worker.py"), str(destination), case, json.dumps(force)]
        with (destination / "run.log").open("w") as log:
            completed = subprocess.run(command, cwd=PROJECT, env=environment,
                                       stdout=log, stderr=subprocess.STDOUT)
        if completed.returncode:
            print(f"{case}: worker exit {completed.returncode}", flush=True)
            return False
        metrics = json.loads((destination / "metrics.json").read_text())
        duration = metrics.get("cooperative", {}).get("duration")
        print(f"{case}: {metrics['status']} {duration} s {metrics.get('error') or ''}", flush=True)
        return metrics["status"] == "PASS"

    with ThreadPoolExecutor(max_workers=args.jobs) as executor:
        results = list(executor.map(run, cases.items()))
    print(f"{sum(results)}/{len(results)} production profiles passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
