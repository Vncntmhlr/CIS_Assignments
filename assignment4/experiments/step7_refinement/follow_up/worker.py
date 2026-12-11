"""Wrap a Step 7 trial with CPU and constraint-activity measurements."""
from collections import Counter
import json
from pathlib import Path
import sys
from time import process_time_ns

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import trial
import numpy as np
from src.student import cooperative as coop

statistics = Counter()
raw_step = coop.cooperative_step
raw_solve = coop._feasible_solution


def timed_step(*args, **kwargs):
    began = process_time_ns()
    try:
        return raw_step(*args, **kwargs)
    finally:
        statistics["controller_cpu_ns"] += process_time_ns() - began
        statistics["controller_calls"] += 1


def checked(problem, lb, ub, G, h):
    candidate = raw_solve(problem, lb, ub, G, h)
    statistics["solve_calls"] += 1
    if candidate is None:
        statistics["rejected_solves"] += 1
    return candidate


coop.cooperative_step = timed_step
coop._feasible_solution = checked

if hasattr(coop, "shaft_constraints"):
    raw_shaft = coop.shaft_constraints

    def shaft_rows(*args):
        began = process_time_ns()
        G, h = raw_shaft(*args)
        statistics["shaft_cpu_ns"] += process_time_ns() - began
        statistics["shaft_rows_built"] += len(h)
        shaft_rows.previous = (G, h)
        return G, h

    coop.shaft_constraints = shaft_rows
    previous_step = coop.cooperative_step

    def step_with_shaft_slack(*args, **kwargs):
        dq = previous_step(*args, **kwargs)
        G, h = shaft_rows.previous
        statistics["shaft_rows_binding"] += int(np.count_nonzero(h - G @ dq <= 1e-8))
        return dq

    coop.cooperative_step = step_with_shaft_slack


if __name__ == "__main__":
    try:
        trial.main()
    finally:
        path = Path(sys.argv[1]) / "controller_cpu.json"
        path.write_text(json.dumps(statistics, indent=2) + "\n")
