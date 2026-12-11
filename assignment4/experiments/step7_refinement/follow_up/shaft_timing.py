"""Pair controller CPU measurements on the same nominal states and tip targets."""
import argparse
import io
import json
from pathlib import Path
import subprocess
import sys
from time import process_time_ns

sys.dont_write_bytecode = True
from run_study import HERE, KIT


def measure(trace_path, inputs_path):
    import numpy as np
    from src import simulation as sim
    from src.simulation import constants as C
    from src.simulation.robot import RobotState
    from src.student.cooperative import cooperative_step
    from src.student.jacobian import jacobian_RT

    with np.load(trace_path) as log:
        times, positions, velocities = (log[f"cooperative_{key}"] for key in ("t", "q", "qdot"))
    optimizer = json.loads(inputs_path.read_text())
    indices = np.linspace(0, len(optimizer)-1, 501, dtype=int)
    robot, scene = sim.create_robot(), sim.build_scene()
    inputs = []
    for index in indices:
        q = positions[index]
        state = RobotState(float(times[index]), q, velocities[index], np.zeros(6))
        target = C.DT * np.array(optimizer[index]["desired_R"])
        inputs.append((state, robot.tool_pose(q), jacobian_RT(q, robot.F_WT), scene, target, robot.limits, C.DT))
    for args in inputs[:20]:
        cooperative_step(*args)
    elapsed, outputs = [], []
    for args in inputs:
        start = process_time_ns()
        outputs.append(cooperative_step(*args))
        elapsed.append((process_time_ns() - start)/1_000)
    buffer = io.BytesIO()
    np.savez_compressed(buffer, cpu_us=elapsed, commands=outputs, indices=indices)
    sys.stdout.buffer.write(buffer.getvalue())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", nargs=2, type=Path)
    parser.add_argument("--out", type=Path, default=HERE / "evidence")
    arguments = parser.parse_args()
    if arguments.worker:
        measure(*arguments.worker)
        return

    import numpy as np

    out = arguments.out.resolve()
    log_dir = out / "runs" / "base025" / "nominal"
    timing_dir = out / "timing"
    timing_dir.mkdir(parents=True, exist_ok=True)
    data = {}
    names = ["base025", "shaft"]
    for repeat in range(4):
        for variant in names[::(-1 if repeat % 2 else 1)]:
            copy = out / "copies" / variant
            command = [sys.executable, __file__, "--worker", str(log_dir / "trajectory.npz"),
                       str(log_dir / "optimizer.json")]
            key = f"{variant}_{repeat+1}"
            with (timing_dir / f"{key}.log").open("w") as log:
                run = subprocess.run(command, cwd=copy, env=KIT.environment(copy),
                                     stdout=subprocess.PIPE, stderr=log, check=True)
            path = timing_dir / f"{key}.npz"
            path.write_bytes(run.stdout)
            data[key] = np.load(path)
    pairs = []
    for repeat in range(1, 5):
        without, with_shaft = (data[f"{variant}_{repeat}"] for variant in names)
        a, b = (measurements["cpu_us"] for measurements in (without, with_shaft))
        pairs.append({
            "repeat": repeat, "base_median_us": float(np.median(a)), "shaft_median_us": float(np.median(b)),
            "base_p95_us": float(np.percentile(a, 95)), "shaft_p95_us": float(np.percentile(b, 95)),
            "added_paired_median_us": float(np.median(b-a)),
            "max_command_difference": float(np.abs(with_shaft["commands"]-without["commands"]).max()),
        })
    (timing_dir / "shaft_cpu_pairs.json").write_text(json.dumps(pairs, indent=2) + "\n")


if __name__ == "__main__":
    main()
