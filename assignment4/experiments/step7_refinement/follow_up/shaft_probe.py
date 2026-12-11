"""Short controller trials at constructed, nearly wall-touching rim poses."""
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from trial import hand_model
from src import simulation as sim
from src.simulation import constants as C
from src.student import cooperative as control
from src.student.jacobian import jacobian_RT
from src.student.wrench import resolve_wrench_to_tool, wrench_in_robot_frame
from src.tools.frames import make_frame, rot_exp


def run(scene, depth, tilt, rim_clearance):
    y = -2.0
    rim_x = -np.sqrt((scene.r_tube - rim_clearance)**2 - y*y)
    tip_x = rim_x - depth * np.tan(tilt)
    position = scene.from_tube([tip_x, y, -depth])
    orientation = scene.F_tube.R.matrix @ rot_exp([0.0, tilt, 0.0])
    force = [-3.0, 0.0, -3.6]
    robot = sim.create_robot(make_frame(orientation, position), force_model=hand_model({"constant": force}))
    samples = []
    error = None
    binding_rows = 0
    original_shaft = getattr(control, "shaft_constraints", None)
    last_rows = (np.empty((0, 6)), np.empty(0))

    def record_rows(*args):
        nonlocal last_rows
        last_rows = original_shaft(*args)
        return last_rows

    if original_shaft is not None:
        control.shaft_constraints = record_rows
    try:
        for index in range(21):  # 0.4 s starting from rest
            state = robot.read_state()
            frame = robot.tool_pose(state.q)
            rotation = frame.R.matrix
            point = frame.p.vec.ravel()
            tip = scene.to_tube(point)
            axis = scene.F_tube.R.matrix.T @ rotation[:, 2]
            rim_offset = -tip[2] / axis[2]
            assert 0 < rim_offset < 150.0 and -scene.L_tube <= tip[2] <= 0.0
            radius = max(np.linalg.norm(tip[:2]), np.linalg.norm((tip + rim_offset * axis)[:2]))
            samples.append([state.t, *tip, radius, *state.q, *state.qdot])
            if index == 20:
                break
            wrench_tool = resolve_wrench_to_tool(state.zeta_W, robot.F_WT)
            hand = wrench_in_robot_frame(wrench_tool, rotation)[3:]
            dx = control.desired_tip_motion(hand, point, scene, robot.dt)
            jac = jacobian_RT(state.q, robot.F_WT)
            dq = control.cooperative_step(state, frame, jac, scene, dx, robot.limits, robot.dt)
            rows, bounds = last_rows
            binding_rows += int(np.count_nonzero(bounds - rows @ dq <= 1e-8))
            robot.send_command(dq / robot.dt)
    except RuntimeError as exc:
        error = str(exc)
    finally:
        if original_shaft is not None:
            control.shaft_constraints = original_shaft
    samples = np.asarray(samples)
    return {
        "depth_mm": depth, "tilt_rad": tilt, "force_N": force, "initial_rim_clearance_mm": rim_clearance,
        "initial_tip_clearance_mm": float(scene.r_tube - np.linalg.norm(samples[0, 1:3])),
        "max_shaft_radius_mm": float(samples[:, 4].max()),
        "min_tip_clearance_mm": float(scene.r_tube - np.linalg.norm(samples[:, 1:3], axis=1).max()),
        "binding_rows": binding_rows, "rc_counts": robot.rc_counts, "error": error,
    }, samples


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    scene = sim.build_scene(specs=(C.STRUCTURE_SPECS[0], C.STRUCTURE_SPECS[-1]))
    records, traces = [], {}
    for index, (depth, tilt, clearance) in enumerate(product(
        (5.0, 8.0, 15.0, 35.0), (-0.03, -0.05, -0.08), (0.005, 0.02, 0.05),
    )):
        row, trace = run(scene, depth, tilt, clearance)
        row["trace"] = f"pose_{index:02}"
        records.append(row)
        traces[row["trace"]] = trace
    np.savez_compressed(out / "shaft_probe.npz", **traces)
    (out / "shaft_probe.json").write_text(json.dumps(records, indent=2) + "\n")


if __name__ == "__main__":
    main()
