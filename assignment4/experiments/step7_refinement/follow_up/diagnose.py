"""Reconstruct stalled steps and probe feasible tip motion by linear programming."""
import csv
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.optimize import linprog

from src import simulation as sim
from src.simulation import constants as C
from src.student import cooperative as coop, gains, virtual_fixtures as vf
from src.student.jacobian import jacobian_RT
from src.tools.frames import make_frame


def rows_for(scene, point, J_p):
    G, h = vf.structure_constraints(scene, point, J_p)
    names = [s.name for s in scene if s.distance_at(point) <= s.d_range]
    D = scene.structures[scene.stopper_index]
    d = D.distance_at(point)
    if d <= D.d_range:
        G = np.vstack((G, -D.gradient_at(point) @ J_p))
        h = np.r_[h, vf.CLEARANCE_CONSUMPTION * max(d - coop.STOPPER_CLEARANCE_MM, 0)]
        names.append("D reserve")
    return G, h, names


def max_along(direction, J_p, J_angular, G, h, lb, ub, fixed_orientation):
    result = linprog(-(direction @ J_p), A_ub=G, b_ub=h,
                     A_eq=J_angular if fixed_orientation else None,
                     b_eq=np.zeros(3) if fixed_orientation else None,
                     bounds=list(zip(lb, ub)), method="highs")
    if not result.success:
        return {"status": result.message}
    v = J_p @ result.x / C.DT
    return {"component_mm_s": float(v @ direction), "tip_velocity_R_mm_s": v.tolist()}


def inspect(path, trajectory, index, scene, robot, hand):
    t, p, q, qdot, R, distances = (trajectory[f"cooperative_{attr}"]
                                    for attr in ("t", "p", "q", "qdot", "R", "d"))
    state = SimpleNamespace(q=q[index], qdot=qdot[index])
    point = p[index]
    frame = make_frame(R[index], point)
    J_body = jacobian_RT(state.q, robot.F_WT)
    J_p, J_angular = R[index] @ J_body[3:], R[index] @ J_body[:3]
    G, h, names = rows_for(scene, point, J_p)
    lb, ub = vf.joint_motion_bounds(state.q, state.qdot, robot.limits, C.DT)
    dq = qdot[index+1] * C.DT
    desired = coop.desired_tip_motion(hand, point, scene, C.DT) / C.DT
    bias = vf.centering_bias(scene, point)
    down = -scene.F_tube.R.matrix[:, 2]
    inward = bias / np.linalg.norm(bias)
    gain = gains.kappa_combined(scene.structures, distances[index])
    observed = (p[index+1] - point) / (t[index+1]-t[index])
    linearized = J_p @ dq / C.DT
    slab = {s.name: {
        "d_mm": float(distances[index, i]),
        "gradient_R": s.gradient_at(point).tolist(),
        "gradient_dot_hand_N": float(s.gradient_at(point) @ hand),
        "gradient_dot_bias_N": float(s.gradient_at(point) @ bias),
        "gradient_dot_desired_mm_s": float(s.gradient_at(point) @ desired),
        "gradient_dot_observed_mm_s": float(s.gradient_at(point) @ observed),
    } for i, s in enumerate(scene) if s.distance_at(point) <= s.d_range}
    local = []
    for amplitude in (0, 1, 1.5, 1.8, 2.0, 2.2, 2.28, 2.35, 2.5):
        force = hand + amplitude * inward
        force *= min(1.0, C.PHI_MAX / np.linalg.norm(force))
        proposal = coop.cooperative_step(state, frame, J_body, scene, gain*C.DT*force, robot.limits, C.DT)
        motion = J_p @ proposal / C.DT
        local.append({"radial_bias_N": amplitude, "velocity_R_mm_s": motion.tolist(),
                      "downward_mm_s": float(down @ motion),
                      "hand_dot_velocity_N_mm_s": float(hand @ motion)})
    velocity = np.diff(p, axis=0) / np.diff(t)[:, None]
    return {
        "case": path.name, "clock_s": float(t[index]), "phase_s": float(t[index]-t[0]),
        "tip_tube_mm": scene.to_tube(point).tolist(), "q": q[index].tolist(),
        "hand_force_R_N": hand.tolist(), "bias_R_N": bias.tolist(), "gain_mm_s_N": gain,
        "desired_R_mm_s": desired.tolist(), "observed_R_mm_s": observed.tolist(),
        "predicted_applied_R_mm_s": linearized.tolist(),
        "hand_dot_observed_N_mm_s": float(hand @ observed),
        "last_20s": {"max_speed_mm_s": float(np.linalg.norm(velocity[-1000:], axis=1).max()),
                     "downward_progress_mm": float((p[-1]-p[-1001]) @ down)},
        "rows": slab, "sdf_slack_mm": dict(zip(names, (h-G@dq).tolist())),
        "active_joint_lower": (1+np.flatnonzero(dq-lb <= 1e-9)).tolist(),
        "active_joint_upper": (1+np.flatnonzero(ub-dq <= 1e-9)).tolist(),
        "max_downward": max_along(down, J_p, J_angular, G, h, lb, ub, False),
        "max_downward_fixed_orientation": max_along(down, J_p, J_angular, G, h, lb, ub, True),
        "max_along_hand_fixed_orientation": max_along(hand/np.linalg.norm(hand), J_p, J_angular, G, h, lb, ub, True),
        "radial_bias_local_probe": local,
    }


def main():
    runs, out = map(Path, sys.argv[1:3])
    out.mkdir(parents=True, exist_ok=True)
    scene, robot = sim.build_scene(), sim.create_robot()
    all_rows = []
    for path in sorted(runs.glob("hold_*/")):
        record = json.loads((path/"metrics.json").read_text())
        if record["status"] != "ERROR":
            continue
        hand = np.array(record["force"]["constant"])
        with np.load(path/"trajectory.npz") as f:
            # Final interval and evenly spaced snapshots spanning the last minute.
            all_rows.extend(inspect(path, f, i, scene, robot, hand)
                            for i in (-3002, -2002, -1002, -2))
    (out/"timeout_states.json").write_text(json.dumps(all_rows, indent=2) + "\n")
    with (out/"timeout_gradient_projections.csv").open("w", newline="") as f:
        fields = ("case", "clock_s", "structure", "d_mm", "gradient_R", "gradient_dot_hand_N",
                  "gradient_dot_bias_N", "gradient_dot_desired_mm_s", "gradient_dot_observed_mm_s",
                  "slack_mm")
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for entry in all_rows:
            for name, row in entry["rows"].items():
                writer.writerow(dict(case=entry["case"], clock_s=entry["clock_s"], structure=name,
                                     slack_mm=entry["sdf_slack_mm"].get(name), **row))


if __name__ == "__main__":
    main()
