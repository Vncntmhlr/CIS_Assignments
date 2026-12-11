"""Read failed held-out trajectories and reconstruct their final constraints."""
import csv
import json
from pathlib import Path
import sys

import numpy as np

from src import simulation as sim
from src.simulation import constants as C
from src.student import cooperative as coop
from src.student.jacobian import jacobian_RT
from src.student.virtual_fixtures import joint_motion_bounds, structure_constraints


def main():
    path = Path(sys.argv[1])
    rows = []
    scene = sim.build_scene()
    for metrics in sorted(path.glob("hold_*/metrics.json")):
        data = json.loads(metrics.read_text())
        if data["status"] == "PASS":
            continue
        with np.load(metrics.with_name("trajectory.npz")) as trace:
            p, q = trace["cooperative_p"][-2], trace["cooperative_q"][-2]
            velocities = trace["cooperative_qdot"]
            previous, dq = velocities[-2], velocities[-1] * C.DT
            positions = trace["cooperative_p"]
            R = trace["cooperative_R"][-2]
            d = trace["cooperative_d"][-2]
        robot = sim.create_robot()
        body_jacobian = jacobian_RT(q, robot.F_WT)
        direction_jacobian = R @ body_jacobian[3:]
        G, h = structure_constraints(scene, p, direction_jacobian)
        names = [s.name for s, value in zip(scene.structures, d) if value <= s.d_range]
        lb, ub = joint_motion_bounds(q, previous, robot.limits, C.DT)
        dp = coop.desired_tip_motion(data["force"]["constant"], p, scene, C.DT)
        speed = np.linalg.norm(np.diff(positions, axis=0), axis=1) / C.DT
        rows.append({
            "variant": path.name, "case": data["case"], "tip_tube_mm": json.dumps(scene.to_tube(p).tolist()),
            "remaining_stop_mm": d[-1], "minimal_clearance_mm": d.min(),
            "final_20s_max_speed_mm_s": speed[-1000:].max(), "desired_velocity_R_mm_s": json.dumps((dp/C.DT).tolist()),
            "actual_final_velocity_R_mm_s": json.dumps(((positions[-1]-positions[-2])/C.DT).tolist()),
            "active_SDF": ", ".join(name for name, slack in zip(names, h-G@dq) if slack <= 1e-8),
            "active_joint_bounds": ", ".join(f"{side}{k+1}" for side, slacks in (("L",dq-lb),("U",ub-dq))
                                             for k, slack in enumerate(slacks) if slack <= 1e-9),
            "joint2_mm": q[1], "error": data["error"],
        })
    if rows:
        writer = csv.DictWriter(sys.stdout, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
