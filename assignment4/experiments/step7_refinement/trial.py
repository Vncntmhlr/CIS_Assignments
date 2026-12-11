"""Run the unchanged TA loops in one isolated variant, retaining failures."""
import json
from pathlib import Path
import sys
from time import perf_counter
import traceback

import numpy as np

from src import simulation as sim
from src.simulation import constants as C
from src.student import approach, cooperative, gains
from src.tools import TrajectoryLog, evaluate_approach, evaluate_cooperative
from src.tools.evaluation import SHAFT_LENGTH
import data_types


def hand_model(profile):
    if "constant" in profile:
        force = np.array(profile["constant"], dtype=float)
        if np.linalg.norm(force) > C.PHI_MAX or force[2] >= 0:
            raise ValueError(f"Invalid constant hand force {force}")
        return sim.HandForceModel(force_fn=lambda t: force)
    if "tilt" in profile:
        def force_at(t):
            tilt = profile["tilt"] * np.sin(profile["wx"] * t + profile["tilt_phase"])
            azimuth = profile["wz"] * t + profile["azimuth_phase"]
            lateral = C.PHI_MAX * np.sin(tilt)
            return np.array([lateral * np.cos(azimuth), lateral * np.sin(azimuth),
                             -C.PHI_MAX * np.cos(tilt)])
        return sim.HandForceModel(force_fn=force_at)
    return sim.HandForceModel(**profile.get("model", {}))


def exact_shaft_radius(log, scene):
    rotation = scene.F_tube.R.matrix
    tip = (log.p - scene.F_tube.p.vec.ravel()) @ rotation
    axis = log.R[:, :, 2] @ rotation
    with np.errstate(divide="ignore", invalid="ignore"):
        rim = -tip[:, 2] / axis[:, 2]
        base = (-scene.L_tube - tip[:, 2]) / axis[:, 2]
    horizontal = np.abs(axis[:, 2]) < 1e-12
    in_tube = (tip[:, 2] <= 0) & (tip[:, 2] >= -scene.L_tube)
    lo = np.maximum(0, np.minimum(rim, base))
    hi = np.minimum(SHAFT_LENGTH, np.maximum(rim, base))
    lo[horizontal] = 0.0
    hi[horizontal] = np.where(in_tube[horizontal], SHAFT_LENGTH, -1.0)
    valid = lo <= hi
    if not np.any(valid):
        return 0.0
    return float(max(np.linalg.norm(tip[valid, :2] + s[valid, None] * axis[valid, :2], axis=1).max()
                     for s in (lo, hi)))


def phase_metrics(log, dt, limits):
    if len(log) < 4:
        return {}
    speed = np.linalg.norm(np.diff(log.p, axis=0), axis=1) / dt
    tip_accel = np.diff(log.p, n=2, axis=0) / dt**2
    joint_accel = np.diff(log.qdot, axis=0) / dt
    joint_jerk = np.diff(joint_accel, axis=0) / dt
    return {
        "joint_accel_peak": np.abs(joint_accel).max(axis=0).tolist(),
        "joint_jerk_peak": np.abs(joint_jerk).max(axis=0).tolist(),
        "joint_jerk_rms": np.sqrt(np.mean(joint_jerk**2, axis=0)).tolist(),
        "normalized_joint_jerk_peak_per_s": float(np.max(np.abs(joint_jerk) / limits.qdd_max)),
        "normalized_joint_jerk_rms_per_s": float(np.sqrt(np.mean((joint_jerk / limits.qdd_max)**2))),
        "tip_speed_variation_mm_per_s": float(np.abs(np.diff(speed)).sum()),
        "tip_accel_rms_mm_per_s2": float(np.sqrt(np.mean(np.sum(tip_accel**2, axis=1)))),
        "tip_accel_99_mm_per_s2": float(np.percentile(np.linalg.norm(tip_accel, axis=1), 99)),
        "samples": len(log),
    }


def capture_optimizer(scene):
    """Record optimizer inputs without altering the protected loop or its decisions."""
    trace = []
    advance, solve = cooperative.desired_tip_motion, cooperative._feasible_solution

    def desired(force, point, anatomy, dt, phi_max=C.PHI_MAX):
        dx = advance(force, point, anatomy, dt, phi_max)
        distances = anatomy.distances(point)
        caps = [gains.speed_limit(s, d) for s, d in zip(anatomy.structures, distances)]
        trace.append({"force_R": force.tolist(), "desired_R": (dx / dt).tolist(),
                      "caps": caps, "gain": min(caps) / phi_max, "solves": []})
        return dx

    def checked(problem, lb, ub, G, h):
        result = solve(problem, lb, ub, G, h)
        entry = trace[-1]
        entry["solves"].append(problem.names[0][1] if result is not None else "rejected")
        if result is not None:
            entry.update({
                "box_lower_slack": (result-lb).tolist(),
                "box_upper_slack": (ub-result).tolist(),
                "sdf_slack": (h-G@result).tolist(),
                "target_R": (problem._b[0] / C.DT).tolist(),
            })
        return result

    cooperative.desired_tip_motion = desired
    cooperative._feasible_solution = checked
    return trace


def clean_json(obj):
    if isinstance(obj, np.generic):
        return clean_json(obj.item())
    if isinstance(obj, dict):
        return {key: clean_json(value) for key, value in obj.items()}
    if isinstance(obj, list):
        return [clean_json(value) for value in obj]
    if isinstance(obj, float) and not np.isfinite(obj):
        return None
    return obj


def main():
    out, case, params = Path(sys.argv[1]), sys.argv[2], json.loads(sys.argv[3])
    cwd = Path.cwd()
    assert Path(cooperative.__file__).is_relative_to(cwd / "src/student")
    assert Path(data_types.__file__).is_relative_to(cwd / "course_support")
    hand = hand_model(params)
    for t in np.linspace(0.0, 420.0, 8401):
        force = hand.force_R(t)
        assert np.linalg.norm(force) <= C.PHI_MAX + 1e-12 and force[2] < 0
    scene = sim.build_scene()
    robot = sim.create_robot(force_model=hand)
    log = TrajectoryLog(scene.names)
    trace = capture_optimizer(scene) if case == "nominal" else None
    output = {"case": case, "force": params, "error": None}
    started = perf_counter()
    try:
        plan = approach.move_tool_to(robot, C.F_RT_START, log)
        output["plan_T"] = plan.T
        if case != "approach":
            cooperative.cooperative_control_mode(robot, scene, log)
    except Exception as error:
        output["error"] = f"{type(error).__name__}: {error}"
        traceback.print_exc()
    output["wall_s"] = perf_counter() - started
    output["flags"] = robot.rc_counts
    a_log, c_log = log.phase("approach"), log.phase("cooperative")
    if len(a_log) > 0:
        output["approach"] = evaluate_approach(a_log, C.F_RT_INIT, C.F_RT_START, robot.limits, robot.dt)
        output["approach"].update(phase_metrics(a_log, robot.dt, robot.limits))
    if len(c_log) > 1:
        output["cooperative"] = evaluate_cooperative(c_log, scene, robot.limits, robot.dt)
        result = output["cooperative"]
        result.update(phase_metrics(c_log, robot.dt, robot.limits))
        result["min_anatomy_clearance_mm"] = float(c_log.d[:, 1:7].min())
        result["shaft_exact_radius_mm"] = exact_shaft_radius(c_log, scene)
        velocity = np.linalg.norm(np.diff(c_log.p, axis=0), axis=1) / robot.dt
        result["seconds_below_0p1_mm_s"] = float((velocity < 0.1).sum() * robot.dt)
        result["end_tube_pose_mm"] = scene.to_tube(c_log.p[-1]).tolist()
    passed = (output.get("approach", {}).get("passed", False)
              and (case == "approach" or output.get("cooperative", {}).get("passed", False)))
    no_flags = not any(robot.rc_counts.values())
    output["status"] = ("ERROR" if output["error"] else
                        "PASS" if passed and no_flags else "FLAGS" if passed else "FAIL")
    arrays = {f"{label}_{attr}": getattr(phase, attr)
              for label, phase in (("approach", a_log), ("cooperative", c_log))
              for attr in ("t", "p", "R", "q", "qdot", "d", "rc")}
    arrays["structure_names"] = np.array(scene.names)
    np.savez_compressed(out / "trajectory.npz", **arrays)
    if trace is not None:
        (out / "optimizer.json").write_text(json.dumps(trace, allow_nan=False))
    (out / "metrics.json").write_text(json.dumps(clean_json(output), indent=2, allow_nan=False) + "\n")
    print(json.dumps(clean_json(output), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
