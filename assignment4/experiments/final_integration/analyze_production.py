"""Verify the saved notebook trajectory and generate final report figures and tables."""
import csv
import json
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
EVIDENCE = HERE / "evidence"
ARCHIVE = HERE.parent / "step7_refinement" / "follow_up" / "evidence" / "runs"
REPORT = HERE / "report_evidence"
TIMEOUT_CASES = ("hold_minus_x_strong", "hold_minus_x_minus_y", "hold_plus_x_plus_y")


def write_csv(filename, rows):
    with (REPORT / filename).open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def check_notebook_trace(nominal):
    with (PROJECT / "notebooks" / "results" / "trajectory.csv").open(newline="") as csv_file:
        rows = list(csv.DictReader(csv_file))
    assert len(rows) == len(nominal["approach_t"]) + len(nominal["cooperative_t"])
    for phase in ("approach", "cooperative"):
        phase_rows = [row for row in rows if row["phase"] == phase]
        groups = (
            ("t", ["t"], 5e-5, 0.0), ("rc", ["rc"], 0.0, 0.0),
            ("q", [f"q{i}" for i in range(1, 7)], 1e-12, 5e-6),
            ("qdot", [f"qdot{i}" for i in range(1, 7)], 1e-12, 5e-6),
            ("p", ["px", "py", "pz"], 5.01e-7, 0.0),
            ("R", [f"R{i}{j}" for i in range(1, 4) for j in range(1, 4)], 5.01e-9, 0.0),
            ("d", [f"D[{name}]" for name in nominal["structure_names"]], 5.01e-7, 0.0),
        )
        for key, columns, atol, rtol in groups:
            original = nominal[f"{phase}_{key}"]
            exported = np.array([[float(row[column]) for column in columns] for row in phase_rows])
            np.testing.assert_allclose(exported.reshape(original.shape), original, atol=atol, rtol=rtol, equal_nan=True)
    return len(rows)


def plot_nominal(trace):
    t = trace["cooperative_t"] - trace["cooperative_t"][0]
    distances = trace["cooperative_d"]
    speed = np.linalg.norm(np.diff(trace["cooperative_p"], axis=0), axis=1) / np.diff(t)
    fig, axes = plt.subplots(2, 1, figsize=(8.2, 5.6), sharex=True, layout="constrained")
    axes[0].plot(t, distances[:, :-1].min(axis=1), color="#057881", label="Nearest non-stopper structure")
    axes[0].axhline(0.25, color="#9c433d", ls="--", label="0.25 mm fixture margin")
    axes[0].set(title="Nominal cooperative motion", ylabel="Signed clearance (mm)", ylim=(0, 10.5))
    axes[0].legend(loc="upper right", frameon=False)
    axes[1].plot(t[1:], speed, color="#057881")
    axes[1].set(xlabel="Cooperative time (s)", ylabel="Actual tip speed (mm/s)")
    for ax in axes:
        ax.grid(alpha=0.22)
    fig.savefig(REPORT / "nominal_motion.png", dpi=180)
    plt.close(fig)


def plot_recovery():
    fig, axes = plt.subplots(1, 3, figsize=(10.6, 3.5), sharex=True, sharey=True, layout="constrained")
    for ax, case, label in zip(axes, TIMEOUT_CASES, ("Strong −x", "−x / −y", "+x / +y")):
        for root, color, name in (
            (ARCHIVE / "base025", "#585e67", "0.25 mm baseline"),
            (EVIDENCE / "runs", "#057881", "Final controller"),
        ):
            with np.load(root / case / "trajectory.npz") as trace:
                t = trace["cooperative_t"] - trace["cooperative_t"][0]
                d = trace["cooperative_d"][:, -1]
            ax.plot(t, d, color=color, label=name)
            ax.plot(t[-1], d[-1], "o", ms=3, color=color)
        ax.axhline(0.2, color="#222222", ls=":", lw=0.9, label="Stop threshold")
        ax.set(title=label, xlabel="Cooperative time (s)", xlim=(0, 304))
        ax.grid(alpha=0.22)
    axes[0].set_ylabel("Distance to stopper (mm)")
    axes[-1].legend(loc="upper right", frameon=False)
    fig.savefig(REPORT / "lateral_recovery.png", dpi=180)
    plt.close(fig)


def compare_braking(rows, names):
    pairs = []
    for name in names:
        previous = json.loads((ARCHIVE / "guarded_shaft" / name / "metrics.json").read_text())["cooperative"]
        pairs.append((previous, rows[name]["cooperative"]))
    return {
        "median_completion_delta_s": median(b["duration"] - a["duration"] for a, b in pairs),
        "median_p99_accel_change_pct": median(100 * (b["tip_accel_99_mm_per_s2"] / a["tip_accel_99_mm_per_s2"] - 1) for a, b in pairs),
        "median_rms_accel_change_pct": median(100 * (b["tip_accel_rms_mm_per_s2"] / a["tip_accel_rms_mm_per_s2"] - 1) for a, b in pairs),
    }


def main():
    REPORT.mkdir(exist_ok=True)
    rows = {file.parent.name: json.loads(file.read_text()) for file in sorted((EVIDENCE / "runs").glob("*/metrics.json"))}
    assert len(rows) == 23 and all(row["status"] == "PASS" for row in rows.values())
    profile_rows = []
    for case, row in rows.items():
        path = EVIDENCE / "runs" / case
        cpu = json.loads((path / "controller_cpu.json").read_text())
        cooperative = row["cooperative"]
        base = json.loads((ARCHIVE / "base025" / case / "metrics.json").read_text())
        profile_rows.append({
            "case": case, "suite": "fresh" if case.startswith("fresh_") else "development",
            "input_force_profile_json": json.dumps(row["force"], separators=(",", ":")),
            "baseline_status": base["status"], "baseline_cooperative_s": base["cooperative"]["duration"],
            "final_status": row["status"], "final_cooperative_s": cooperative["duration"],
            "stopper_mm": cooperative["final_stopper_distance"],
            "min_nond_clearance_mm": min(s["min_d"] for s in cooperative["structures"][:-1]),
            "min_BC_clearance_mm": cooperative["min_anatomy_clearance_mm"],
            "shaft_max_radius_mm": cooperative["shaft_exact_radius_mm"],
            "tip_speed_peak_mm_s": cooperative["max_speed"],
            "safe_region_peak_speed_ratio": max(s["max_speed_in_dsafe"] / s["v_safe"] for s in cooperative["structures"]
                                                if s["max_speed_in_dsafe"] is not None),
            "tip_acceleration_p99_mm_s2": cooperative["tip_accel_99_mm_per_s2"],
            "tip_acceleration_rms_mm_s2": cooperative["tip_accel_rms_mm_per_s2"],
            "rejected_solves": cpu.get("rejected_solves", 0),
            "joint_clipping_count": sum(row["flags"].values()),
        })
        with np.load(path / "trajectory.npz") as current, np.load(ARCHIVE / "guarded_shaft_brake_3" / case / "trajectory.npz") as approved:
            assert current.files == approved.files
            for key in current.files:
                assert np.array_equal(current[key], approved[key], equal_nan=current[key].dtype.kind == "f"), (case, key)

    nominal = rows["nominal"]
    write_csv("validation_profiles.csv", profile_rows)
    write_csv("nominal_clearances.csv", nominal["cooperative"]["structures"])
    with np.load(EVIDENCE / "runs" / "nominal" / "trajectory.npz") as trace:
        count = check_notebook_trace(trace)
        plot_nominal(trace)
    plot_recovery()
    summary = {
        "passed": len(rows), "exact_trajectory_matches_to_approved": len(rows), "notebook_csv_rows": count,
        "nominal_approach": nominal["approach"], "nominal_cooperative": nominal["cooperative"],
        "stopper_range_mm": [min(row["stopper_mm"] for row in profile_rows), max(row["stopper_mm"] for row in profile_rows)],
        "min_nond_clearance_mm": min(row["min_nond_clearance_mm"] for row in profile_rows),
        "min_BC_clearance_mm": min(row["min_BC_clearance_mm"] for row in profile_rows),
        "max_shaft_radius_mm": max(row["shaft_max_radius_mm"] for row in profile_rows),
        "max_safe_region_speed_ratio": max(row["safe_region_peak_speed_ratio"] for row in profile_rows),
        "total_clipping_flags": sum(row["joint_clipping_count"] for row in profile_rows),
        "total_rejected_solves": sum(row["rejected_solves"] for row in profile_rows),
        "braking_comparison": {
            suite: compare_braking(rows, [row["case"] for row in profile_rows if row["suite"] == suite])
            for suite in ("development", "fresh")
        },
    }
    (REPORT / "validation_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"{count} notebook export rows agree with nominal simulation at CSV precision.")
    print(f"All {len(rows)} production trajectories match the approved follow-up trajectories exactly.")


if __name__ == "__main__":
    main()
