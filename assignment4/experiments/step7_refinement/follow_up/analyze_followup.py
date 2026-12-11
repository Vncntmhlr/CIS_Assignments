"""Build per-run and paired summaries and figures from saved follow-up trajectories."""
import argparse
import csv
import json
import os
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parent
os.environ.setdefault("MPLCONFIGDIR", str(HERE / "evidence" / "matplotlib"))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

CONFIG = json.loads((HERE / "config.json").read_text())
PARENT = json.loads((HERE.parent / "config.json").read_text())
EVIDENCE = HERE / "evidence"
TABLES = EVIDENCE / "tables"
FIGURES = EVIDENCE / "figures"
COLORS = ("#585e67", "#027d81", "#b95626", "#6d4f9c")
STYLES = ("-", "-", "--", ":")


def write_csv(name, rows):
    if not rows:
        return
    with (TABLES / name).open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def read_runs():
    records = {}
    for path in sorted((EVIDENCE / "runs").glob("*/*/metrics.json")):
        data = json.loads(path.read_text())
        c = data.get("cooperative", {})
        cpu = json.loads((path.parent / "controller_cpu.json").read_text())
        key = path.parent.parent.name, data["case"]
        records[key] = {
            "variant": key[0], "case": key[1], "status": data["status"],
            "coop_s": c.get("duration"), "stopper_mm": c.get("final_stopper_distance"),
            "min_nond_clearance_mm": min((s["min_d"] for s in c["structures"][:-1]), default=None) if c else None,
            "shaft_radius_mm": c.get("shaft_exact_radius_mm"), "max_speed_mm_s": c.get("max_speed"),
            "accel_p99_mm_s2": c.get("tip_accel_99_mm_per_s2"), "accel_rms_mm_s2": c.get("tip_accel_rms_mm_per_s2"),
            "joint_jerk_rms_normalized_per_s": c.get("normalized_joint_jerk_rms_per_s"),
            "speed_variation_mm_s": c.get("tip_speed_variation_mm_per_s"),
            "n_speed_violations": sum(not s["speed_ok"] for s in c.get("structures", ())),
            "n_penetrations": sum(s["penetrated"] for s in c.get("structures", ())),
            "n_clips": sum(data["flags"].values()), "rejected_solves": cpu.get("rejected_solves", 0),
            "cpu_us_per_call": cpu["controller_cpu_ns"] / (1000*cpu["controller_calls"]) if cpu.get("controller_calls") else None,
            "shaft_rows_binding": cpu.get("shaft_rows_binding", 0), "error": data["error"],
        }
    return records


def summarize(records):
    development = list(PARENT["official"] | PARENT["tuning"]) + CONFIG["diagnostic"] + ["hold_plus_y_strong"]
    suites = {"screen": CONFIG["screen"], "development": development,
              "official": list(PARENT["official"]), "fresh": list(CONFIG["fresh"])}
    variants = sorted({variant for variant, _ in records})
    rows = []
    for name, cases in suites.items():
        baseline = {case: records.get(("base025", case)) for case in cases}
        for variant in variants:
            runs = {case: records[variant, case] for case in cases if (variant, case) in records}
            if not runs:
                continue
            paired_passes = [(value, baseline[case]) for case, value in runs.items()
                             if baseline[case] and value["status"] == baseline[case]["status"] == "PASS"]
            values = list(runs.values())
            rows.append({
                "suite": name, "variant": variant, "runs": len(runs), "expected": len(cases),
                "passes": sum(row["status"] == "PASS" for row in values),
                "paired_passes": len(paired_passes),
                "paired_median_time_delta_s": median((a["coop_s"]-b["coop_s"] for a,b in paired_passes)) if paired_passes else None,
                "paired_median_p99_accel_change_pct": median((100*(a["accel_p99_mm_s2"]/b["accel_p99_mm_s2"]-1) for a,b in paired_passes)) if paired_passes else None,
                "paired_median_rms_accel_change_pct": median((100*(a["accel_rms_mm_s2"]/b["accel_rms_mm_s2"]-1) for a,b in paired_passes)) if paired_passes else None,
                "min_nond_clearance_mm": min((row["min_nond_clearance_mm"] for row in values if row["min_nond_clearance_mm"] is not None), default=None),
                "worst_shaft_radius_mm": max((row["shaft_radius_mm"] for row in values if row["shaft_radius_mm"] is not None), default=None),
                "n_speed_violations": sum(row["n_speed_violations"] for row in values),
                "n_penetrations": sum(row["n_penetrations"] for row in values),
                "n_clips": sum(row["n_clips"] for row in values),
                "rejected_solves": sum(row["rejected_solves"] for row in values),
            })
    write_csv("suite_summary.csv", rows)


def trajectory(variant, case):
    path = EVIDENCE / "runs" / variant / case / "trajectory.npz"
    return np.load(path) if path.exists() else None


def plot_timeouts(final_variant, comparator):
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.55), sharex=True, sharey=True, layout="constrained")
    titles = ("Strong −x", "−x / −y", "+x / +y")
    labels = {"base025": "0.25 mm baseline", "guarded_shaft_brake_3": "Guarded spring and shaft, 3 mm/s²",
              "guarded_shaft": "Guarded spring and shaft, 5 mm/s²"}
    for ax, case, title in zip(axes, CONFIG["diagnostic"], titles):
        for variant, color, style in zip(dict.fromkeys(("base025", final_variant, comparator)), COLORS, STYLES):
            trace = trajectory(variant, case)
            if trace is None:
                continue
            with trace:
                t, d = trace["cooperative_t"], trace["cooperative_d"][:, -1]
                ax.plot(t-t[0], d, ls=style, color=color, label=labels.get(variant, variant))
                ax.plot(t[-1]-t[0], d[-1], "o", color=color, ms=3)
        ax.axhline(0.2, color="#000000", lw=0.75, ls=":", label="Stop threshold")
        ax.set(title=title, xlabel="Cooperative time (s)", xlim=(0, 304))
        ax.grid(alpha=0.22)
    axes[0].set_ylabel("Distance to stopper (mm)")
    axes[-1].legend(loc="upper right", frameon=False, fontsize=8)
    fig.savefig(FIGURES / "lateral_timeout_progress.png", dpi=175)
    plt.close(fig)


def plot_braking():
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 5.2), sharex=True, layout="constrained")
    for variant, color, style, label in zip(("base025", "brake_3"), COLORS, STYLES, ("5 mm/s²", "3 mm/s²")):
        with trajectory(variant, "nominal") as trace:
            p, t, d = (trace[f"cooperative_{key}"] for key in ("p", "t", "d"))
            dt = t[1]-t[0]
            speed = np.linalg.norm(np.diff(p, axis=0)/dt, axis=1)
            acceleration = np.linalg.norm(np.diff(p, n=2, axis=0)/dt**2, axis=1)
            depth = 100.0-d[:, -1]
            axes[0].plot(depth[1:], speed, color=color, ls=style, label=label)
            axes[1].plot(depth[1:-1], acceleration, color=color, ls=style, alpha=0.8)
    axes[0].set(ylabel="Tip speed (mm/s)", title="Nominal motion under the two braking envelopes")
    axes[1].set(xlabel="Tip depth in tube (mm)", ylabel="Tip acceleration (mm/s²)")
    axes[0].legend(loc="upper right", frameon=False)
    for ax in axes:
        ax.grid(alpha=0.22)
    fig.savefig(FIGURES / "nominal_braking_comparison.png", dpi=175)
    plt.close(fig)


def plot_shaft():
    fig, ax = plt.subplots(figsize=(7.2, 3.9), layout="constrained")
    variants = ("base025", "shaft")
    pairs = []
    for variant, color, label in zip(variants, COLORS, ("Tip constraints", "Tip and shaft constraints")):
        source = EVIDENCE / "probe" / variant
        rows = json.loads((source / "shaft_probe.json").read_text())
        pairs.append(rows)
        with np.load(source / "shaft_probe.npz") as trace:
            chosen = rows[33]
            data = trace[chosen["trace"]]
            ax.plot(data[:, 0], data[:, 4], color=color, label=label)
    ax.axhline(10.0, color="#000000", lw=0.9, ls=":", label="Tube radius")
    ax.set(xlabel="Time from tilted pose (s)", ylabel="Maximum inserted shaft radius (mm)",
           title="Near-wall rim probe at 35 mm depth and 4.58° tilt")
    ax.legend(loc="upper left", frameon=False)
    ax.grid(alpha=0.22)
    fig.savefig(FIGURES / "shaft_rim_probe.png", dpi=175)
    plt.close(fig)
    write_csv("shaft_probe_pairs.csv", [
        {"depth_mm": a["depth_mm"], "tilt_rad": a["tilt_rad"], "initial_rim_clearance_mm": a["initial_rim_clearance_mm"],
         "base_max_radius_mm": a["max_shaft_radius_mm"], "shaft_max_radius_mm": b["max_shaft_radius_mm"],
         "base_min_tip_clearance_mm": a["min_tip_clearance_mm"], "shaft_min_tip_clearance_mm": b["min_tip_clearance_mm"],
         "shaft_binding_steps": b["binding_rows"], "base_error": a["error"], "shaft_error": b["error"]}
        for a, b in zip(*pairs)
    ])


def main():
    global EVIDENCE, TABLES, FIGURES
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=EVIDENCE)
    EVIDENCE = parser.parse_args().out.resolve()
    TABLES, FIGURES = EVIDENCE / "tables", EVIDENCE / "figures"
    TABLES.mkdir(exist_ok=True)
    FIGURES.mkdir(exist_ok=True)
    records = read_runs()
    write_csv("comparison_by_run.csv", list(records.values()))
    summarize(records)
    freeze = HERE / "final_validation.json"
    selection = json.loads(freeze.read_text()) if freeze.exists() else {"primary": "wide_shaft", "comparison": "wide_shaft_brake_3"}
    plot_timeouts(selection["primary"], selection["comparison"])
    plot_braking()
    plot_shaft()


if __name__ == "__main__":
    main()
