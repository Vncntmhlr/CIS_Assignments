"""Build metric tables and figures from captured trial data."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
DT = 0.020
D_RANGE = 10.0
JACC = np.array([25.0] * 3 + [np.pi / 24] * 3)
WINDOWS = ((46.0, 53.0), (89.0, 96.0))


def save_csv(path, rows):
    if rows:
        with path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


def rows_from(root):
    rows = []
    for p in sorted((root / "runs").glob("*/*/metrics.json")):
        data = json.loads(p.read_text())
        c, a = data.get("cooperative", {}), data.get("approach", {})
        rows.append({
            "variant": p.parents[1].name, "case": data["case"], "status": data["status"],
            "error": data["error"], "failed_checks": "; ".join(k for k, v in c.get("checks", {}).items() if not v),
            "cooperative_s": c.get("duration"), "wall_s": data["wall_s"],
            "anatomy_clearance_mm": c.get("min_anatomy_clearance_mm"),
            "stop_mm": c.get("final_stopper_distance"), "exact_shaft_radius_mm": c.get("shaft_exact_radius_mm"),
            "peak_tip_speed_mm_s": c.get("max_speed"), "tip_accel_p99_mm_s2": c.get("tip_accel_99_mm_per_s2"),
            "tip_speed_total_variation_mm_s": c.get("tip_speed_variation_mm_per_s"),
            "seconds_below_0p1_mm_s": c.get("seconds_below_0p1_mm_s"),
            "centerline_mean_mm": c.get("mean_centerline_dev"), "tilt_max_deg": c.get("max_tilt_deg"),
            "peak_joint_speed_ratio": c.get("max_vel_ratio"), "peak_joint_accel_ratio": c.get("max_acc_ratio"),
            "max_safe_speed_ratio": max((r["max_speed_in_dsafe"] / r["v_safe"] for r in c.get("structures", [])
                                        if r["max_speed_in_dsafe"] is not None), default=None),
            "flags": sum(data["flags"].values()), "plan_s": data.get("plan_T"),
            "approach_s": a.get("duration"), "path_mm": a.get("path_dev_mm"),
            "axis_deg": a.get("axis_dev_deg"), "sync": a.get("sync_err"),
            "final_pos_mm": a.get("final_pos_err_mm"), "final_rot_rad": a.get("final_rot_err_rad"),
            "approach_accel_ratio": a.get("max_acc_ratio"),
            "approach_jerk_peak_norm_per_s": a.get("normalized_joint_jerk_peak_per_s"),
            "approach_jerk_rms_norm_per_s": a.get("normalized_joint_jerk_rms_per_s"),
        })
    return rows


def nominal(root, variant):
    path = root / "runs" / variant / "nominal"
    with np.load(path / "trajectory.npz") as f:
        t = f["cooperative_t"][:-1]
        p, d = f["cooperative_p"], f["cooperative_d"][:-1]
        names = f["structure_names"].tolist()
        v = np.diff(p, axis=0) / np.diff(f["cooperative_t"])[:, None]
    trace = json.loads((path / "optimizer.json").read_text())
    n = min(len(t), len(trace))
    return t[:n], d[:n], v[:n], trace[:n], names


def event_table(root, variants):
    rows = []
    for variant in variants:
        t, d, v, trace, names = nominal(root, variant)
        speed = np.linalg.norm(v, axis=1)
        for low, high in WINDOWS:
            indices = np.flatnonzero((t >= low) & (t <= high))
            peak = indices[np.argmax(speed[indices])]
            for i in indices:
                event = trace[i]
                caps = np.array(event["caps"])
                row_names = [names[k] for k in np.flatnonzero(d[i] <= D_RANGE)]
                if d[i, -1] <= D_RANGE:
                    row_names.append("D reserve")
                slack = event.get("sdf_slack", [])
                row_names.extend(f"Shaft row {k+1}" for k in range(len(slack)-len(row_names)))
                rows.append({
                    "variant": variant, "window_s": f"{low:g}–{high:g}", "is_window_peak": i == peak,
                    "robot_t_s": t[i], "cooperative_t_s": t[i]-t[0], "speed_mm_s": speed[i],
                    "desired_speed_mm_s": np.linalg.norm(event["desired_R"]),
                    "tracking_target_speed_mm_s": np.linalg.norm(event.get("target_R", event["desired_R"])),
                    "actual_R_mm_s": json.dumps(v[i].tolist()), "desired_R_mm_s": json.dumps(event["desired_R"]),
                    "hand_R_N": json.dumps(event["force_R"]),
                    "gain_mm_s_N": event["gain"], "limiting_gain_structures": ", ".join(np.array(names)[np.isclose(caps, caps.min())]),
                    "all_distances_mm": json.dumps(d[i].tolist()), "all_caps_mm_s": json.dumps(caps.tolist()),
                    "in_range_SDF": ", ".join(row_names),
                    "active_SDF": ", ".join(k for k, s in zip(row_names, slack) if s <= 1e-8),
                    "least_SDF_slack_mm": min(slack, default=None),
                    "active_joint_bound": ", ".join(f"{side}{k+1}" for side, key in
                                                     (("L", "box_lower_slack"), ("U", "box_upper_slack"))
                                                     for k, s in enumerate(event.get(key, [])) if s <= 1e-9),
                    "solver": "; ".join(event["solves"]),
                })
    return rows


def depth_table(root, variants):
    rows = []
    for variant in variants:
        t, d, v, trace, _ = nominal(root, variant)
        speed = np.linalg.norm(v, axis=1)
        for low, high in ((40.0, 48.0), (3.5, 10.0)):
            indices = np.flatnonzero((d[:, -1] >= low) & (d[:, -1] <= high))
            if len(indices):
                peak = indices[np.argmax(speed[indices])]
                rows.append({"variant": variant, "stopper_distance_band_mm": f"{low:g}–{high:g}",
                             "peak_t_s": t[peak], "at_stopper_distance_mm": d[peak, -1],
                             "peak_tip_speed_mm_s": speed[peak], "gain_mm_s_N": trace[peak]["gain"]})
    return rows


def plot_peaks(root, target, variants, name):
    fig, panes = plt.subplots(2, 2, figsize=(11, 6), sharex="col")
    for variant in variants:
        t, d, v, trace, _ = nominal(root, variant)
        actual = np.linalg.norm(v, axis=1)
        wanted = np.linalg.norm([x["desired_R"] for x in trace], axis=1)
        selected = np.linalg.norm([x.get("target_R", x["desired_R"]) for x in trace], axis=1)
        for col, (low, high) in enumerate(WINDOWS):
            window = (t >= low) & (t <= high)
            opts = {"color": "black"} if variant == "baseline" else {}
            line, = panes[0, col].plot(t[window], actual[window], label=variant, **opts)
            if variant in ("baseline", "rise_15"):
                panes[0, col].plot(t[window], selected[window], ls=":", color=line.get_color(), alpha=.8)
            if variant == "baseline":
                panes[1, col].plot(t[window], wanted[window], color="black", lw=2, label="Desired norm")
                for k in ([5, 6] if col == 0 else [0, 4, 7]):
                    panes[1, col].plot(t[window], np.array([x["caps"][k] for x in trace])[window],
                                       label=f"S{k+1} cap", lw=1)
                panes[0, col].set_xlim(low, high)
    for ax in panes.ravel():
        ax.grid(alpha=.25)
    for ax in panes[1]:
        ax.set_xlabel("Robot clock (s)")
        ax.legend(fontsize=8, ncol=2)
    panes[0, 0].legend(fontsize=8)
    panes[0, 0].set_ylabel("Actual tip speed (mm/s)")
    panes[1, 0].set_ylabel("Baseline speed and caps (mm/s)")
    panes[0, 0].set_title("Between the spheres")
    panes[0, 1].set_title("Donut exit and stopper approach")
    fig.tight_layout()
    fig.savefig(target / name, dpi=165)
    plt.close(fig)


def plot_approach(root, target):
    fig, axes = plt.subplots(3, 1, figsize=(9.5, 7), sharex=True)
    for variant in ("baseline", "quintic"):
        with np.load(root / "runs" / variant / "approach" / "trajectory.npz") as f:
            t, qdot = f["approach_t"], f["approach_qdot"]
            p = f["approach_p"]
        axes[0].plot(t[:-1], np.linalg.norm(np.diff(p, axis=0), axis=1)/DT, label=variant)
        axes[1].plot(t[1:], np.diff(qdot[:, 3])/DT/JACC[3], label=variant)
        axes[2].plot(t[2:], np.diff(qdot[:, 3], n=2)/DT**2/JACC[3], label=variant)
    for ax, label in zip(axes, ("Tip speed (mm/s)", "Joint 4 accel. / limit", "Joint 4 jerk / accel. limit (1/s)")):
        ax.set_ylabel(label)
        ax.grid(alpha=.25)
    axes[0].legend()
    axes[-1].set_xlabel("Approach time (s)")
    fig.tight_layout()
    fig.savefig(target / "approach_profiles.png", dpi=165)
    plt.close(fig)


def plot_margins(rows, target):
    config = json.loads((HERE / "config.json").read_text())
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for case in config["screen"]:
        points = [(config["variants"].get(r["variant"], {}).get("margin", .05), r)
                  for r in rows if r["case"] == case and
                  (r["variant"] == "baseline" or r["variant"].startswith("margin_"))]
        points.sort(key=lambda pair: pair[0])
        line, = axes[0].plot([x for x, r in points], [r["anatomy_clearance_mm"] for x, r in points],
                             marker=".", label=case)
        axes[1].plot([x for x, r in points], [r["cooperative_s"] for x, r in points],
                     marker=".", color=line.get_color())
        for x, r in points:
            if r["status"] != "PASS":
                axes[0].scatter(x, r["anatomy_clearance_mm"], marker="x", color="black", zorder=3)
                axes[1].scatter(x, r["cooperative_s"], marker="x", color="black", zorder=3)
    for ax in axes:
        ax.set_xlabel("Configured non-stopper clearance (mm)")
        ax.grid(alpha=.25)
    axes[0].set_ylabel("Min. internal anatomy clearance (mm)")
    axes[1].set_ylabel("Cooperative duration (s)")
    axes[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(target / "margin_sweep.png", dpi=165)
    plt.close(fig)


def plot_holdout(root, target, candidate, rows):
    failed = [r["case"] for r in rows if r["variant"] == candidate and
              r["case"].startswith("hold_") and r["status"] != "PASS"]
    if not failed:
        return
    fig, axes = plt.subplots(len(failed), 1, figsize=(9, 2.5 * len(failed)), sharex=True, squeeze=False)
    for ax, case in zip(axes[:, 0], failed):
        for variant in ("baseline", candidate):
            with np.load(root / "runs" / variant / case / "trajectory.npz") as f:
                t = f["cooperative_t"]
                ax.plot(t-t[0], f["cooperative_d"][:, -1], label=variant)
        ax.axhline(.2, color="black", ls=":", label="Stop threshold")
        ax.set_title(case.removeprefix("hold_").replace("_", " ").capitalize())
        ax.set_ylabel("Distance to D (mm)")
        ax.grid(alpha=.25)
    axes[0, 0].legend(fontsize=8)
    axes[-1, 0].set_xlabel("Cooperative phase time (s)")
    fig.tight_layout()
    fig.savefig(target / "holdout_stalls.png", dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "evidence")
    parser.add_argument("--candidate")
    args = parser.parse_args()
    root = args.out
    table, plot = root / "tables", root / "plots"
    table.mkdir(exist_ok=True)
    plot.mkdir(exist_ok=True)
    rows = rows_from(root)
    save_csv(table / "trials.csv", rows)
    variants = [x for x in ("baseline", "brake_3", "round_075", "rise_15", args.candidate)
                if x and (root / "runs" / x / "nominal" / "optimizer.json").exists()]
    events = event_table(root, variants)
    save_csv(table / "peak_windows.csv", events)
    save_csv(table / "window_peaks.csv", [r for r in events if r["is_window_peak"]])
    save_csv(table / "depth_matched_peaks.csv", depth_table(root, variants))
    plot_peaks(root, plot, variants, "cooperative_speed_peaks.png")
    plot_approach(root, plot)
    plot_margins(rows, plot)
    if args.candidate:
        save_csv(table / "baseline_candidate.csv", [r for r in rows if r["variant"] in ("baseline", args.candidate)])
        plot_holdout(root, plot, args.candidate, rows)


if __name__ == "__main__":
    main()
