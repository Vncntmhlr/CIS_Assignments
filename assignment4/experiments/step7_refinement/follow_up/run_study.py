"""Run isolated Step 7 follow-up variants with the original simulator and evaluator."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
PARENT = HERE.parent
SPEC = importlib.util.spec_from_file_location("step7_runner", PARENT / "run.py")
KIT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(KIT)
CONFIG = json.loads((HERE / "config.json").read_text())
PREVIOUS = json.loads((PARENT / "config.json").read_text())
ORIGINAL_PATCHER = KIT.variant_sources


def variant_sources(base, factors):
    edits = ORIGINAL_PATCHER(base, factors)
    vf_path = KIT.STUDENT / "virtual_fixtures.py"
    vf = edits.get(vf_path, (base / vf_path).read_text())
    for key, constant, original in (
        ("stiffness", "CENTERING_STIFFNESS_N_PER_MM", 0.1),
        ("force_cap", "CENTERING_FORCE_CAP_N", 1.0),
    ):
        if key in factors:
            vf = KIT.replace(vf, f"{constant} = {original!r}", f"{constant} = {factors[key]!r}")
    edits[vf_path] = vf
    if "adaptive" in factors:
        coop_path = KIT.STUDENT / "cooperative.py"
        coop = edits.get(coop_path, (base / coop_path).read_text())
        coop = KIT.replace(coop, "from .gains import kappa_combined",
                           "from .gains import kappa_combined\nfrom .adaptive_bias import near_wall_bias")
        coop = KIT.replace(
            coop, "    force = np.asarray(phi_R, dtype=float).reshape(3) + centering_bias(scene, p_R)",
            "    hand_force = np.asarray(phi_R, dtype=float).reshape(3)\n"
            "    force = hand_force + near_wall_bias(scene, p_R, hand_force, "
            f"centering_bias(scene, p_R), {factors['adaptive']!r})",
        )
        edits[coop_path] = coop
        adaptive = (HERE / "adaptive_bias.py").read_text()
        if "detour_fraction" in factors["adaptive"]:
            adaptive = KIT.replace(
                adaptive,
                "    cancellation = min(radial_request, settings[\"cap_N\"], 0.5*np.linalg.norm(hand))",
                "    # A small inward detour requires continuing outward and downward hand force.\n"
                "    radial_target = (1.0 + settings[\"detour_fraction\"]) * radial_request\n"
                "    cancellation = min(radial_target, settings[\"cap_N\"], 0.55*np.linalg.norm(hand))",
            )
        edits[KIT.STUDENT / "adaptive_bias.py"] = adaptive
    if "intent_weight" in factors:
        coop_path = KIT.STUDENT / "cooperative.py"
        coop = edits.get(coop_path, (base / coop_path).read_text())
        coop = KIT.replace(coop, "from .gains import kappa_combined",
                           "from .gains import kappa_combined\nfrom .intent_bias import guarded_spring")
        coop = KIT.replace(
            coop, "    force = np.asarray(phi_R, dtype=float).reshape(3) + centering_bias(scene, p_R)",
            "    hand_force = np.asarray(phi_R, dtype=float).reshape(3)\n"
            "    force = hand_force + guarded_spring(scene, p_R, hand_force, "
            f"centering_bias(scene, p_R), {factors['intent_weight']!r})",
        )
        edits[coop_path] = coop
        intent = (HERE / "intent_bias.py").read_text()
        if "axial_tol" in factors:
            intent = KIT.replace(intent, "hand @ tube_rotation[:, 2] >= 0.0",
                                 f"hand @ tube_rotation[:, 2] >= -{factors['axial_tol']!r}")
        edits[KIT.STUDENT / "intent_bias.py"] = intent
    return edits


def run_case(task):
    name, case, profile, copy, destination = task
    destination.mkdir(parents=True, exist_ok=True)
    metrics = destination / "metrics.json"
    if not metrics.exists():
        command = [sys.executable, str(HERE / "worker.py"), str(destination), case, json.dumps(profile)]
        with (destination / "run.log").open("w") as log:
            result = subprocess.run(command, cwd=copy, env=KIT.environment(copy), stdout=log, stderr=subprocess.STDOUT)
        result.check_returncode()
    row = json.loads(metrics.read_text())
    assert row["force"] == profile
    duration = row.get("cooperative", {}).get("duration")
    elapsed = f"{duration:.2f}s" if duration is not None else "no cooperative data"
    print(f"{name}/{case}: {row['status']} {elapsed} {row.get('error') or ''}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variants", nargs="+", required=True)
    parser.add_argument("--suite", choices=("screen", "development", "diagnostic", "fresh", "official"), default="screen")
    parser.add_argument("--jobs", type=int, default=6)
    parser.add_argument("--out", type=Path, default=HERE / "evidence")
    parser.add_argument("--tests", action="store_true")
    parser.add_argument("--notebook", action="store_true")
    args = parser.parse_args()
    extra = HERE / "selected_variants.json"
    variants = dict(CONFIG["variants"])
    if extra.exists():
        variants.update(json.loads(extra.read_text()))
    options = {name: CONFIG["candidate_baseline"] | variants[name] for name in args.variants}
    old = PREVIOUS["official"] | PREVIOUS["tuning"] | PREVIOUS["holdout"]
    groups = {
        "screen": CONFIG["screen"], "diagnostic": CONFIG["diagnostic"],
        "official": list(PREVIOUS["official"]),
        "development": list(PREVIOUS["official"] | PREVIOUS["tuning"]) + CONFIG["diagnostic"] + ["hold_plus_y_strong"],
        "fresh": list(CONFIG["fresh"]),
    }
    profile_map = old | CONFIG["fresh"]
    out = args.out.resolve()
    (out / "patches").mkdir(parents=True, exist_ok=True)
    KIT.variant_sources = variant_sources
    copies = KIT.make_copies(options, out, CONFIG["pinned_commit"])
    tasks = [(name, case, profile_map[case], copies / name, out / "runs" / name / case)
             for name in options for case in groups[args.suite]]
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        list(pool.map(run_case, tasks))

    commands = []
    if args.tests:
        commands.append(("official_pytest.log", ["-m", "pytest", "-q", "tests/test_simulation.py", "tests/test_student.py"]))
    if args.notebook:
        commands.append(("official_notebook.log", [str(PARENT / "notebook_check.py")]))
    for name in options:
        environment = KIT.environment(copies / name)
        environment.update(IPYTHONDIR=str(out / "ipython" / name), MPLCONFIGDIR=str(out / "matplotlib"))
        for filename, command in commands:
            path = out / "runs" / name / filename
            with path.open("w") as log:
                subprocess.run([sys.executable, *command], cwd=copies / name, env=environment,
                               stdout=log, stderr=subprocess.STDOUT, check=True)
            print(f"{name}: {filename} PASS", flush=True)


if __name__ == "__main__":
    main()
