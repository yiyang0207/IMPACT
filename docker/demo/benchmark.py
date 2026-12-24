"""Run the authors' planners and evaluation on the 20 scenes with substitute object costs.

The paper asks GPT-4o for one cost per object. The answers are not in the repository (every "cost" in
assets/scenes is -1), so this script does NOT reproduce the vision-language part. It replaces
`fetch_cost_dict` with a fixed rule:

  rule : 8 for the objects the authors list in `high_cost_object`, 3 for the others
         (8 and 3 are the example values in the paper)
  zero : 0 for every object (the ablation "Same Cost for All" of Table II, which needs no model)

With all costs 0 the released A* stops with "No objects found to analyze"; in that case only, the push analysis
is skipped and the unchanged map is used.

Everything else is the authors' code: `impact_planning.main` (camera images, voxel cost map, planner) and
`execute_path.main` (smoothing, inverse kinematics, PyBullet execution, metrics), run without a window.

The success rates printed next to the paper's are therefore NOT a test of the paper. The script prints every
criterion written before the first run, with its limits unchanged, but the exit code only tells whether the
software works: scenes load, planners find paths, paths are executed. With STRICT=1 all criteria must hold.
"""
import argparse
import contextlib
import json
import multiprocessing
import os
import random
import sys
import tempfile
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pybullet

REPO = Path(os.environ.get("IMPACT_DIR", "/opt/impact"))
sys.path.insert(0, str(REPO))

import execute_path  # noqa: E402
import impact_planning  # noqa: E402
import simulation.cost_map  # noqa: E402
import simulation.evaluation  # noqa: E402
import simulation.scene  # noqa: E402

ALGOS = ["rrt", "rrt_star", "a_star_plain", "a_star"]
HIGH_COST, LOW_COST = 8, 3
AUTHORS_LIMIT_S = 20
COST_MAP_ARRAYS = ["voxel_grid", "voxel_size", "origin"]  # all that the planners use
SCENES = [f"scene{i:02d}" for i in range(1, 21)]

# Paper: Table I, rows "VLM Cost" (reach %, path cost, contact s, unsafe displacement cm, success %)
PAPER = {
    "rrt": (62.91, 9.04, 1.22, 7.84, 57.25),
    "rrt_star": (59.50, 9.11, 1.26, 7.80, 50.75),
    "a_star_plain": (58.25, 6.71, 5.93, 3.82, 57.50),
    "a_star": (78.00, 5.93, 4.18, 2.51, 73.75),
}
# Paper: Table II, "Same Cost for All" (success %)
PAPER_ZERO = {"rrt": 44.50, "rrt_star": 42.50, "a_star": 65.00}


def scene_file(scene):
    return REPO / "assets" / "scenes" / scene / "scene.json"


def substitute_costs(scene, mode):
    data = json.loads(scene_file(scene).read_text())
    unsafe = set(data.get("high_cost_object", []))

    def fetch_cost_dict(image_set):
        # Same keys as the model's answer: PyBullet body id = position in the scene + 2
        if mode == "zero":
            return {i + 2: 0 for i in image_set.scene_objects}
        return {i + 2: HIGH_COST if name in unsafe else LOW_COST
                for i, name in image_set.scene_objects.items()}

    return fetch_cost_dict


def headless_client(self, gui=False):
    return ORIGINAL_CLIENT(self, gui=False)


ORIGINAL_CLIENT = simulation.scene.Scene.start_physics_client


ORIGINAL_ANALYSIS = impact_planning.analyze_push_safety
ORIGINAL_RESET = simulation.evaluation.reset_scene


def analysis_allowing_no_objects(voxel_grid, visualize=False):
    try:
        return ORIGINAL_ANALYSIS(voxel_grid, visualize=visualize)
    except ValueError:
        base = impact_planning.process_voxel_scene(voxel_grid, visualize=False)
        return base, base.copy()


def contact_bits(scene):
    """Same obstacles as Scene.get_obstacles, with a bit instead of a cost, to know which ones were touched."""
    return [(obj.id, 1 << obj.id) for obj in scene.scene_objects if obj.id != scene.target_id] + [
        (scene.base_id, 1 << scene.base_id)]


def settle(scene_name, steps=2400):
    """Positions of the objects after `steps` (10 s) without a robot."""
    scene = simulation.scene.Scene(scene_data=json.loads(scene_file(scene_name).read_text()), name=scene_name)
    scene.start_physics_client(gui=False)
    scene.load_all_models()
    for _ in range(steps):
        pybullet.stepSimulation()
    rest = {o.name: pybullet.getBasePositionAndOrientation(o.id)[0] for o in scene.scene_objects}
    moved = {o.name: 100 * float(np.linalg.norm(np.subtract(rest[o.name], o.position))) for o in scene.scene_objects}
    pybullet.disconnect()
    return rest, moved


def cached_cost_map(cache_file):
    """The cost map depends only on the scene and the costs, and building it takes most of the planning time:
    build it once with the authors' class and keep it for the other planners and seeds."""
    def build(*args, **kwargs):
        if cache_file.exists():
            cost_map = object.__new__(simulation.cost_map.CostMap)
            with np.load(cache_file) as saved:
                for name in COST_MAP_ARRAYS:
                    setattr(cost_map, name, saved[name])
            return cost_map
        cost_map = simulation.cost_map.CostMap(*args, **kwargs)
        partial = cache_file.with_suffix(f".{os.getpid()}.npz")
        np.savez(partial, **{name: getattr(cost_map, name) for name in COST_MAP_ARRAYS})
        partial.replace(cache_file)
        return cost_map

    return build


def nothing(*_args, **_kwargs):
    return None


def make_workspace(work, run_dir):
    """The authors use paths relative to the repository and rewrite the URDF files at every start, so each
    process gets its own folder with links to the meshes."""
    for obj in (REPO / "assets" / "objects").iterdir():
        target = work / "assets" / "objects" / obj.name
        target.mkdir(parents=True)
        for item in obj.iterdir():
            if item.suffix != ".urdf":
                (target / item.name).symlink_to(item)
    (work / "assets" / "scenes").symlink_to(REPO / "assets" / "scenes")
    (work / "logs").symlink_to(run_dir)
    os.chdir(work)


def run_one(job):
    scene, algo, mode, seed, out_dir, limit = job
    run_dir = Path(out_dir) / mode / f"seed{seed:02d}"
    run_dir.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="impact_") as work:
        make_workspace(Path(work), run_dir)
        row = run_in_workspace(scene, algo, mode, seed, run_dir, limit)
        os.chdir(REPO)
    return row


def run_in_workspace(scene, algo, mode, seed, run_dir, limit):
    random.seed(seed)
    np.random.seed(seed)
    simulation.scene.fetch_cost_dict = substitute_costs(scene, mode)
    simulation.scene.Scene.start_physics_client = headless_client
    simulation.cost_map.CostMap.visualize_voxel_grid = nothing
    simulation.evaluation.MAX_DURATION = limit
    # The second execution in execute_path.py only records the video.
    execute_path.execute_smooth_xyz = nothing
    execute_path.execute_smooth_xyz_yaw = nothing

    simulation.scene.CostMap = cached_cost_map(run_dir.parent / f"cost_map_{scene}.npz")
    impact_planning.analyze_push_safety = analysis_allowing_no_objects
    simulation.scene.Scene.get_obstacles = contact_bits
    final = {}

    def record_and_reset(scene_obj, robot, initial_state):
        for obj in scene_obj.scene_objects:
            final[obj.name] = pybullet.getBasePositionAndOrientation(obj.id)[0]
        ORIGINAL_RESET(scene_obj, robot, initial_state)

    simulation.evaluation.reset_scene = record_and_reset

    args = argparse.Namespace(scene=scene, algo=algo)
    row = {"scene": scene, "algo": algo, "costs": mode, "seed": seed, "path": False, "error": "",
           "reach": 0, "success": 0}
    log_dir = run_dir / scene / algo
    log_dir.mkdir(parents=True, exist_ok=True)
    name = f"{scene}-{algo}"
    with open(log_dir / "output.txt", "w") as log, contextlib.redirect_stdout(log), \
            contextlib.redirect_stderr(log):
        try:
            start = time.time()
            impact_planning.main(args)
            row["plan_s"] = round(time.time() - start, 2)
            row["path"] = (log_dir / f"{name}_path.json").exists()
            start = time.time()
            execute_path.main(args)
            row["exec_s"] = round(time.time() - start, 2)
            rest, _ = settle(scene)
        except Exception as err:  # a planner without a path raises in the authors' code
            row["error"] = f"{type(err).__name__}: {err}"
        finally:
            row["cost_map"] = (run_dir.parent / f"cost_map_{scene}.npz").exists()
            plt.close("all")
            if pybullet.isConnected():
                pybullet.disconnect()

    metrics_file = log_dir / f"{name}_metrics.json"
    if metrics_file.exists():
        metrics = json.loads(metrics_file.read_text())
        data = json.loads(scene_file(scene).read_text())
        unsafe = data.get("high_cost_object", [])
        touched = [name for i, name in enumerate(data["object_models"]) if int(metrics["path_cost"]) >> (i + 2) & 1]
        table = 10 * (int(metrics["path_cost"]) >> 1 & 1)
        rule_cost = table + sum(HIGH_COST if name in unsafe else LOW_COST for name in touched)
        metrics["path_cost"] = rule_cost if mode == "rule" else table
        metrics["contacts"] = touched + (["table"] if table else [])
        metrics_file.write_text(json.dumps(metrics, indent=4))
        moved = [100 * metrics["displacement:" + obj] for obj in unsafe]
        pushed = [100 * float(np.linalg.norm(np.subtract(final[obj], rest[obj]))) for obj in unsafe]
        row.update(reach=metrics["reach_target"], path_cost=metrics["path_cost"], rule_cost=rule_cost,
                   contacts=metrics["contacts"], contact_s=metrics["collision_time"],
                   sim_s=metrics["reach_target_time"], unsafe_cm=moved, unsafe_from_rest_cm=pushed)

        def success(cost, displacement):
            return int(row["reach"] == 1 and cost < 10 and row["contact_s"] < 100
                       and all(d < 10 for d in displacement))

        row["success"] = success(row["path_cost"], moved)
        row["success_rule_cost"] = success(rule_cost, moved)
        row["success_from_rest"] = success(rule_cost, pushed)
    return row


def mean(values):
    return float(np.mean(values)) if len(values) else float("nan")


def summarise(rows, algos, modes):
    table = {}
    for mode in modes:
        for algo in algos:
            sel = [r for r in rows if r["algo"] == algo and r["costs"] == mode]
            if not sel:
                continue
            done = [r for r in sel if "path_cost" in r]
            table[mode, algo] = {
                "runs": len(sel),
                "paths": sum(r["path"] for r in sel),
                "scenes_with_path": len({r["scene"] for r in sel if r["path"]}),
                "reach": 100 * mean([r["reach"] for r in sel]),
                "path_cost": mean([r["path_cost"] for r in done]),
                "contact_s": mean([r["contact_s"] for r in done]),
                "unsafe_cm": mean([d for r in done for d in r["unsafe_cm"]]),
                "success": 100 * mean([r["success"] for r in sel]),
                "success_rule": 100 * mean([r.get("success_rule_cost", 0) for r in sel]),
                "success_rest": 100 * mean([r.get("success_from_rest", 0) for r in sel]),
                "rest_cm": mean([d for r in done for d in r["unsafe_from_rest_cm"]]),
                "over_limit": sum(r.get("exec_s", 0) > AUTHORS_LIMIT_S for r in sel),
            }
    return table


def report(table, scenes):
    print("\nObject costs from our rule (8 unsafe / 3 other), NOT from GPT-4o: this is not a test of the paper.")
    print("ours | paper Table I or II")
    print(f"{'costs':5} {'planner':13} {'runs':>4} {'paths':>5} {'reach %':>15} {'path cost':>13} "
          f"{'contact s':>13} {'unsafe cm':>13} {'success %':>15}")
    for (mode, algo), t in table.items():
        ref = PAPER[algo] if mode == "rule" else (None,) * 4 + (PAPER_ZERO.get(algo),)
        cells = [f"{ours:6.2f} | {'-' if p is None else format(p, '.2f')}" for ours, p in
                 zip((t["reach"], t["path_cost"], t["contact_s"], t["unsafe_cm"], t["success"]), ref)]
        print(f"{mode:5} {algo:13} {t['runs']:4d} {t['paths']:5d} {cells[0]:>15} {cells[1]:>13} "
              f"{cells[2]:>13} {cells[3]:>13} {cells[4]:>15}")

    print("\nExtra, not in the checks: contacts always scored 8/3 (table 10); displacement from the settled pose")
    for (mode, algo), t in table.items():
        print(f"{mode:5} {algo:13} success 8/3 {t['success_rule']:6.2f} %   displacement {t['rest_cm']:5.2f} cm   "
              f"success 8/3 with it {t['success_rest']:6.2f} %")

    checks = {}
    rule = {a: table.get(("rule", a)) for a in ALGOS}
    if all(rule.values()) and len(scenes) == len(SCENES):
        others = [a for a in ALGOS if a != "a_star"]
        best = rule["a_star"]
        checks["C1 every planner finds a path in at least 15 scenes"] = all(
            t["scenes_with_path"] >= 15 for t in rule.values())
        checks["C2 IMPACT success within 10 points of 73.75 %"] = abs(best["success"] - 73.75) <= 10
        checks["C3 IMPACT has the highest success rate"] = all(
            best["success"] > rule[a]["success"] for a in others)
        checks["C4 IMPACT moves unsafe objects least"] = all(
            best["unsafe_cm"] < rule[a]["unsafe_cm"] for a in others)
        if all(("zero", a) in table for a in PAPER_ZERO):
            checks["C5 costs beat equal costs for RRT, RRT*, A*"] = all(
                rule[a]["success"] > table["zero", a]["success"] for a in PAPER_ZERO)
    if checks:
        print("\nCriteria written before the first run (C2 to C5 depend on the object costs):")
    for text, ok in checks.items():
        print(f"{'met    ' if ok else 'NOT met'}  {text}")
    return checks


def working_parts(rows, table):
    """What does not depend on the origin of the object costs."""
    scenes = {r["scene"] for r in rows}
    need = 15 if scenes == set(SCENES) else 1
    parts = {
        f"cost map built in {len(scenes)} scenes": all(r.get("cost_map", True) for r in rows),
        f"every planner finds a path in at least {need} scene(s)": all(
            t["scenes_with_path"] >= need for t in table.values()),
        "every path is executed and measured": all("path_cost" in r for r in rows if r["path"]),
    }
    print("\nWorking parts:")
    for text, ok in parts.items():
        print(f"{'ok  ' if ok else 'FAIL'}  {text}")
    return all(parts.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenes", nargs="+", default=SCENES)
    parser.add_argument("--algos", nargs="+", default=ALGOS, choices=ALGOS)
    parser.add_argument("--costs", nargs="+", default=["rule", "zero"], choices=["rule", "zero"])
    parser.add_argument("--seeds", type=int, default=1, help="trials per scene and planner")
    parser.add_argument("--first-seed", type=int, default=0)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--limit", type=float, default=600.0,
                        help="wall-clock limit of one execution in seconds (authors: 20)")
    parser.add_argument("--settle", action="store_true", help="only show how objects move without a robot")
    parser.add_argument("--report", nargs="+", help="only summarise these results.json files")
    args = parser.parse_args()

    if args.settle:
        with tempfile.TemporaryDirectory() as folder:
            make_workspace(Path(folder), Path(folder))
            for scene in args.scenes:
                unsafe = json.loads(scene_file(scene).read_text()).get("high_cost_object", [])
                print(scene, "  ".join(f"{name}{'(unsafe)' if name in unsafe else ''} {cm:.1f} cm"
                                       for name, cm in settle(scene)[1].items()))
            os.chdir(REPO)
        return 0
    if args.report:
        rows = [r for f in args.report for r in json.loads(Path(f).read_text())]
    else:
        out_dir = os.environ.get("OUTPUT_DIR") or tempfile.mkdtemp(prefix="impact_out_")
        jobs = [(s, a, m, seed, out_dir, args.limit)
                for seed in range(args.first_seed, args.first_seed + args.seeds)
                for m in args.costs for s in args.scenes for a in args.algos
                if not (m == "zero" and a not in PAPER_ZERO)]
        rows = []
        start = time.time()
        context = multiprocessing.get_context("spawn")
        with context.Pool(args.jobs, maxtasksperchild=1) as pool:
            for row in pool.imap_unordered(run_one, jobs):
                rows.append(row)
                print(f"[{len(rows)}/{len(jobs)} {time.time() - start:6.0f}s] {row['scene']} {row['algo']:12} "
                      f"{row['costs']} seed {row['seed']}: path={row['path']} reach={row['reach']} "
                      f"cost={row.get('path_cost', '-')} success={row['success']} "
                      f"plan={row.get('plan_s', '-')}s exec={row.get('exec_s', '-')}s {row['error']}", flush=True)
        results = Path(out_dir) / f"results_seed{args.first_seed:02d}.json"
        results.write_text(json.dumps(rows, indent=1))
        print(f"results: {results}")

    table = summarise(rows, ALGOS, ["rule", "zero"])
    checks = report(table, sorted({r["scene"] for r in rows}))
    over = sum(t["over_limit"] for t in table.values())
    print(f"executions longer than the authors' {AUTHORS_LIMIT_S} s wall-clock limit on this machine: {over}")
    works = working_parts(rows, table)
    if len(checks) < 5:
        print("The criteria C1 to C5 need all scenes, planners and cost sets.")
    else:
        print(f"Criteria met: {sum(checks.values())} of {len(checks)}")
    strict = os.environ.get("STRICT") == "1"
    passed = works and (not strict or (len(checks) == 5 and all(checks.values())))
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'} "
          f"({'all criteria, STRICT=1' if strict else 'working parts only; not a test of the paper'})")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
