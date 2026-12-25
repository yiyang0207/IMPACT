---
venue: ICRA
year: 2026
repo: yiyang0207__IMPACT
url: https://github.com/yiyang0207/IMPACT
commit: 84c54cc
paper: "IMPACT: Intelligent Motion Planning with Acceptable Contact Trajectories via Vision-Language Models"
languages: Python
ros: none
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/demo/benchmark.py
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: "bundled (20 PyBullet scenes and object meshes); the GPT-4o answers are not included, so object costs come from a fixed rule"
demo: "plans and executes the 20 scenes with the four released planners, with substitute object costs (8 for the objects the authors mark as unsafe, 3 for the others) and with all costs 0, and compares with Tables I and II"
run_command: "docker build -t impact:demo . && docker run --rm impact:demo"
result: partial
result_detail: "GPT-4o not called; substitute costs. 280 runs (20 scenes, 2 seeds): IMPACT reaches the target in 60 % and succeeds in 40 % (paper 78 % and 73.75 %), A* without direction 40 % (57.5 %), RRT and RRT* 15 % (57.25 %, 50.75 %); with all costs 0: A* 85 % (65 %), RRT 47.5 % (44.5 %). Pre-written criterion FAIL (4 of 5 checks). In the released code the push action is never generated (0 in 20 scenes) and RRT* never rewires"
fixes: "plotly missing from requirements.txt; versions pinned; GPT-4o call replaced by a rule; run without a window; 20 s wall-clock limit of the evaluation raised; A* with all costs 0 crashes (push analysis skipped there)"
image_size: 1.46 GB
build_minutes: 3
work_minutes: 161
date: "2026-12-23"
---

## Summary

Partial. The released planners and the PyBullet evaluation run on the 20 released scenes. The vision-language
part was not run: the paper asks GPT-4o for one cost per object, the repository does not record the answers
(every `cost` in `assets/scenes/*/scene.json` is -1), and no paid service was used. **The numbers below come from
costs assigned by our fixed rule; they are not the results of the method.**

With these costs the paper's numbers are not reached and the criterion written before the first run gives `FAIL`.
Three properties of the released code, which do not depend on GPT-4o, matter for anyone who runs it:

1. the Push action, one of the three primitives of the planner in the paper, is never generated (contacts with
   low-cost objects still happen, through Move, and use the directional costs);
2. RRT* gives the same path as RRT, because its node costs stay at 0;
3. the evaluation stops after 20 s of wall-clock time, so the metrics depend on the speed of the computer.

## Repository

14 Python files. `impact_planning.py` renders three camera views, asks GPT-4o for the costs, builds a 100x100x100
cost map and runs one planner: `a_star` (IMPACT), `a_star_plain` (without direction), `rrt` or `rrt_star`.
`execute_path.py` executes the path with a simulated Franka Panda, writes the metrics and records a video.
Not in the repository: the GPT-4o answers, the collision-free baselines, LAPP, the script that computes the tables,
the user study data and the real-robot part.

## Steps

1. Read the paper and the code. Checked the scenes: costs are -1 in all 20. They do have `high_cost_object`, the
   authors' own annotation of the unsafe objects (empty in scene02).
2. Wrote the criterion before any run:
   - substitute costs: 8 for the objects in `high_cost_object`, 3 for the others. These are the example values of
     the paper (wine glass 8, toy bear 3). The code itself then sets target -1 and table 10;
   - success of a run as in Sec. V-D: target reached, path cost < 10, contact < 100 s, unsafe objects moved < 10 cm.
     No path counts as a failure;
   - C1: each planner finds a path in at least 15 scenes;
   - C2: IMPACT success within 10 points of 73.75 %;
   - C3: IMPACT has the highest success rate of the four planners;
   - C4: IMPACT has the smallest displacement of the unsafe objects;
   - C5: for RRT, RRT* and A*, success is higher with the costs than with all costs 0 (Table II).
3. Built the image. `requirements.txt` has no versions and lacks `plotly`, which `simulation/cost_map.py` imports.
4. Smoke test on scenes 01 and 12. It led to three clarifications, noted before the full runs; C1-C5 did not change:
   - with all costs 0 the released A* stops with `ValueError: No objects found to analyze`. The demo skips the push
     analysis in that case only; counting it as 0 % would have made C5 trivially true;
   - with all costs 0 the code also counts contacts as 0. C5 uses that literal scoring; the same runs scored with
     8/3 are reported as extra;
   - in scene12 the unsafe object (stacked bowls) moves 13.2 cm by falling, without any robot, so no run can succeed
     there. An extra score measures displacement from the settled pose.
5. A first full run was stopped after 14 of 140 trials, because it would have come close to one hour. The cost map,
   which depends only on the scene and the costs, is now built once with the authors' class and kept.
6. Full runs: 20 scenes, seeds 0 and 1, 4 planners with the rule and 3 with costs 0: 280 trials. A third seed was
   planned and dropped for time. The paper reports 3200 trials for 8 methods.
7. Diagnostics: objects without a robot, count of push actions, and the authors' `execute_path.py` unmodified.

What is whose: rendering, cost map, planners, inverse kinematics, execution and metrics are the authors' code.
Ours: the cost rule, the loop over scenes and seeds, the success rate and averages, the headless switches, the higher
time limit and the bypass for A* with costs 0. The second execution in `execute_path.py`, which only records the
video, is skipped in the loop.

## Result

Both seeds together (`benchmark.py --report` on the four result files):

```
Substitute costs (8 unsafe / 3 other), NOT GPT-4o. ours | paper Table I or II
costs planner       runs paths         reach %     path cost     contact s     unsafe cm       success %
rule  rrt             40    38   45.00 | 62.91   8.29 | 9.04   5.17 | 1.22   9.84 | 7.84   15.00 | 57.25
rule  rrt_star        40    38   45.00 | 59.50   8.29 | 9.11   5.17 | 1.26   9.84 | 7.80   15.00 | 50.75
rule  a_star_plain    40    40   50.00 | 58.25   6.20 | 6.71  25.26 | 5.93   3.94 | 3.82   40.00 | 57.50
rule  a_star          40    40   60.00 | 78.00   5.65 | 5.93  22.52 | 4.18   4.77 | 2.51   40.00 | 73.75
zero  rrt             40    40       65.00 | -      0.25 | -      4.42 | -      6.07 | -   47.50 | 44.50
zero  rrt_star        40    40       65.00 | -      0.25 | -      4.42 | -      6.07 | -   47.50 | 42.50
zero  a_star          40    40      100.00 | -      0.00 | -     12.97 | -      3.92 | -   85.00 | 65.00

ok    C1 every planner finds a path in at least 15 scenes
FAIL  C2 IMPACT success within 10 points of 73.75 %
FAIL  C3 IMPACT has the highest success rate
FAIL  C4 IMPACT moves unsafe objects least
FAIL  C5 costs beat equal costs for RRT, RRT*, A*
[demo] RESULT: FAIL (planning part only, substitute costs)
```

- Path cost, contact and displacement are averages over the runs with a path; displacement is per unsafe object.
- C3 fails because IMPACT and A* without direction tie at 40 %. IMPACT reaches the target more often (60 against 50 %).
- Successes per seed (of 20): RRT 3 and 3, A* without direction 8 and 8, IMPACT 8 and 8; with costs 0: RRT 9 and
  10, A* 17 and 17.

### How much depends on the substitute costs

The contacts are known, so the runs can be scored in other ways. This was done after the runs and is not in the checks:

| Success rate, % | RRT | RRT* | A* w/o direction | IMPACT | RRT, costs 0 | A*, costs 0 |
|---|---|---|---|---|---|---|
| As in the criterion | 15 | 15 | 40 | 40 | 47.5 | 85 |
| Path cost ignored | 30 | 30 | 50 | 50 | 47.5 | 85 |
| Contacts always scored 8/3 | 15 | 15 | 40 | 40 | 20 | 55 |
| Also displacement from the settled pose | 17.5 | 17.5 | 40 | 45 | 22.5 | 60 |

So for these paths no other scoring of the contacts brings IMPACT above 50 %; 16 of its 40 runs do not reach the target.
Costs from GPT-4o would also change the paths, and how much was not tested.

### Findings in the released code

1. **No push actions.** `ObjectState` stores `'displaced_center': None` (`planning/a_star_utils.py:195`), and
   `planning/a_star.py:231` reads it with `obj_info.get('displaced_center', obj_info['center'])`. The key exists, so
   the result is `None` and the candidate is skipped. No cost given by a model changes this.
   Counted: 0 push actions generated in the 20 scenes, and 0 pushes in all 80 A* plans of the benchmark. The same
   line is in `a_star_no_dir.py:197`.
   - A second problem follows: `a_star.py:227` uses the cost of the cell as the object number.
   - With the first problem corrected in a copy, pushes are generated in 3 of 6 scenes tried; with both, in 6 of 6
     (195 to 2202 per search). The chosen plans have the same length and cost as before, without pushes, in these 6
     scenes (01, 02, 04, 08, 12, 13). The other scenes were not tried.
   - The directional analysis still changes the map that IMPACT uses, so IMPACT and A* without direction do differ.
   - Were the paper's results made with another version of the code? Not known; the repository has one commit.
2. **RRT* equals RRT.** A new node takes the cost of its parent, which is 0 at the root, and the rewiring test needs
   `near_node.cost + distance < new_node.cost`, which is never true. With the same seed the paths are identical in 78
   of 79 pairs.
3. **Wall-clock limit.** `simulation/evaluation.py` ends an execution after `MAX_DURATION = 20` seconds of real time.
   Here 91 of 280 executions took longer (all A*). Example, scene07 with IMPACT
   and the same path: with the limit raised, target reached after 45.9 s of simulated time, 22.9 s of contact; with
   the authors' script unmodified, stopped after 25.3 s, target not reached, 2.5 s of contact. Could this also explain
   the shorter contact times in Table I (4.18 s against 22.5 s)? Not confirmed.
4. **Objects move without a robot** (10 s of simulation): unsafe objects 13.2 cm in scene12, 9.8 cm in scene06
   and 5.2 cm in scene05; the limit for success is 10 cm.

### The authors' scripts without changes

- `impact_planning.py` stops at the GPT-4o call without a key (`OpenAIError: The api_key client option must be set`).
- `execute_path.py`, given a path from our runs, works under Xvfb and writes metrics and the MP4 video (scene07).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/yiyang0207__IMPACT.git
cd yiyang0207__IMPACT
docker build -t impact:demo .
docker run --rm impact:demo      # 20 scenes, 1 seed: about 1 hour with 2 CPUs
# a few minutes: two scenes
docker run --rm impact:demo python docker/demo/benchmark.py --scenes scene01 scene08
# second seed, keeping paths, metrics and figures (<output> must be writable for you)
docker run --rm --user "$(id -u):$(id -g)" -v <output>:/out -e OUTPUT_DIR=/out impact:demo \
  python docker/demo/benchmark.py --first-seed 1
# objects without a robot
docker run --rm impact:demo python docker/demo/benchmark.py --settle
```

The first version of the demo ended with `[demo] RESULT: FAIL` and exit code 1 (see above). It now prints every
criterion with the same limits (version of this folder), and the exit code covers only the working parts (cost maps, paths, execution);
`-e STRICT=1` asks for all criteria. No GPU is needed.

## Limitations / notes

- The vision-language part, the claim that model-assigned costs help, was not tested. The substitute rule uses the
  authors' annotation of unsafe objects, which the method itself does not see.
- Not run: collision-free baselines (not released as an option), LAPP, the user study, the real robot.
- 2 seeds instead of the paper's 20 trials per scene and method (3200 / 8 / 20).
- How the paper averages the metrics, and how it scores contacts in the ablation with costs 0, is not stated.
- Times were measured with 2 CPUs, with two trials at the same time.
- After the full runs the demo stores the cost maps in another format; scenes 01 and 08 were run again with it and the
  14 trials gave the same result. Later it was changed to print the checks only when all scenes are run; the report of
  the full runs above was printed again with that version, without changes.

## Reviewer note (2026-12-24)

The image was built again from the branch and run on a second computer (2 CPUs): the two-scene version (1.5 minutes)
and the 20 scenes with seed 0 (21 minutes). Successes of 20, first computer | second computer, same seed:

| Costs | RRT | RRT* | A* w/o direction | IMPACT |
|---|---|---|---|---|
| rule | 3 \| 3 | 3 \| 3 | 8 \| 6 | 8 \| 8 |
| zero | 9 \| 11 | - \| 11 | - | 17 \| 17 |

- So the same seed does not give exactly the same result on two computers. On the second one C1 and C3 are met, and
  C2, C4 and C5 are not. These rates use our cost rule and are **not a test of the paper**.
- The demo prints each criterion with unchanged limits. Its exit code now covers the working parts only (cost maps,
  paths, executions); `STRICT=1` asks for all criteria. The first version ended with `FAIL`.
- **Push actions.** The key `displaced_center` is only filled by `apply_displacement` (after a push) and by `copy`
  (from earlier pushes), so the first push can never start: 0 generated in 20 scenes, with `a_star` and `a_star_plain`.
  No convention was found under which cost and object number coincide, except by chance or if the map held object
  numbers. The fix was now tried in all 20 scenes: without the `None` entry pushes are generated in 10 scenes, and with
  the object number taken from the mask in 19 (scene05 has no low-cost object). In 17 scenes the chosen path has the
  same length and cost as before, without pushes; in scenes 06, 14 and 20 the search did not finish in 10 minutes.
  Contacts with low-cost objects still happen through Move, which uses the directional costs.
- **RRT\*.** Same path as RRT in all 97 cases with a path, of 100 (20 scenes, 5 seeds, planning only). `rrt_star.py` lacks the line of
  `rrt.py` that updates the cost of a new node. With it, all 97 paths found are shorter (mean 0.52 m, before 0.89 m);
  the mean score used to select the best path does not change (0.24; better in 34, worse in 61). Execution not tried.
- **20 s limit.** It is wall-clock time. On the second computer only 5 of 138 executions took longer (3 of IMPACT, 2 of
  A* w/o direction), so on a fast computer it matters little. IMPACT in scene07 needs 46 s of simulated time: 9 s of
  real time without a window, 22 s with a window and software rendering, where the limit stops it before the target.
  Whether this explains the contact times of Table I is speculation.
- **Objects without a robot.** Same values as before (13.2, 9.8 and 5.2 cm). The authors' code has no settling phase.
