# MAEG5735: two-UAV inspection in EGO-Swarm

This simulation-only demo assigns six fixed inspection points to two UAVs. The course code chooses the owner and order of each point. The unmodified EGO-Swarm planner generates and replans the trajectories, and its original `poscmd_2_odom` simulator provides the sampled positions. No hardware, firmware, external data, or networking beyond a private local ROS master is used.

## Reproduce

From the WSL repository root on `5735_course_project`, use ROS Noetic and the same baseline Catkin build. If this checkout has not been built, source `/opt/ros/noetic/setup.bash` and run the baseline `catkin_make` first. The course code uses Python 3.8+, the standard library, and the ROS messages already built by the baseline; it does not need new ROS packages. Run from WSLg to use `--rviz`, or drop that flag for headless runs.

```bash
cd /home/ego/workspaces/ego-planner-swarm
source devel/setup.bash
export PYTHONDONTWRITEBYTECODE=1
work=$(mktemp -d "$HOME/maeg5735-run.XXXXXX")
python3 -m unittest discover -s course5735 -v
python3 course5735/run.py --algorithm smoke --out "$work/smoke"
python3 course5735/run.py --algorithm greedy --out "$work/greedy" --rviz --linger 14
python3 course5735/run.py --algorithm pso --seed 42 --out "$work/pso" --rviz --linger 14
python3 course5735/report.py "$work/greedy" "$work/pso" > "$work/comparison.json"
python3 course5735/report.py course5735/evidence/greedy course5735/evidence/pso
```

`--out` must be a fresh directory. `--allocate-only` writes the scene snapshot and allocation without importing ROS. `run.py` produces a launch from the allocator output without manual waypoint entry. It reuses `advanced_param.xml`, `simulator.xml` and the native trajectory server. The course launch overrides `fsm/realworld_experiment` only to gate automatic start behind `/traj_start_trigger`; the upstream FSM checks that flag only when initializing `have_trigger_`. The nodes launched are simulated. Startup is on a loopback-only ROS master; the runner shuts down its own processes afterwards. RViz uses cyan and orange for the two UAVs, thin straight assignment lines, and odometry trails. The `P# | UAV n.rank` labels show ownership and order.

## Method and measures

- **Greedy:** add the shortest available tail-to-point pair; reserve the final point if one UAV is still empty. Drone ID and point ID break ties.
- **PSO:** sort six continuous keys, then use a seventh key to split the permutation at positions 1 through 5. The optimizer keeps a personal and a global best, using inertia 0.72, cognitive and social weights 1.49, and a velocity limit of 0.25. It uses 36 particles and 90 iterations. The lexicographic objective is `(longest estimated route, estimated total distance)`. Estimated routes connect each start and its assigned points in 3D; they do not include a return leg or obstacle detours.
- **Execution:** both nodes wait for the same stamped trigger. The original swarm FSM lets UAV 1 wait for UAV 0's first swarm trajectory. The log records the first B-spline start for each, so their launch offset and overlapping mission intervals can be checked; identical trajectory start times are not assumed.
- **Completion:** after the trigger, only the next unconfirmed point on each UAV's route is eligible. It counts on the first valid `world` odometry sample within 1.10 m, allowing 0.10 m over the planner's 1.0 m intermediate switching threshold. The timeout is 60 seconds. The makespan ends at the latest final arrival. Flight distance is the sum of successive 3D odometry increments, from the last stationary sample at the trigger to that UAV's final confirmation. Since counting stops at the radius rather than at the center, actual and estimated distance can differ even without a detour.

## Recorded comparison

| Method | UAV 0 / UAV 1 | Arrivals | Makespan | Estimated longest / total | Odom total |
|---|---|---:|---:|---:|---:|
| Greedy | P1 P2 P3 P6 P4 / P5 | 6/6 | 15.43 s | 20.66 / 24.66 m | 22.22 m |
| PSO, seed 42 | P1 P2 P3 P6 / P5 P4 | 6/6 | 12.56 s | 16.89 / 33.74 m | 31.56 m |

These are the two recorded RViz runs. Actual distance by UAV: greedy 19.23 / 2.99 m; PSO 15.56 / 15.99 m. First B-spline starts were within 12 ms of the same trigger in both runs. PSO finished about 2.87 s sooner in this pair, but the team flew about 9.34 m farther. This is a trade-off from a single scenario, not a general ranking or a collision-safety claim. The native planner reported its swarm refinement setting as disabled, and RViz logged a missing mesh material; neither is used as evidence of arrival. The earlier fixed-sequence smoke run is separately archived. Invalid runs or timeouts return nonzero and are not combined into a completed comparison.

`evidence/` keeps raw compressed odometry, the scenario and allocations, JSON results, generated launch, ROS launch logs, and the comparison. The comparison includes all 91 best-so-far values for each offline seed. Seeds 7, 19, 42 and 73 reached 16.89 m longest estimated distance; seed 101 reached 17.38 m. Seed 42 was fixed before the comparison, not picked from simulated timings. `report.py` independently recomputes the odometry events and distances and verifies both results against their allocations.

## Attribution and baseline

- ZJU FAST Lab: [EGO-Planner-Swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm). Native planning, avoidance, visualization and simulator remain upstream code; refer to the repository's `LICENSE` before redistributing.
- Kennedy and Eberhart (1995), *Particle Swarm Optimization*, DOI `10.1109/ICNN.1995.488968`.
- Alan Lam, *Applied Computational Intelligence in Automation Engineering Applications* (course PDF), sec. 10.4 and 11.2–11.3. The course coordination example in sec. 11.3 uses ACO; this project uses PSO for allocation.

```bash
git diff --name-status course-pso-baseline-2026-12-04 HEAD
git status --short
```

All course changes are under `course5735/`. The baseline tag stays at `6b4e376725b1adfcc3d4bc4ef8900d8c134dd0ac`. Existing untracked `.save` files are not course artifacts and are not included. To return to the old workflow, preserve the course work and switch to `codex/wsl-noetic-setup`; Git does not restore Catkin build artifacts outside its tracked files.
