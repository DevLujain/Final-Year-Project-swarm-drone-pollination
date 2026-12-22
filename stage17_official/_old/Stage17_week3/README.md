# Stage 17 week 3 + 4 files

Copy everything into ~/Desktop/FYP/stage17/ (the dashboard folder replaces
dashboard/static/dashboard.js and dashboard/templates/index.html).

## Week 3 (goal for Wed 25 Nov): safe airspace, Docker
| File | What it does |
|---|---|
| Drone_Controller.py | Safety filter (control barrier function) on every velocity command, plus the earlier wait/give-way rules (off in run H) |
| run_batch.sh | Runs A to H. H_safety_filter = 2 layers + safety filter (Rh 0.80 m, Rv 1.60 m). Stall watchdog, honest status |
| compare_seeds.py | Seed 42 vs seed 43 table, rows A to H |
| event_trace.py | Second-by-second trace of each event under 0.65 m |
| violations_report.py | Close approaches by phase, on the mission clock |
| launch_headless.sh | Same nodes and 61 parameters as launch_stage16.sh, no terminal tabs, Gazebo server with off-screen rendering |
| Dockerfile | ROS 2 Jazzy + Gazebo Harmonic image (free). Code is mounted, not copied |
| docker_launch.sh | Starts one mission in the container; works as LAUNCH= for run_batch.sh |
| install_nvidia_toolkit.sh | One-time: lets Docker use the GPU |

## Week 4 (goal for Wed 2 Dec): feature freeze
| File | What it does |
|---|---|
| dashboard/ | Live closest pair (3D) with colour vs 0.65 m / 1.0 m, closest this mission, drones avoiding/waiting |
| run_report.py | All runs from batch_summary.txt into run_table.csv/.md, scaling.csv, two charts |
| run_scaling.sh | N = 2, 4, 6 drones x seeds 43, 44, 45 with run H; restores the config afterwards |

Offline test (real controller code, 6 drones, kinematic): filter off on crossing
routes = collisions (0.00 m); filter on = closest 0.80-0.90 m, all flowers done.
