# Autonomous Swarm Drone Pollination System (ASDPS)

**Universiti Malaya · Faculty of Computer Science & Information Technology · Department of Artificial Intelligence**
**Student:** Lujain Alhumaidah · **Supervisor:** Dr. Narsimlu Kemsaram

A Final Year Project implementing an autonomous multi-drone system for precision sunflower pollination. A swarm of simulated quadcopters surveys a field, detects sunflowers with onboard vision, plans a route for each drone, and pollinates the open flowers across a multi-day bloom cycle.

**Stack:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic · YOLOv8 / YOLO26 · Docker (PX4 SITL in the early stages only)

---

## Repository Structure

```
.
├── README.md                  ← this file
├── docs/                      ← setup guide, error-fix notes, report drafts
├── setup/                     ← Stage 1–14 install & fix scripts, Stage 14 nodes + world
├── launch_stage14.sh          ← Stage 14 launcher (3-drone visual-servoing demo)
├── stage15_official/          ← Stage 15: clean multi-day rewrite (4 nodes + launcher + config)
├── stage16_official/Stage16/  ← Stage 16: "no-cheat" perception build + web dashboard
├── stage17_official/          ← Stage 17: up to 6 drones, safety filter, Docker, AI on real video (latest)
├── ros2_ws/                   ← ROS 2 workspace — precision_pollination package
│   └── src/precision_pollination/
├── mission_outputs/           ← logged data from real runs (stage12 / 14 / 15 / 16)
├── fyp_training/              ← early training-phase mission logs
├── Sunflower_stages/          ← bloom-stage image classes (YoungBud → Wilted)
├── real_footage/              ← real sunflower video + YOLO detection stills
├── daas/                      ← dashboard-as-a-service prototype
├── rviz/                      ← RViz configs
└── LICENSE
```

---

## Stage 17 (latest)

Stage 17 extends the Stage 16 "no-cheat" build. Drones still find flowers only with their own camera and distance (ToF) sensor.

**What is new**

- **Swarm size as one setting:** `n_drones` in the config runs two, four or six drones with no code changes.
- **Safety filter:** a control barrier function checks every velocity command and keeps each pair of drones apart.
- **Strip-based routes:** each drone gets its own strip of the field with a similar number of flowers.
- **Folding brush arm:** folds flat for take-off, landing and the flight home.
- **Docker:** full missions run without a Gazebo window, so experiments can be repeated.
- **AI on real video:** detects, tracks and counts sunflowers in a video, checks if they are open, and plans a six-drone mission.

### Results

Nine full eight-day missions in Docker, three random seeds per swarm size, on a 20 × 20 m field with about 95 flowers:

| Drones | Mission time (mean ± SD) | Speed-up | Flowers pollinated (of 95) | Closest pair |
|---|---|---|---|---|
| 2 | 1963 ± 4 s | 1.00× | 95 | 1.17 m |
| 4 | 1554 ± 36 s | 1.26× | 93 | 1.17 m |
| 6 | 1343 ± 27 s | 1.46× | 90–94 | 0.93 m |

Two drones cannot touch if their centres are at least 0.65 m apart. Every run stayed above that limit, and no flower was pollinated twice.

| AI model | Test set | Result |
|---|---|---|
| Flower detector (YOLOv8s-OBB, retrained on aerial frames) | 480 hand-labelled flowers in 4 held-out frames | precision 0.923, recall 0.719, mAP50 0.794 |
| Bloom classifier (YOLO26n) | 786 held-out flower crops | 98.3% accuracy |

### Run it

The scripts expect the Stage 17 files in `~/Desktop/FYP/stage17/`, and Docker needs GPU access through the NVIDIA Container Toolkit.

```bash
mkdir -p ~/Desktop/FYP
cp -r stage17_official ~/Desktop/FYP/stage17
cd ~/Desktop/FYP/stage17

# With the Gazebo window
bash launch_stage16.sh

# Or without a window, in Docker (uses the image stage17:jazzy)
bash docker_launch.sh
docker rm -f stage17_sim      # stop it
```

The live dashboard is at `http://127.0.0.1:5000`. Some files keep the `stage16` name because the simulation uses it internally.

### Main files

| File | Role |
|---|---|
| `stage16_config.yaml` | Swarm size, field, bloom and flight settings |
| `Field_generator.py` | Builds the field, the drones and the folding arm |
| `perception_node.py` | Finds flowers in each drone's camera images |
| `Drone_Controller.py` | Mission steps for one drone, and the safety filter |
| `mission_orchestrator.py` | Merges flower maps, remembers pollinated flowers, plans routes |
| `separation_monitor.py` | Records the closest pair of drones 25 times a second |
| `run_batch.sh`, `run_scaling.sh`, `run_report.py` | Run the experiments and build the results table |
| `video_mission.py` | Real video to six-drone mission plan |
| `yolo_node.py` | Runs the AI models on the simulated drone cameras |

### Limitations

- Drone positions come from the simulator, and wind and flight dynamics are not modelled.
- YOLO labels flowers on the drone cameras, but the measured missions were guided by the colour filter and ToF sensor.
- A flower that opens within 0.40 m of a pollinated one can be missed.
- The detector was tested on one field only.

Model weights and videos are not included in the repository.

---

## Stage 16

Stage 16 is the two-drone build that Stage 17 is based on. Drones rely **only on their own sensors** (camera + ToF) — no ground-truth flower positions are fed to the controllers — with a multi-day bloom cycle, map merge, mTSP-optimised route assignment, and live web dashboard.

```bash
cd stage16_official/Stage16

# 1. Generate the field / world
python3 Field_generator.py

# 2. Launch everything (Gazebo, bridges, nodes, dashboard)
bash launch_stage16.sh stage16_config.yaml

# 3. Watch the live dashboard
#    → http://localhost:5000

# 4. After the run, build the results table for the report
python3 summarize_stage16_run.py
```

Configuration (drone count, bloom days, logging directory, telemetry rate) lives in `stage16_config.yaml`.

### Stage 16 architecture

| Component | File | Role |
|---|---|---|
| Field generator | `Field_generator.py` | Builds the Gazebo world + sunflower field SDF |
| Bloom model | `bloom_world.py` | Advances flower bloom stages across mission days |
| Perception | `perception_node.py` | Per-drone camera → flower/bud cluster detection (publishes JSON observations) |
| Drone controller | `Drone_Controller.py` | Per-drone FSM: survey, ToF height enrichment, pollination approach, return-to-base |
| Orchestrator | `mission_orchestrator.py` | Day cycle, map merge, route assignment, event/telemetry/pollination CSV logging |
| Dashboard | `dashboard/` | Flask + JS live mission view (drone states, map, pollination count) |
| Summarizer | `summarize_stage16_run.py` | Turns a run's CSVs into the per-day results table |

---

## Stage Progression

| Stage | What was built | Where |
|---|---|---|
| 1–4 | System, ROS 2 Jazzy, PX4 SITL + Gazebo Harmonic, YOLOv8 ML stack | `setup/`, `docs/` |
| 5–7 | Dataset download/merge, YOLOv8 fine-tuning on sunflower data, full-stack verification | `setup/`, `fyp_training/` |
| 8–12 | Single-drone pollination FSM → first multi-drone field demo | `setup/`, `mission_outputs/stage12_*` |
| 14 | 3-drone swarm with visual-servoing approach trajectory (approach → lower → encircle → touch), YOLO field view, simulation video | `setup/`, `launch_stage14.sh`, `mission_outputs/stage14/` |
| 15 | Clean rewrite: 4 source files, multi-day bloom cycle, mTSP routing, CSV event stream | `stage15_official/` |
| 16 | "No-cheat" sensing (camera + ToF only), provisional-vs-confirmed map separation, live web dashboard | `stage16_official/Stage16/` |
| 17 | Two to six drones, safety filter, strip routes, folding brush arm, Docker, AI on real video | `stage17_official/` |

Per-stage details: `setup/README_stage14.md` and `stage15_official/README.md`. The Stage 1–7 installation scripts are in `setup/`.

---

## Mission Output Data

Every run logs four files into `mission_outputs/<stage>/` (path set in each stage's config under `logging.log_directory`):

| File | Contents |
|---|---|
| `events_<run>.csv` | `ts, day, drone_id, type, payload_json` — mission_start, survey_done, merge_complete, routes_assigned, pollination_success, day_complete, … |
| `pollination_<run>.csv` | One row per pollinated flower: `run_id, day, drone_id, landmark_id, x, y, pollinated_at` |
| `telemetry_<run>.csv` | 2 Hz per-drone state, x/y/z pose, and battery |
| `mission_<run>.txt` | End-of-run summary (days, drones, landmarks, pollinated total, duration) |

Raw sensor streams (camera frames, ToF scans) are processed in memory and **not** persisted; record them with `ros2 bag record` on `/drone_N/camera/image_raw` and `/drone_N/tof_brush/scan` if needed.

---

## ROS 2 Package

`ros2_ws/src/precision_pollination/` contains the workspace nodes used by the launchers: `offboard_mission_controller.py`, `swarm_drone_controller.py`, `swarm_coordinator.py`, `swarm_monitor.py`, and supporting utilities.

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Vision & Datasets

YOLOv8 is fine-tuned on merged sunflower datasets (Roboflow, Zenodo NAB, Kaggle); bloom-stage reference images are in `Sunflower_stages/` (YoungBud, MatureBud, EarlyBloom, Healthy, Wilted), and detection stills from real footage are in `real_footage/`.

---

## Reference

Visual-servoing approach trajectory based on Hulens et al. (2022), Fig. 10 (approach → lower → encircle → final touch).

## License

See [LICENSE](LICENSE).
