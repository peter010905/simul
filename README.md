# OSP Final Project — Autonomous Exploration & ArUco Marker Mapping (TurtleBot4 · ROS 2 Jazzy)

Autonomous unknown-environment exploration, ArUco marker detection, close-range verification, and SLAM map registration for **TurtleBot4 Standard (Create 3 + RPLIDAR A1 + OAK-D Pro)** on **ROS 2 Jazzy + Gazebo Harmonic + SLAM Toolbox + Nav2**.

> **Champion Policy (`Mixed v1.5.2.74s · Fast-Sector v17b / v17c`)**
> - **Gazebo Realistic Classroom Benchmark (`v17b`)**: **`32 / 32 (100.0%)` pass** *(24/24 chair-walled + 8/8 open)* · **`0` collisions** (`1,654 m` total) · **`0` timeouts / `0` stalls** · **Avg `284.3 s` (`4m 44s`)** · **Median marker error `3.2 cm`**
> - **Physical TurtleBot4 Validation (`v17c`)**: **3 / 3 markers verified in `4m 30s`** (with `5m 30s` remaining) · `1920×1080 @ 12 fps` MJPEG + native OpenCV ArUco decode · up to **`8.24 m`** long-range detection · **`0` collisions** · **4/4-face independent box completion lock**

---

## Highlights & Visual Results

### Realistic Classroom Digital Twin vs. Physical TurtleBot4 SLAM
To bridge the Sim-to-Real gap, we rebuilt the Gazebo classroom directly from physical TurtleBot4 SLAM scans, modeling 16 desks, randomized/jittered chair walls, and 3 variable-sized movable boxes.

| Physical SLAM Maps (`5 cm/px`) | Realistic Classroom Layout Generator |
| :---: | :---: |
| ![Real TurtleBot4 SLAM Maps](policies/mixed74_fast_sector/assets/real_slam_chairs_comparison.png) | ![Realistic Classroom Digital Twin](policies/mixed74_fast_sector/assets/real_classroom_96chairs_730001.png) |

### Champion `v17b` 32-Seed 50Hz Trajectories (`32 / 32`, `0` Collisions)
Full 32-seed table and all 3 trajectory grids are documented in [docs/v17b_trajectories_32seeds.md](docs/v17b_trajectories_32seeds.md).

![v17b Exact 50Hz Trajectories — Seeds 01 to 12](policies/mixed74_fast_sector/assets/v17b_trajectories_part1.png)

---

## System Architecture (`Mixed v1.5.2.74s · v17b / v17c`)

```mermaid
flowchart TD
    subgraph HW["Hardware & Sensors (TurtleBot4 Standard)"]
        OAKD["OAK-D Pro RGB (720p/1080p MJPEG Compressed)"]
        LIDAR["RPLIDAR A1 (360° LaserScan)"]
        BASE["Create 3 Base (Odom / IMU / Cliff / WheelDrop / Stall)"]
    end

    subgraph PERC["Perception & Mapping"]
        SLAM["SLAM Toolbox (/map OccupancyGrid)"]
        LIVE["LiveObjects + SnagMemory (LiDAR & Cable Mask)"]
        DET["OpenCV ArUco Native Decoder + Physical Size/Height Filter"]
        CONS["3-Frame Consensus + Close-Range Re-anchoring"]
    end

    subgraph PLAN["Exploration Planner (Discrete360GuardPlanner)"]
        SURF["WallCoverageMap + Small-Surface Reinforcement (0.25 m bins)"]
        D360["Stage 1 Open-Area Hub Sweep -> Stage 2 Convex Local Info-Gain + 4-Face Box Lock"]
        APP["MarkerApproach (<= 1.5 m Direct LiDAR Verification)"]
    end

    subgraph CTRL["Navigation & Recovery"]
        NAV2["Nav2 Controller (0.36~0.38 m/s) + Sector Scan Rotation (0.45~0.55 rad/s)"]
        REC["Acyclic Recovery DAG + Cable Straight BackUp (0.28 m) + Lift Pause/Resume"]
    end

    LIDAR --> SLAM
    LIDAR --> LIVE
    SLAM --> SURF
    LIVE --> SURF
    SURF --> D360
    OAKD --> DET
    LIDAR --> DET
    DET --> CONS
    CONS --> APP
    D360 --> NAV2
    APP --> NAV2
    BASE --> REC
    REC --> LIVE
    REC --> NAV2
    NAV2 --> BASE
```

---

## Key Engineering Improvements

| Area | Problem Encountered | Final Solution (`v17b` / `v17c`) |
|---|---|---|
| **Exploration Policy** | Frontier ping-ponging, repeated full 360° spins on already-seen walls, and skipping the 4th backside of standalone boxes | Two-stage **Fast-Sector Planner** (Stage 1 `4.2 m` hub sweep → Stage 2 convex travel cost `d/0.34·(1 + d/L)` + unseen-sector-only rotation) + **Union-Find (`0.38 m`) 4-face box completion lock** |
| **Optical-Planning Consistency** | Passing a marker obliquely or quickly caused the planner to mark the surface as "observed" without actually decoding the ID | Strict **Plan ⊂ Observe** alignment (`45°` plan vs. `47°` observe, `need_hits >= 2` frames, `|ω| <= 0.50~0.65 rad/s`) + on-demand planar-only `fallback` |
| **Perception (DL vs. OpenCV)** | YOLO11n, YOLOE, CNN, DeepArUco, and DeepTag suffered from real-world false positives (locker keypads, window reflections, chair wheels) and oblique/small-marker misses | **MJPEG compressed high-res RGB (`720p/1080p`)** + **native OpenCV `DICT_ARUCO_ORIGINAL` decode** (`>= 12 px`) + 3-frame consensus + physical size (`0.055~0.35 m`) & height filter + `1.5 m` close-range LiDAR re-anchoring |
| **Camera Bandwidth & Speed** | Raw high-res RGB exceeded Wi-Fi/USB bandwidth (`100~148 Mbps`), and `360×360` preview fallback degraded detection; fast rotation caused motion blur | Switched to **MJPEG Q80–85 compressed topics** + `3.0 s` `camera_info` publisher wait patch (`robot_session_720p_fix.patch`) + split transit speed (`0.36~0.38 m/s`) vs. scan yaw speed (`0.45~0.55 rad/s`) |
| **Stability & Recovery** | NavFn planner deadlocks near chair/desk legs, recovery goals targeting unmapped glass walls, payload LiDAR occlusion, and floor power-cable snags | **SmacPlanner2D / `min_points=6`**, `connected_nav_near_start`, **acyclic recovery DAG** (ClearCostmap → LiDAR-checked BackUp → Spin → 60 s goal cooldown), **`0.28 m` straight cable-snag BackUp + `SnagMemory` (`180 s`)**, and `25 s` human-lift pause/resume |

---

## Benchmark Summary

| Suite / Version | Environment | Pass Rate | Avg Time | Avg Path | Collisions | Median Max Error | Reference |
|---|---|---:|---:|---:|---:|---:|---|
| **`v17b` (Clean 32)** | Gazebo realistic classroom (`24` chair-walled + `8` open) | **`32 / 32 (100%)`** | `284.3 s` | `51.7 m` | `0` | `3.2 cm` | [summary_v17b_clean32.json](policies/mixed74_fast_sector/benchmarks/summary_v17b_clean32.json) |
| **`v16d` (Realistic 20)** | Gazebo realistic classroom (`20` seeds) | `20 / 20 (100%)` | — | — | `0` | — | [summary_v16d_realistic20.json](policies/mixed74_fast_sector/benchmarks/summary_v16d_realistic20.json) |
| **`v14` (20 Seeds)** | Gazebo realistic classroom (`20` seeds) | `19 / 20 (95%)` | — | — | — | — | [summary_v14_20seeds.json](policies/mixed74_fast_sector/benchmarks/summary_v14_20seeds.json) |
| **`v17c` (Physical Demo)** | Real classroom (3 box-mounted markers) | **`3 / 3 (100%)`** | `270.0 s` (`4m 30s`) | — | `0` | Verified `< 2 m` | [docs/v17c_policy_report.md](docs/v17c_policy_report.md) |

---

## Repository Structure

```text
simul/
├── README.md                              # Project overview & quickstart (this file)
├── docs/
│   ├── v17c_policy_report.md              # Full technical report for Mixed v1.5.2.74s (v17c)
│   ├── v17b_trajectories_32seeds.md       # 32-seed 50Hz trajectory gallery & metrics table
│   ├── REAL_ROBOT_SETUP_GUIDE.md          # Physical TurtleBot4 network, OAK-D & Nav2 setup guide
│   └── DEVLOG_ARCHIVE.md                  # Full chronological development & experiment log archive
├── policies/
│   └── mixed74_fast_sector/               # Final champion policy package (v10 -> v17b / v17c)
│       ├── README.md                      # Package quick reference
│       ├── policy/                        # discrete360.py, guard_*.py, landmark_reacquisition.py, apply_fast_sector.py, unit tests
│       ├── config/                        # Nav2 hardware profile, OAK-D 720p MJPEG YAML, robot_session patch
│       ├── benchmarks/                    # JSON summaries & v17b_32seeds.csv
│       ├── tools/                         # Realistic 96-chair world generator, 32-seed runner, plotter, live/sim dashboards
│       └── assets/                        # 50Hz trajectory plots & realistic classroom visuals
├── src/                                   # Core ROS 2 Jazzy package (osp_mission)
├── dashboard/                             # Web robot control & telemetry board
├── scripts/                               # Robot session, simulation, and log utilities
├── policy_candidates/                     # Historical policy iterations (Flow v3/v4, Mixed .67~.74)
├── policy_releases/                       # Packaged policy releases
├── experiments/                           # Targeted Gazebo & real-robot diagnostic experiments
├── scenarios*/                            # 2D & Gazebo training/validation/challenge scenario suites
├── training_robust/                       # Early 2D CEM policy training & evaluation
├── turtlebot4_payload_sim/                # Payload mass/inertia & LiDAR occlusion replication suite
├── TRAINING.md                            # 2D policy training methodology
└── VALIDATION.md                          # Baseline ROS 2 / Gazebo bringup validation notes
```

---

## Quickstart

### 1. Run Fast-Sector Policy Unit Tests
```bash
PYTHONPATH="policies/mixed74_fast_sector/policy:$PYTHONPATH" \
  python3 -m unittest -v policies/mixed74_fast_sector/policy/test_fast_sector.py
```

### 2. Apply Champion Policy (`v17b`) to an `osp_mission` Workspace
```bash
python3 policies/mixed74_fast_sector/policy/apply_fast_sector.py \
  --in-place /path/to/your_ros2_ws

source /opt/ros/jazzy/setup.bash
cd /path/to/your_ros2_ws
colcon build --packages-select osp_mission
```

### 3. Physical TurtleBot4 Setup & Deployment
See [docs/REAL_ROBOT_SETUP_GUIDE.md](docs/REAL_ROBOT_SETUP_GUIDE.md) for complete networking (`ROS_DOMAIN_ID`), OAK-D MJPEG camera YAML (`policies/mixed74_fast_sector/config/oakd_720p_mjpeg.yaml`), `robot_session_720p_fix.patch`, and Web Dashboard launch commands.

---

## Limitations & Future Work

- **Long-Tail Final Marker Search**: Even with `32/32` completion, completion time ranges from `67.6 s` (`730036`) to `472.0 s` (`730056`), and in the physical demo `189 s` (`70%` of total time) was spent finding the final marker.
- **`v17c` Full-Suite Re-benchmarking**: `v17c`'s 4-face Union-Find box lock was validated on two saved physical SLAM maps and the final live demo, but has not yet been re-run across the full 32-seed Gazebo suite.
- **Sim-to-Real Recovery Validation**: Because `v17b` had `0` collisions and `0` backups across 32 simulated seeds, real-world failure modes (floor power-cable snags, narrow rear clearance blocking BackUp, and post-snag SLAM pose drift) still require targeted physical stress testing and richer live telemetry logging.

---

## Documentation & Historical Archive

- **Final Technical Report (`v17c`)**: [docs/v17c_policy_report.md](docs/v17c_policy_report.md)
- **32-Seed Trajectory Report (`v17b`)**: [docs/v17b_trajectories_32seeds.md](docs/v17b_trajectories_32seeds.md)
- **Physical Robot Setup Guide**: [docs/REAL_ROBOT_SETUP_GUIDE.md](docs/REAL_ROBOT_SETUP_GUIDE.md)
- **Full Chronological Development Log Archive**: [docs/DEVLOG_ARCHIVE.md](docs/DEVLOG_ARCHIVE.md)

<details>
<summary>Automated Robot-Transfer Progress Snapshot (maintained by background publisher)</summary>

<!-- ROBOT_TRANSFER_PROGRESS:START -->

실물 대응 후보 `official_frontier_comparison_v1`: 상태 `completed`, 세대 0, 단계 `development`.
독립 입력 검사를 통과한 native 개발 회차 6개 중 엄격한 완주 0개; 인프라 실패 0개 별도.
형태·잡음·후보/기준별 결과는 [진행 기록](repository_snapshot/robot_transfer_progress.json)에 분리합니다. 출발 진단·전체 과제·계수 학습은 각각의 scope/phase를 확인해야 하며 실물 검증·production 승격 결과가 아닙니다.
관측 UTC: 2026-12-15T12:00:32.238951+00:00. 로컬 게시 작업은 요약·완성 영상만 갱신하며 자동 코드 수정/리뷰를 수행하지 않습니다.

<!-- ROBOT_TRANSFER_PROGRESS:END -->

</details>
