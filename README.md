# OSP Final Project — Autonomous Exploration & ArUco Marker Mapping (TurtleBot4 · ROS 2 Jazzy)

Autonomous unknown-environment exploration, ArUco marker detection, close-range verification, and SLAM map registration for **TurtleBot4 Standard (Create 3 + RPLIDAR A1 + OAK-D Pro)** on **ROS 2 Jazzy + Gazebo Harmonic + SLAM Toolbox + Nav2**.

> 🏆 **1st place — final physical competition (2026-12-15)**: TurtleBot4 found and confirmed all **3 / 3 ArUco markers in `4m 36s`** (ID 2 `0:46` → ID 3 `1:27` → ID 1 `4:36`) · `47.2 m` driven · mean `0.16 m/s`
>
> https://github.com/user-attachments/assets/e5f3722f-8517-42fd-967d-3f69c40a2150
>
> *Final run, 4× timelapse. Left: onboard camera (bystander faces pixelated) · Right: live SLAM map with trajectory and confirmed markers. [Download MP4](https://github.com/peter010905/simul/releases/download/final-run-video-2026-12-15/final_run_2026-12-15_timelapse_4x_faceblur.mp4)*

> **Champion Policy (`Mixed v1.5.2.74s · Fast-Sector v17b / v17c`)**
> - **Gazebo Realistic Classroom Benchmark (`v17b`)**: **`32 / 32 (100.0%)` pass** *(24/24 chair-walled + 8/8 open)* · **`0` collisions** (`1,654 m` total) · **`0` timeouts / `0` stalls** · **Avg `284.3 s` (`4m 44s`)** · **Median marker error `3.2 cm`**
> - **Physical TurtleBot4 Validation (`v17c`)**: **3 / 3 markers verified in `4m 36s`** (with `5m 24s` remaining) · `1920×1080 @ 12 fps` MJPEG + native OpenCV ArUco decode · up to **`8.24 m`** long-range detection · **`0` collisions** · **4/4-face independent box completion lock**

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
| **`v17c` (Physical Demo)** | Real classroom (3 box-mounted markers) | **`3 / 3 (100%)`** | `275.9 s` (`4m 36s`) | — | `0` | Verified `< 2 m` | [docs/v17c_policy_report.md](docs/v17c_policy_report.md) |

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
관측 UTC: 2026-12-18T16:00:33.024526+00:00. 로컬 게시 작업은 요약·완성 영상만 갱신하며 자동 코드 수정/리뷰를 수행하지 않습니다.

<!-- ROBOT_TRANSFER_PROGRESS:END -->

</details>

<!-- SIMULATION_VIDEO_INDEX:START -->

## 저장된 Gazebo 영상

[GitHub Release에서 다운로드](https://github.com/peter010905/simul/releases/tag/simulation-videos-2026-11) · 검증된 영상 342개

아래 성공 여부는 당시 평가 결과이며, 현재 기준의 독립 완주율을 뜻하지 않습니다. 환경 오류로 종료한 영상은 정책 학습 표본에서 제외합니다.

<details><summary>전체 영상과 평가 결과 펼치기</summary>

| 영상 | 당시 평가 | 실제 1.5m 접근 | 시간(시뮬레이션 초) |
|---|---|---|---:|
| [fix_v10_escape_regression3__9802005.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v10_escape_regression3__9802005.mp4) | 성공 | 확인 | 335.45 |
| [fix_v10_escape_regression3__9802009.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v10_escape_regression3__9802009.mp4) | 성공 | 확인 | 345.245 |
| [fix_v10_escape_regression3__9802018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v10_escape_regression3__9802018.mp4) | 실패 | 확인 | 600.477 |
| [fix_v11_completion_regression1__9802000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v11_completion_regression1__9802000.mp4) | 성공 | 확인 | 182.5 |
| [fix_v12_identity_regression1__9802012.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v12_identity_regression1__9802012.mp4) | 성공 | 확인 | 55.195 |
| [fix_v13_observation_regression6__9801004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v13_observation_regression6__9801004.mp4) | 성공 | 확인 | 555.6 |
| [fix_v13_observation_regression6__9802001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v13_observation_regression6__9802001.mp4) | 성공 | 확인 | 210.411 |
| [fix_v13_observation_regression6__9802011.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v13_observation_regression6__9802011.mp4) | 성공 | 확인 | 218.153 |
| [fix_v13_observation_regression6__9802014.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v13_observation_regression6__9802014.mp4) | 실패 | 미달 | 600.416 |
| [fix_v13_observation_regression6__9802015.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v13_observation_regression6__9802015.mp4) | 실패 | 미달 | 600.269 |
| [fix_v13_observation_regression6__9802017.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fix_v13_observation_regression6__9802017.mp4) | 실패 | 미달 | 600.411 |
| [approach_rpp_v8_screen3__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/approach_rpp_v8_screen3__8600007.mp4) | 성공 | 확인 | 386.903 |
| [approach_rpp_v8_screen3__8600133.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/approach_rpp_v8_screen3__8600133.mp4) | 실패 | 확인 | 600.0 |
| [approach_rpp_v8_screen3__8600139.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/approach_rpp_v8_screen3__8600139.mp4) | 실패 | 확인 | 600.3 |
| [approach_v8_screen3__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/approach_v8_screen3__8600007.mp4) | 성공 | 확인 | 512.519 |
| [approach_v9_io_remaining2__8600133.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/approach_v9_io_remaining2__8600133.mp4) | 실패 | 확인 | 600.467 |
| [approach_v9_io_remaining2__8600139.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/approach_v9_io_remaining2__8600139.mp4) | 성공 | 확인 | 524.0 |
| [bounded_gain_fresh_probe_v1__case_0__1160000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/bounded_gain_fresh_probe_v1__case_0__1160000404.mp4) | 성공 | 확인 | 197.4 |
| [concave_challenge_v3__00000_train_g0_0__1192700000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00000_train_g0_0__1192700000.mp4) | 성공 | 확인 | 273.5 |
| [concave_challenge_v3__00001_train_g0_0__1192700101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00001_train_g0_0__1192700101.mp4) | 성공 | 확인 | 249.629 |
| [concave_challenge_v3__00002_train_g0_0__1192700202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00002_train_g0_0__1192700202.mp4) | 실패 | 미달 | 600.043 |
| [concave_challenge_v3__00003_train_g0_1__1192700303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00003_train_g0_1__1192700303.mp4) | 실패 | 확인 | 600.066 |
| [concave_challenge_v3__00004_train_g0_1__1192700404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00004_train_g0_1__1192700404.mp4) | 성공 | 확인 | 431.5 |
| [concave_challenge_v3__00005_train_g0_1__1192700505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00005_train_g0_1__1192700505.mp4) | 실패 | 확인 | 600.054 |
| [concave_challenge_v3__00006_train_g0_2__1192700606.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00006_train_g0_2__1192700606.mp4) | 성공 | 확인 | 444.197 |
| [concave_challenge_v3__00007_train_g0_2__1192700707.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00007_train_g0_2__1192700707.mp4) | 성공 | 확인 | 295.1 |
| [concave_challenge_v3__00008_train_g0_2__1192700808.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00008_train_g0_2__1192700808.mp4) | 실패 | 확인 | 600.279 |
| [concave_challenge_v3__00009_train_g0_3__1192700909.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00009_train_g0_3__1192700909.mp4) | 실패 | 확인 | 600.0 |
| [concave_challenge_v3__00010_train_g0_3__1192701010.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00010_train_g0_3__1192701010.mp4) | 성공 | 확인 | 499.078 |
| [concave_challenge_v3__00012_pilot_g0_candidate__1192701212.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00012_pilot_g0_candidate__1192701212.mp4) | 성공 | 확인 | 470.138 |
| [concave_challenge_v3__00013_pilot_g0_baseline__1192701212.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00013_pilot_g0_baseline__1192701212.mp4) | 실패 | 확인 | 600.376 |
| [concave_challenge_v3__00014_pilot_g0_candidate__1192701414.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00014_pilot_g0_candidate__1192701414.mp4) | 성공 | 확인 | 483.722 |
| [concave_challenge_v3__00015_pilot_g0_baseline__1192701414.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00015_pilot_g0_baseline__1192701414.mp4) | 성공 | 확인 | 339.219 |
| [concave_challenge_v3__00016_pilot_g0_candidate__1192701616.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00016_pilot_g0_candidate__1192701616.mp4) | 실패 | 확인 | 600.264 |
| [concave_challenge_v3__00017_pilot_g0_baseline__1192701616.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00017_pilot_g0_baseline__1192701616.mp4) | 실패 | 확인 | 600.1 |
| [concave_challenge_v3__00018_train_g1_0__1192701818.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00018_train_g1_0__1192701818.mp4) | 성공 | 확인 | 589.6 |
| [concave_challenge_v3__00019_train_g1_0__1192701919.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00019_train_g1_0__1192701919.mp4) | 실패 | 확인 | 600.125 |
| [concave_challenge_v3__00020_train_g1_0__1192702020.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00020_train_g1_0__1192702020.mp4) | 실패 | 확인 | 600.036 |
| [concave_challenge_v3__00021_train_g1_1__1192702121.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00021_train_g1_1__1192702121.mp4) | 성공 | 확인 | 523.502 |
| [concave_challenge_v3__00022_train_g1_1__1192702222.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00022_train_g1_1__1192702222.mp4) | 실패 | 확인 | 600.071 |
| [concave_challenge_v3__00023_train_g1_1__1192702323.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00023_train_g1_1__1192702323.mp4) | 실패 | 확인 | 600.043 |
| [concave_challenge_v3__00024_train_g1_2__1192702424.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00024_train_g1_2__1192702424.mp4) | 성공 | 확인 | 592.115 |
| [concave_challenge_v3__00025_train_g1_2__1192702525.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00025_train_g1_2__1192702525.mp4) | 실패 | 확인 | 600.291 |
| [concave_challenge_v3__00026_train_g1_2__1192702626.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00026_train_g1_2__1192702626.mp4) | 성공 | 확인 | 584.623 |
| [concave_challenge_v3__00027_train_g1_3__1192702727.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00027_train_g1_3__1192702727.mp4) | 실패 | 확인 | 600.483 |
| [concave_challenge_v3__00028_train_g1_3__1192702828.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00028_train_g1_3__1192702828.mp4) | 성공 | 확인 | 349.7 |
| [concave_challenge_v3__00029_train_g1_3__1192702929.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00029_train_g1_3__1192702929.mp4) | 실패 | 확인 | 600.364 |
| [concave_challenge_v3__00030_pilot_g1_candidate__1192703030.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00030_pilot_g1_candidate__1192703030.mp4) | 실패 | 확인 | 600.351 |
| [concave_challenge_v3__00031_pilot_g1_baseline__1192703030.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00031_pilot_g1_baseline__1192703030.mp4) | 성공 | 확인 | 446.2 |
| [concave_challenge_v3__00032_pilot_g1_candidate__1192703232.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00032_pilot_g1_candidate__1192703232.mp4) | 실패 | 확인 | 600.234 |
| [concave_challenge_v3__00033_pilot_g1_baseline__1192703232.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00033_pilot_g1_baseline__1192703232.mp4) | 성공 | 확인 | 338.038 |
| [concave_challenge_v3__00034_pilot_g1_candidate__1192703434.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00034_pilot_g1_candidate__1192703434.mp4) | 실패 | 확인 | 600.481 |
| [concave_challenge_v3__00035_pilot_g1_baseline__1192703434.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00035_pilot_g1_baseline__1192703434.mp4) | 실패 | 확인 | 600.028 |
| [concave_challenge_v3__00036_train_g2_0__1192703636.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00036_train_g2_0__1192703636.mp4) | 실패 | 확인 | 600.3 |
| [concave_challenge_v3__00037_train_g2_0__1192703737.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00037_train_g2_0__1192703737.mp4) | 실패 | 확인 | 600.468 |
| [concave_challenge_v3__00038_train_g2_0__1192703838.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00038_train_g2_0__1192703838.mp4) | 실패 | 확인 | 600.107 |
| [concave_challenge_v3__00039_train_g2_1__1192703939.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00039_train_g2_1__1192703939.mp4) | 성공 | 확인 | 305.636 |
| [concave_challenge_v3__00040_train_g2_1__1192704040.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00040_train_g2_1__1192704040.mp4) | 실패 | 확인 | 600.1 |
| [concave_challenge_v3__00041_train_g2_1__1192704141.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00041_train_g2_1__1192704141.mp4) | 실패 | 확인 | 600.264 |
| [concave_challenge_v3__00042_train_g2_2__1192704242.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00042_train_g2_2__1192704242.mp4) | 성공 | 확인 | 557.203 |
| [concave_challenge_v3__00043_train_g2_2__1192704343.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00043_train_g2_2__1192704343.mp4) | 실패 | 확인 | 600.489 |
| [concave_challenge_v3__00044_train_g2_2__1192704444.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00044_train_g2_2__1192704444.mp4) | 성공 | 확인 | 406.237 |
| [concave_challenge_v3__00045_train_g2_3__1192704545.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00045_train_g2_3__1192704545.mp4) | 실패 | 확인 | 600.243 |
| [concave_challenge_v3__00046_train_g2_3__1192704646.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00046_train_g2_3__1192704646.mp4) | 성공 | 확인 | 595.041 |
| [concave_challenge_v3__00047_train_g2_3__1192704747.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00047_train_g2_3__1192704747.mp4) | 성공 | 확인 | 529.71 |
| [concave_challenge_v3__00048_pilot_g2_candidate__1192704848.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00048_pilot_g2_candidate__1192704848.mp4) | 실패 | 확인 | 600.03 |
| [concave_challenge_v3__00049_pilot_g2_baseline__1192704848.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00049_pilot_g2_baseline__1192704848.mp4) | 실패 | 확인 | 600.128 |
| [concave_challenge_v3__00050_pilot_g2_candidate__1192705050.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00050_pilot_g2_candidate__1192705050.mp4) | 성공 | 확인 | 510.538 |
| [concave_challenge_v3__00051_pilot_g2_baseline__1192705050.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00051_pilot_g2_baseline__1192705050.mp4) | 성공 | 확인 | 448.18 |
| [concave_challenge_v3__00052_pilot_g2_candidate__1192705252.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00052_pilot_g2_candidate__1192705252.mp4) | 성공 | 확인 | 460.067 |
| [concave_challenge_v3__00053_pilot_g2_baseline__1192705252.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00053_pilot_g2_baseline__1192705252.mp4) | 성공 | 확인 | 358.533 |
| [concave_challenge_v3__00054_train_g3_0__1192705454.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00054_train_g3_0__1192705454.mp4) | 실패 | 확인 | 600.163 |
| [concave_challenge_v3__00055_train_g3_0__1192705555.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00055_train_g3_0__1192705555.mp4) | 성공 | 확인 | 334.0 |
| [concave_challenge_v3__00056_train_g3_0__1192705656.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00056_train_g3_0__1192705656.mp4) | 성공 | 확인 | 572.295 |
| [concave_challenge_v3__00057_train_g3_1__1192705757.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00057_train_g3_1__1192705757.mp4) | 실패 | 확인 | 600.011 |
| [concave_challenge_v3__00058_train_g3_1__1192705858.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00058_train_g3_1__1192705858.mp4) | 성공 | 확인 | 480.4 |
| [concave_challenge_v3__00059_train_g3_1__1192705959.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00059_train_g3_1__1192705959.mp4) | 실패 | 확인 | 600.14 |
| [concave_challenge_v3__00060_train_g3_2__1192706060.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00060_train_g3_2__1192706060.mp4) | 성공 | 확인 | 445.106 |
| [concave_challenge_v3__00061_train_g3_2__1192706161.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00061_train_g3_2__1192706161.mp4) | 실패 | 확인 | 600.395 |
| [concave_challenge_v3__00062_train_g3_2__1192706262.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00062_train_g3_2__1192706262.mp4) | 실패 | 미달 | 600.267 |
| [concave_challenge_v3__00063_train_g3_3__1192706363.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00063_train_g3_3__1192706363.mp4) | 실패 | 확인 | 600.389 |
| [concave_challenge_v3__00064_train_g3_3__1192706464.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00064_train_g3_3__1192706464.mp4) | 성공 | 확인 | 430.57 |
| [concave_challenge_v3__00065_train_g3_3__1192706565.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00065_train_g3_3__1192706565.mp4) | 실패 | 미달 | 600.042 |
| [concave_challenge_v3__00066_pilot_g3_candidate__1192706666.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00066_pilot_g3_candidate__1192706666.mp4) | 실패 | 확인 | 600.13 |
| [concave_challenge_v3__00067_pilot_g3_baseline__1192706666.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00067_pilot_g3_baseline__1192706666.mp4) | 성공 | 확인 | 366.84 |
| [concave_challenge_v3__00068_pilot_g3_candidate__1192706868.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00068_pilot_g3_candidate__1192706868.mp4) | 성공 | 확인 | 286.651 |
| [concave_challenge_v3__00069_pilot_g3_baseline__1192706868.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00069_pilot_g3_baseline__1192706868.mp4) | 실패 | 확인 | 600.112 |
| [concave_challenge_v3__00070_pilot_g3_candidate__1192707070.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00070_pilot_g3_candidate__1192707070.mp4) | 실패 | 확인 | 600.449 |
| [concave_challenge_v3__00071_pilot_g3_baseline__1192707070.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00071_pilot_g3_baseline__1192707070.mp4) | 성공 | 확인 | 588.073 |
| [concave_challenge_v3__00072_train_g4_0__1192707272.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00072_train_g4_0__1192707272.mp4) | 실패 | 확인 | 600.202 |
| [concave_challenge_v3__00073_train_g4_0__1192707373.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00073_train_g4_0__1192707373.mp4) | 실패 | 미달 | 600.3 |
| [concave_challenge_v3__00074_train_g4_0__1192707474.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00074_train_g4_0__1192707474.mp4) | 실패 | 확인 | 600.132 |
| [concave_challenge_v3__00075_train_g4_1__1192707575.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00075_train_g4_1__1192707575.mp4) | 실패 | 확인 | 600.124 |
| [concave_challenge_v3__00076_train_g4_1__1192707676.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00076_train_g4_1__1192707676.mp4) | 성공 | 확인 | 583.3 |
| [concave_challenge_v3__00077_train_g4_1__1192707777.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00077_train_g4_1__1192707777.mp4) | 실패 | 확인 | 600.145 |
| [concave_challenge_v3__00079_train_g4_2__1192707979.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00079_train_g4_2__1192707979.mp4) | 성공 | 확인 | 322.896 |
| [concave_challenge_v3__00081_train_g4_3__1192708181.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00081_train_g4_3__1192708181.mp4) | 실패 | 확인 | 600.167 |
| [concave_challenge_v3__00082_train_g4_3__1192708282.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/concave_challenge_v3__00082_train_g4_3__1192708282.mp4) | 성공 | 확인 | 548.179 |
| [crowded_start_regression_v1__00_baseline__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v1__00_baseline__1196000000.mp4) | 실패 | 미달 | 120.47 |
| [crowded_start_regression_v1__01_candidate__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v1__01_candidate__1196000000.mp4) | 실패 | 미달 | 120.048 |
| [crowded_start_regression_v2__01_baseline__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v2__01_baseline__1196000000.mp4) | 실패 | 미달 | 60.115 |
| [crowded_start_regression_v2__02_candidate__1196000001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v2__02_candidate__1196000001.mp4) | 실패 | 미달 | 60.403 |
| [crowded_start_regression_v3__00_candidate__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v3__00_candidate__1196000000.mp4) | 실패 | 미달 | 60.303 |
| [crowded_start_regression_v3__01_baseline__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v3__01_baseline__1196000000.mp4) | 실패 | 미달 | 60.246 |
| [crowded_start_regression_v3__02_candidate__1196000001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v3__02_candidate__1196000001.mp4) | 실패 | 미달 | 60.246 |
| [crowded_start_regression_v3__03_baseline__1196000001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v3__03_baseline__1196000001.mp4) | 실패 | 미달 | 60.31 |
| [crowded_start_regression_v4__00_candidate__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v4__00_candidate__1196000000.mp4) | 실패 | 미달 | 60.291 |
| [crowded_start_regression_v4__01_baseline__1196000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v4__01_baseline__1196000000.mp4) | 실패 | 미달 | 60.036 |
| [crowded_start_regression_v4__02_candidate__1196000001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v4__02_candidate__1196000001.mp4) | 실패 | 미달 | 60.168 |
| [crowded_start_regression_v4__03_baseline__1196000001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/crowded_start_regression_v4__03_baseline__1196000001.mp4) | 실패 | 미달 | 60.296 |
| [development_frontier_v1__runtime_probes__20261104T225516_124417Z.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/development_frontier_v1__runtime_probes__20261104T225516_124417Z.mp4) | 실패 | 미달 | 136.514 |
| [development_imu_screen4__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/development_imu_screen4__8600007.mp4) | 실패 | 미달 | 600.049 |
| [development_imu_screen4__8600040.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/development_imu_screen4__8600040.mp4) | 성공 | 미달 | 117.2 |
| [development_imu_screen4__8600133.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/development_imu_screen4__8600133.mp4) | 실패 | 미달 | 600.0 |
| [development_imu_screen4__8600139.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/development_imu_screen4__8600139.mp4) | 실패 | 미달 | 600.1 |
| [development_imu_v1__runtime_probes__20261104T230250_371315Z.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/development_imu_v1__runtime_probes__20261104T230250_371315Z.mp4) | 성공 | 미달 | 238.9 |
| [directed_integrated_screen_v1__case_0__1191300303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/directed_integrated_screen_v1__case_0__1191300303.mp4) | 실패 | 확인 | 600.248 |
| [directed_integrated_screen_v1__case_1__1191300404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/directed_integrated_screen_v1__case_1__1191300404.mp4) | 성공 | 확인 | 596.1 |
| [edge_runtime_v2__runtime_probes__20261104T234253_265975Z.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/edge_runtime_v2__runtime_probes__20261104T234253_265975Z.mp4) | 실패 | 미달 | 600.306 |
| [encoder_delta_regression_v1__case_0__1191300404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/encoder_delta_regression_v1__case_0__1191300404.mp4) | 실패 | 미달 | 600.2 |
| [face_intent_regression_v2__case_0__1191300303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/face_intent_regression_v2__case_0__1191300303.mp4) | 성공 | 확인 | 388.627 |
| [floor_pose_regression_v1__case_0__1136000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/floor_pose_regression_v1__case_0__1136000000.mp4) | 성공 | 확인 | 288.903 |
| [floor_pose_regression_v1__case_1__1136000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/floor_pose_regression_v1__case_1__1136000101.mp4) | 성공 | 확인 | 427.501 |
| [fresh_map_cem_v1__00000_train_g0_0__1121200000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v1__00000_train_g0_0__1121200000.mp4) | 실패 | 미달 | 600.455 |
| [fresh_map_cem_v1__00001_train_g0_1__1121200101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v1__00001_train_g0_1__1121200101.mp4) | 실패 | 미달 | 600.309 |
| [fresh_map_cem_v1__00002_train_g0_2__1121200202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v1__00002_train_g0_2__1121200202.mp4) | 실패 | 확인 | 600.3 |
| [fresh_map_cem_v1__00003_train_g0_3__1121200303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v1__00003_train_g0_3__1121200303.mp4) | 성공 | 확인 | 317.4 |
| [fresh_map_cem_v1__00004_train_g0_0__1121200404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v1__00004_train_g0_0__1121200404.mp4) | 성공 | 확인 | 362.907 |
| [fresh_map_cem_v1__00005_train_g0_1__1121200505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v1__00005_train_g0_1__1121200505.mp4) | 성공 | 확인 | 318.301 |
| [fresh_map_cem_v2__00000_train_g0_0__1123200000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v2__00000_train_g0_0__1123200000.mp4) | 성공 | 확인 | 581.66 |
| [fresh_map_cem_v2__00001_train_g0_1__1123200101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v2__00001_train_g0_1__1123200101.mp4) | 성공 | 확인 | 325.378 |
| [fresh_map_cem_v2__00002_train_g0_2__1123200202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/fresh_map_cem_v2__00002_train_g0_2__1123200202.mp4) | 성공 | 확인 | 541.282 |
| [frontier_coverage_comparison_v1__00_u_shape_baseline__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/frontier_coverage_comparison_v1__00_u_shape_baseline__1205010303.mp4) | 실패 | 미달 | 600.464 |
| [frontier_coverage_comparison_v1__01_u_shape_candidate__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/frontier_coverage_comparison_v1__01_u_shape_candidate__1205010303.mp4) | 실패 | 미달 | 600.263 |
| [frontier_coverage_comparison_v1__02_c_shape_baseline__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/frontier_coverage_comparison_v1__02_c_shape_baseline__1205000000.mp4) | 실패 | 확인 | 600.294 |
| [frontier_coverage_comparison_v1__03_c_shape_candidate__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/frontier_coverage_comparison_v1__03_c_shape_candidate__1205000000.mp4) | 실패 | 확인 | 600.275 |
| [graph_landmark_regression_v1__case_0__1171300202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/graph_landmark_regression_v1__case_0__1171300202.mp4) | 성공 | 확인 | 524.241 |
| [heading_prior_regression_v1__case_0__1163000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/heading_prior_regression_v1__case_0__1163000000.mp4) | 실패 | 확인 | 247.622 |
| [low_rotation_video_20261112__episode_8000001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/low_rotation_video_20261112__episode_8000001.mp4) | 성공 | 확인 | 494.534 |
| [marker_focus_v6_screen3__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_focus_v6_screen3__8600007.mp4) | 실패 | 자료 없음 | 242.819 |
| [marker_focus_v6_service_screen3__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_focus_v6_service_screen3__8600007.mp4) | 실패 | 미달 | 347.089 |
| [marker_sizes_v1_native5__9811000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_sizes_v1_native5__9811000.mp4) | 성공 | 확인 | 285.242 |
| [marker_sizes_v1_native5__9811006.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_sizes_v1_native5__9811006.mp4) | 성공 | 확인 | 370.5 |
| [marker_sizes_v1_native5__9811012.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_sizes_v1_native5__9811012.mp4) | 성공 | 확인 | 255.3 |
| [marker_sizes_v1_native5__9811018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_sizes_v1_native5__9811018.mp4) | 실패 | 미달 | 600.383 |
| [marker_sizes_v1_native5__9811019.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/marker_sizes_v1_native5__9811019.mp4) | 실패 | 미달 | 600.261 |
| [motion_v1_mixed16__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/motion_v1_mixed16__8600007.mp4) | 실패 | 미달 | 68.797 |
| [motion_v2_drive_ready_mixed16__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/motion_v2_drive_ready_mixed16__8600007.mp4) | 성공 | 확인 | 356.447 |
| [native_search_v1__001_screen_mppi_frontier_9801000__9801000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__001_screen_mppi_frontier_9801000__9801000.mp4) | 성공 | 확인 | 303.6 |
| [native_search_v1__002_screen_mppi_short_travel_9801000__9801000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__002_screen_mppi_short_travel_9801000__9801000.mp4) | 성공 | 확인 | 408.815 |
| [native_search_v1__003_screen_rpp_balanced_9801000__9801000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__003_screen_rpp_balanced_9801000__9801000.mp4) | 성공 | 확인 | 552.611 |
| [native_search_v1__004_screen_mppi_balanced_9801001__9801001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__004_screen_mppi_balanced_9801001__9801001.mp4) | 성공 | 확인 | 285.139 |
| [native_search_v1__005_screen_mppi_frontier_9801001__9801001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__005_screen_mppi_frontier_9801001__9801001.mp4) | 성공 | 확인 | 559.059 |
| [native_search_v1__006_screen_mppi_short_travel_9801001__9801001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__006_screen_mppi_short_travel_9801001__9801001.mp4) | 성공 | 확인 | 331.753 |
| [native_search_v1__007_screen_rpp_balanced_9801001__9801001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__007_screen_rpp_balanced_9801001__9801001.mp4) | 성공 | 확인 | 268.557 |
| [native_search_v1__008_screen_mppi_balanced_9801002__9801002.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__008_screen_mppi_balanced_9801002__9801002.mp4) | 성공 | 확인 | 307.203 |
| [native_search_v1__009_screen_mppi_frontier_9801002__9801002.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__009_screen_mppi_frontier_9801002__9801002.mp4) | 성공 | 확인 | 449.9 |
| [native_search_v1__010_screen_mppi_short_travel_9801002__9801002.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__010_screen_mppi_short_travel_9801002__9801002.mp4) | 성공 | 확인 | 423.604 |
| [native_search_v1__011_screen_rpp_balanced_9801002__9801002.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__011_screen_rpp_balanced_9801002__9801002.mp4) | 성공 | 확인 | 456.284 |
| [native_search_v1__012_screen_mppi_balanced_9801003__9801003.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__012_screen_mppi_balanced_9801003__9801003.mp4) | 실패 | 확인 | 600.0 |
| [native_search_v1__013_screen_mppi_frontier_9801003__9801003.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__013_screen_mppi_frontier_9801003__9801003.mp4) | 성공 | 확인 | 419.7 |
| [native_search_v1__014_screen_mppi_short_travel_9801003__9801003.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__014_screen_mppi_short_travel_9801003__9801003.mp4) | 실패 | 확인 | 600.0 |
| [native_search_v1__015_screen_rpp_balanced_9801003__9801003.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__015_screen_rpp_balanced_9801003__9801003.mp4) | 성공 | 확인 | 489.978 |
| [native_search_v1__016_screen_mppi_balanced_9801004__9801004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__016_screen_mppi_balanced_9801004__9801004.mp4) | 실패 | 미달 | 600.389 |
| [native_search_v1__017_screen_mppi_frontier_9801004__9801004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__017_screen_mppi_frontier_9801004__9801004.mp4) | 성공 | 확인 | 572.862 |
| [native_search_v1__018_screen_mppi_short_travel_9801004__9801004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__018_screen_mppi_short_travel_9801004__9801004.mp4) | 실패 | 미달 | 600.3 |
| [native_search_v1__019_screen_rpp_balanced_9801004__9801004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__019_screen_rpp_balanced_9801004__9801004.mp4) | 성공 | 확인 | 515.6 |
| [native_search_v1__020_validation_rpp_balanced_9802000__9802000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__020_validation_rpp_balanced_9802000__9802000.mp4) | 성공 | 확인 | 472.637 |
| [native_search_v1__021_validation_mppi_frontier_9802000__9802000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__021_validation_mppi_frontier_9802000__9802000.mp4) | 실패 | 확인 | 600.0 |
| [native_search_v1__022_validation_rpp_balanced_9802001__9802001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__022_validation_rpp_balanced_9802001__9802001.mp4) | 실패 | 미달 | 600.289 |
| [native_search_v1__023_validation_mppi_frontier_9802001__9802001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__023_validation_mppi_frontier_9802001__9802001.mp4) | 실패 | 미달 | 600.118 |
| [native_search_v1__024_validation_rpp_balanced_9802002__9802002.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__024_validation_rpp_balanced_9802002__9802002.mp4) | 성공 | 확인 | 546.3 |
| [native_search_v1__025_validation_mppi_frontier_9802002__9802002.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__025_validation_mppi_frontier_9802002__9802002.mp4) | 실패 | 확인 | 600.245 |
| [native_search_v1__026_validation_rpp_balanced_9802003__9802003.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__026_validation_rpp_balanced_9802003__9802003.mp4) | 성공 | 확인 | 453.6 |
| [native_search_v1__027_validation_mppi_frontier_9802003__9802003.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__027_validation_mppi_frontier_9802003__9802003.mp4) | 성공 | 확인 | 431.25 |
| [native_search_v1__028_validation_rpp_balanced_9802004__9802004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__028_validation_rpp_balanced_9802004__9802004.mp4) | 실패 | 확인 | 600.103 |
| [native_search_v1__029_validation_mppi_frontier_9802004__9802004.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__029_validation_mppi_frontier_9802004__9802004.mp4) | 성공 | 확인 | 579.1 |
| [native_search_v1__030_validation_rpp_balanced_9802005__9802005.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__030_validation_rpp_balanced_9802005__9802005.mp4) | 실패 | 확인 | 600.042 |
| [native_search_v1__031_validation_mppi_frontier_9802005__9802005.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__031_validation_mppi_frontier_9802005__9802005.mp4) | 실패 | 미달 | 600.146 |
| [native_search_v1__032_validation_rpp_balanced_9802006__9802006.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__032_validation_rpp_balanced_9802006__9802006.mp4) | 성공 | 확인 | 369.635 |
| [native_search_v1__033_validation_mppi_frontier_9802006__9802006.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__033_validation_mppi_frontier_9802006__9802006.mp4) | 성공 | 확인 | 458.061 |
| [native_search_v1__034_validation_rpp_balanced_9802007__9802007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__034_validation_rpp_balanced_9802007__9802007.mp4) | 성공 | 확인 | 316.583 |
| [native_search_v1__035_validation_mppi_frontier_9802007__9802007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__035_validation_mppi_frontier_9802007__9802007.mp4) | 실패 | 미달 | 600.4 |
| [native_search_v1__036_validation_rpp_balanced_9802008__9802008.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__036_validation_rpp_balanced_9802008__9802008.mp4) | 성공 | 확인 | 464.379 |
| [native_search_v1__037_validation_mppi_frontier_9802008__9802008.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__037_validation_mppi_frontier_9802008__9802008.mp4) | 성공 | 확인 | 237.3 |
| [native_search_v1__038_validation_rpp_balanced_9802009__9802009.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__038_validation_rpp_balanced_9802009__9802009.mp4) | 실패 | 미달 | 600.0 |
| [native_search_v1__039_validation_mppi_frontier_9802009__9802009.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__039_validation_mppi_frontier_9802009__9802009.mp4) | 실패 | 미달 | 600.443 |
| [native_search_v1__040_validation_rpp_balanced_9802010__9802010.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__040_validation_rpp_balanced_9802010__9802010.mp4) | 성공 | 확인 | 585.741 |
| [native_search_v1__041_validation_mppi_frontier_9802010__9802010.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__041_validation_mppi_frontier_9802010__9802010.mp4) | 성공 | 확인 | 492.0 |
| [native_search_v1__042_validation_rpp_balanced_9802011__9802011.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__042_validation_rpp_balanced_9802011__9802011.mp4) | 실패 | 확인 | 600.012 |
| [native_search_v1__043_validation_mppi_frontier_9802011__9802011.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__043_validation_mppi_frontier_9802011__9802011.mp4) | 성공 | 확인 | 347.916 |
| [native_search_v1__044_validation_rpp_balanced_9802012__9802012.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__044_validation_rpp_balanced_9802012__9802012.mp4) | 실패 | 확인 | 600.2 |
| [native_search_v1__045_validation_mppi_frontier_9802012__9802012.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__045_validation_mppi_frontier_9802012__9802012.mp4) | 성공 | 확인 | 118.532 |
| [native_search_v1__046_validation_rpp_balanced_9802013__9802013.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__046_validation_rpp_balanced_9802013__9802013.mp4) | 성공 | 확인 | 510.104 |
| [native_search_v1__047_validation_mppi_frontier_9802013__9802013.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__047_validation_mppi_frontier_9802013__9802013.mp4) | 실패 | 미달 | 600.365 |
| [native_search_v1__048_validation_rpp_balanced_9802014__9802014.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__048_validation_rpp_balanced_9802014__9802014.mp4) | 실패 | 미달 | 600.254 |
| [native_search_v1__049_validation_mppi_frontier_9802014__9802014.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__049_validation_mppi_frontier_9802014__9802014.mp4) | 실패 | 확인 | 600.213 |
| [native_search_v1__050_validation_rpp_balanced_9802015__9802015.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__050_validation_rpp_balanced_9802015__9802015.mp4) | 실패 | 확인 | 600.339 |
| [native_search_v1__051_validation_mppi_frontier_9802015__9802015.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__051_validation_mppi_frontier_9802015__9802015.mp4) | 실패 | 확인 | 600.176 |
| [native_search_v1__052_validation_rpp_balanced_9802016__9802016.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__052_validation_rpp_balanced_9802016__9802016.mp4) | 실패 | 미달 | 600.0 |
| [native_search_v1__053_validation_mppi_frontier_9802016__9802016.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__053_validation_mppi_frontier_9802016__9802016.mp4) | 성공 | 확인 | 580.672 |
| [native_search_v1__054_validation_rpp_balanced_9802017__9802017.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__054_validation_rpp_balanced_9802017__9802017.mp4) | 실패 | 확인 | 600.106 |
| [native_search_v1__055_validation_mppi_frontier_9802017__9802017.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__055_validation_mppi_frontier_9802017__9802017.mp4) | 실패 | 확인 | 600.09 |
| [native_search_v1__056_validation_rpp_balanced_9802018__9802018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__056_validation_rpp_balanced_9802018__9802018.mp4) | 실패 | 미달 | 600.477 |
| [native_search_v1__057_validation_mppi_frontier_9802018__9802018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__057_validation_mppi_frontier_9802018__9802018.mp4) | 실패 | 미달 | 600.307 |
| [native_search_v1__058_validation_rpp_balanced_9802019__9802019.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__058_validation_rpp_balanced_9802019__9802019.mp4) | 성공 | 확인 | 546.723 |
| [native_search_v1__059_validation_mppi_frontier_9802019__9802019.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/native_search_v1__059_validation_mppi_frontier_9802019__9802019.mp4) | 성공 | 확인 | 522.737 |
| [navigation_regression_v1__case_0__1159000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/navigation_regression_v1__case_0__1159000000.mp4) | 성공 | 확인 | 270.5 |
| [navigation_regression_v1__case_1__1159000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/navigation_regression_v1__case_1__1159000000.mp4) | 성공 | 확인 | 504.60200000000003 |
| [official_camera_view_screen_v1__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_camera_view_screen_v1__1205000000.mp4) | 실패 | 미달 | 90.108 |
| [official_constraint_screen_v1__00_c_shape_narrow__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_constraint_screen_v1__00_c_shape_narrow__1205000000.mp4) | 실패 | 미달 | 90.284 |
| [official_crowded_comparison_v1__00_candidate__1196100000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_crowded_comparison_v1__00_candidate__1196100000.mp4) | 실패 | 미달 | 90.50099999999999 |
| [official_crowded_comparison_v1__01_baseline__1196100000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_crowded_comparison_v1__01_baseline__1196100000.mp4) | 실패 | 미달 | 90.439 |
| [official_dock_screen_v1__00_sideways_small__1205000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_dock_screen_v1__00_sideways_small__1205000404.mp4) | 실패 | 미달 | 90.21 |
| [official_dock_screen_v1__01_narrow__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_dock_screen_v1__01_narrow__1205000000.mp4) | 실패 | 미달 | 90.011 |
| [official_fine_no_return_screen_v1__1200100000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_fine_no_return_screen_v1__1200100000.mp4) | 실패 | 미달 | 90.392 |
| [official_frontier_comparison_v1__00_c_shape_baseline__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_comparison_v1__00_c_shape_baseline__1205000000.mp4) | 실패 | 확인 | 600.479 |
| [official_frontier_comparison_v1__01_c_shape_candidate__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_comparison_v1__01_c_shape_candidate__1205000000.mp4) | 실패 | 확인 | 600.134 |
| [official_frontier_comparison_v1__02_u_shape_baseline__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_comparison_v1__02_u_shape_baseline__1205010303.mp4) | 실패 | 미달 | 600.239 |
| [official_frontier_comparison_v1__03_u_shape_candidate__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_comparison_v1__03_u_shape_candidate__1205010303.mp4) | 실패 | 확인 | 600.451 |
| [official_frontier_comparison_v1__04_zigzag_baseline__1205020505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_comparison_v1__04_zigzag_baseline__1205020505.mp4) | 실패 | 확인 | 600.2 |
| [official_frontier_comparison_v1__05_zigzag_candidate__1205020505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_comparison_v1__05_zigzag_candidate__1205020505.mp4) | 실패 | 확인 | 600.215 |
| [official_frontier_evidence_screen_v1__00_sideways_small__1205000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_evidence_screen_v1__00_sideways_small__1205000404.mp4) | 실패 | 미달 | 90.133 |
| [official_frontier_evidence_screen_v1__01_narrow__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_frontier_evidence_screen_v1__01_narrow__1205000000.mp4) | 실패 | 미달 | 90.1 |
| [official_integrated_comparison_v1__00_u_shape_baseline__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_integrated_comparison_v1__00_u_shape_baseline__1205010303.mp4) | 실패 | 미달 | 600.3 |
| [official_integrated_comparison_v1__01_u_shape_candidate__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_integrated_comparison_v1__01_u_shape_candidate__1205010303.mp4) | 실패 | 미달 | 600.483 |
| [official_local_grid_matrix_v1__00_c_shape_narrow__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_matrix_v1__00_c_shape_narrow__1205000000.mp4) | 실패 | 미달 | 90.103 |
| [official_local_grid_matrix_v1__01_c_shape_angled_start__1205000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_matrix_v1__01_c_shape_angled_start__1205000101.mp4) | 실패 | 미달 | 90.447 |
| [official_local_grid_matrix_v1__02_c_shape_long_pocket__1205000202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_matrix_v1__02_c_shape_long_pocket__1205000202.mp4) | 실패 | 미달 | 90.299 |
| [official_local_grid_matrix_v1__03_c_shape_dense__1205000303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_matrix_v1__03_c_shape_dense__1205000303.mp4) | 실패 | 미달 | 90.464 |
| [official_local_grid_matrix_v1__04_c_shape_sideways_small__1205000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_matrix_v1__04_c_shape_sideways_small__1205000404.mp4) | 실패 | 미달 | 90.47699999999999 |
| [official_local_grid_matrix_v1__05_c_shape_combined__1205000505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_matrix_v1__05_c_shape_combined__1205000505.mp4) | 실패 | 미달 | 90.319 |
| [official_local_grid_screen_v1__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_local_grid_screen_v1__1205000000.mp4) | 실패 | 미달 | 90.248 |
| [official_localization_validation_v1__00_u_shape_baseline__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_localization_validation_v1__00_u_shape_baseline__1205010303.mp4) | 실패 | 미달 | 600.456 |
| [official_localization_validation_v1__01_u_shape_candidate__1205010303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_localization_validation_v1__01_u_shape_candidate__1205010303.mp4) | 실패 | 미달 | 600.451 |
| [official_localization_validation_v1__02_c_shape_baseline__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_localization_validation_v1__02_c_shape_baseline__1205000000.mp4) | 실패 | 확인 | 600.1 |
| [official_localization_validation_v1__03_c_shape_candidate__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_localization_validation_v1__03_c_shape_candidate__1205000000.mp4) | 실패 | 확인 | 600.468 |
| [official_localization_validation_v1__04_zigzag_baseline__1205020505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_localization_validation_v1__04_zigzag_baseline__1205020505.mp4) | 실패 | 미달 | 600.003 |
| [official_localization_validation_v1__05_zigzag_candidate__1205020505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_localization_validation_v1__05_zigzag_candidate__1205020505.mp4) | 실패 | 확인 | 600.383 |
| [official_no_return_screen_v1__1200100000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_no_return_screen_v1__1200100000.mp4) | 실패 | 미달 | 90.167 |
| [official_pocket_screen_v1__00_sideways_small__1205000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_pocket_screen_v1__00_sideways_small__1205000404.mp4) | 실패 | 미달 | 90.407 |
| [official_pocket_screen_v1__01_narrow__1205000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_pocket_screen_v1__01_narrow__1205000000.mp4) | 실패 | 미달 | 90.499 |
| [official_rotation_scan_screen_v1__1200100000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_rotation_scan_screen_v1__1200100000.mp4) | 실패 | 미달 | 90.092 |
| [official_tb4_cem_v1__00000_train_g0_0__1200100000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_tb4_cem_v1__00000_train_g0_0__1200100000.mp4) | 실패 | 미달 | 76.29599999999999 |
| [official_tb4_cem_v1__00001_train_g0_0__1200100101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_tb4_cem_v1__00001_train_g0_0__1200100101.mp4) | 실패 | 확인 | 600.497 |
| [official_tb4_cem_v2__00001_train_g0_0__1203000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_tb4_cem_v2__00001_train_g0_0__1203000101.mp4) | 환경 오류 | 확인 | 600.266 |
| [official_tb4_screen_v2__1195000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/official_tb4_screen_v2__1195000000.mp4) | 실패 | 미달 | 60.201 |
| [panorama_v5_screen2__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/panorama_v5_screen2__8600007.mp4) | 실패 | 미달 | 600.0 |
| [panorama_v5_screen2__8600139.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/panorama_v5_screen2__8600139.mp4) | 성공 | 미달 | 293.6 |
| [persistent_edge_v3_mixed16__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/persistent_edge_v3_mixed16__8600007.mp4) | 실패 | 미달 | 358.113 |
| [persistent_map_v4_recovery32__8600139.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/persistent_map_v4_recovery32__8600139.mp4) | 실패 | 미달 | 600.464 |
| [persistent_map_v4_screen3__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/persistent_map_v4_screen3__8600007.mp4) | 실패 | 미달 | 600.12 |
| [persistent_map_v4_screen3__8600133.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/persistent_map_v4_screen3__8600133.mp4) | 실패 | 미달 | 600.305 |
| [persistent_map_v4_screen3__8600139.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/persistent_map_v4_screen3__8600139.mp4) | 실패 | 자료 없음 | 257.887 |
| [pixel_focus_udp_regression_v1__case_0__1191300101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/pixel_focus_udp_regression_v1__case_0__1191300101.mp4) | 성공 | 확인 | 206.764 |
| [reacquisition_startup_regression_v2__case_0__1163000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/reacquisition_startup_regression_v2__case_0__1163000000.mp4) | 실패 | 확인 | 188.674 |
| [robot_transfer_cem_v1__00000_train_g0_0__1194000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/robot_transfer_cem_v1__00000_train_g0_0__1194000000.mp4) | 실패 | 미달 | 600.305 |
| [robot_transfer_cem_v1__00001_train_g0_0__1194000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/robot_transfer_cem_v1__00001_train_g0_0__1194000101.mp4) | 실패 | 확인 | 600.003 |
| [robot_transfer_cem_v1__00002_train_g0_0__1194000202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/robot_transfer_cem_v1__00002_train_g0_0__1194000202.mp4) | 실패 | 확인 | 600.142 |
| [robot_transfer_cem_v1__00004_train_g0_1__1194000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/robot_transfer_cem_v1__00004_train_g0_1__1194000404.mp4) | 성공 | 확인 | 451.301 |
| [route_v14_timecost_screen3__9802001.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/route_v14_timecost_screen3__9802001.mp4) | 성공 | 확인 | 394.932 |
| [route_v14_timecost_screen3__9802011.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/route_v14_timecost_screen3__9802011.mp4) | 성공 | 확인 | 302.6 |
| [route_v14_timecost_screen3__9802014.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/route_v14_timecost_screen3__9802014.mp4) | 실패 | 미달 | 600.151 |
| [rpp_v7_service_screen3__8600007.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/rpp_v7_service_screen3__8600007.mp4) | 실패 | 미달 | 347.66799999999995 |
| [slam_nav2_search_v1__000_screen_control_9810000__9810000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__000_screen_control_9810000__9810000.mp4) | 실패 | 미달 | 600.221 |
| [slam_nav2_search_v1__001_screen_stable_map_9810000__9810000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__001_screen_stable_map_9810000__9810000.mp4) | 실패 | 미달 | 600.151 |
| [slam_nav2_search_v1__002_screen_frontier_balanced_9810000__9810000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__002_screen_frontier_balanced_9810000__9810000.mp4) | 성공 | 확인 | 576.891 |
| [slam_nav2_search_v1__004_screen_stable_map_9810012__9810012.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__004_screen_stable_map_9810012__9810012.mp4) | 성공 | 확인 | 315.2 |
| [slam_nav2_search_v1__005_screen_frontier_balanced_9810012__9810012.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__005_screen_frontier_balanced_9810012__9810012.mp4) | 성공 | 확인 | 178.416 |
| [slam_nav2_search_v1__006_screen_control_9810018__9810018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__006_screen_control_9810018__9810018.mp4) | 실패 | 미달 | 600.412 |
| [slam_nav2_search_v1__007_screen_stable_map_9810018__9810018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__007_screen_stable_map_9810018__9810018.mp4) | 실패 | 미달 | 600.45 |
| [slam_nav2_search_v1__008_screen_frontier_balanced_9810018__9810018.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__008_screen_frontier_balanced_9810018__9810018.mp4) | 실패 | 미달 | 600.122 |
| [slam_nav2_search_v1__009_validation_frontier_balanced_9811006__9811006.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__009_validation_frontier_balanced_9811006__9811006.mp4) | 성공 | 확인 | 287.908 |
| [slam_nav2_search_v1__010_validation_frontier_balanced_9811013__9811013.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__010_validation_frontier_balanced_9811013__9811013.mp4) | 성공 | 확인 | 428.354 |
| [slam_nav2_search_v1__011_validation_frontier_balanced_9811019__9811019.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/slam_nav2_search_v1__011_validation_frontier_balanced_9811019__9811019.mp4) | 실패 | 확인 | 600.083 |
| [small_marker_followup_v2__regression__case_0__1121200000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/small_marker_followup_v2__regression__case_0__1121200000.mp4) | 성공 | 확인 | 282.519 |
| [small_marker_followup_v2__regression__case_1__1121200101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/small_marker_followup_v2__regression__case_1__1121200101.mp4) | 성공 | 확인 | 193.2 |
| [spatial_calibrated_screen_v1__screen_0__case_0__1171300000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_calibrated_screen_v1__screen_0__case_0__1171300000.mp4) | 성공 | 확인 | 399.2 |
| [spatial_calibrated_screen_v1__screen_1__case_0__1171300101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_calibrated_screen_v1__screen_1__case_0__1171300101.mp4) | 성공 | 확인 | 360.417 |
| [spatial_calibrated_screen_v1__screen_2__case_0__1171300202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_calibrated_screen_v1__screen_2__case_0__1171300202.mp4) | 실패 | 확인 | 580.702 |
| [spatial_cem_v1__00000_train_g0_0__1136000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v1__00000_train_g0_0__1136000000.mp4) | 환경 오류 | 미달 | 372.574 |
| [spatial_cem_v1__00001_train_g0_0__1136000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v1__00001_train_g0_0__1136000101.mp4) | 환경 오류 | 미달 | 375.854 |
| [spatial_cem_v2__00000_train_g0_0__1148000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v2__00000_train_g0_0__1148000000.mp4) | 성공 | 확인 | 139.266 |
| [spatial_cem_v2__00001_train_g0_0__1148000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v2__00001_train_g0_0__1148000101.mp4) | 실패 | 미달 | 600.019 |
| [spatial_cem_v3__00000_train_g0_0__1159000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v3__00000_train_g0_0__1159000000.mp4) | 실패 | 미달 | 600.2 |
| [spatial_cem_v3__00002_train_g0_0__1159000202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v3__00002_train_g0_0__1159000202.mp4) | 성공 | 확인 | 470.371 |
| [spatial_cem_v3__00003_train_g0_0__1159000303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v3__00003_train_g0_0__1159000303.mp4) | 성공 | 확인 | 588.901 |
| [spatial_cem_v5__00000_train_g0_0__1163000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00000_train_g0_0__1163000000.mp4) | 실패 | 미달 | 600.222 |
| [spatial_cem_v5__00001_train_g0_0__1163000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00001_train_g0_0__1163000101.mp4) | 성공 | 확인 | 408.346 |
| [spatial_cem_v5__00002_train_g0_0__1163000202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00002_train_g0_0__1163000202.mp4) | 성공 | 확인 | 52.778999999999996 |
| [spatial_cem_v5__00003_train_g0_0__1163000303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00003_train_g0_0__1163000303.mp4) | 성공 | 확인 | 319.661 |
| [spatial_cem_v5__00004_train_g0_0__1163000404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00004_train_g0_0__1163000404.mp4) | 성공 | 확인 | 225.069 |
| [spatial_cem_v5__00005_train_g0_0__1163000505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00005_train_g0_0__1163000505.mp4) | 성공 | 확인 | 387.504 |
| [spatial_cem_v5__00006_train_g0_0__1163000606.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00006_train_g0_0__1163000606.mp4) | 성공 | 확인 | 387.0 |
| [spatial_cem_v5__00007_train_g0_1__1163000707.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00007_train_g0_1__1163000707.mp4) | 실패 | 미달 | 600.269 |
| [spatial_cem_v5__00008_train_g0_1__1163000808.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00008_train_g0_1__1163000808.mp4) | 성공 | 확인 | 358.712 |
| [spatial_cem_v5__00009_train_g0_1__1163000909.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00009_train_g0_1__1163000909.mp4) | 성공 | 확인 | 507.1 |
| [spatial_cem_v5__00011_train_g0_1__1163001111.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00011_train_g0_1__1163001111.mp4) | 성공 | 확인 | 358.222 |
| [spatial_cem_v5__00012_train_g0_1__1163001212.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00012_train_g0_1__1163001212.mp4) | 성공 | 확인 | 59.812 |
| [spatial_cem_v5__00013_train_g0_1__1163001313.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00013_train_g0_1__1163001313.mp4) | 실패 | 확인 | 600.146 |
| [spatial_cem_v5__00014_train_g0_2__1163001414.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00014_train_g0_2__1163001414.mp4) | 성공 | 확인 | 403.502 |
| [spatial_cem_v5__00015_train_g0_2__1163001515.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00015_train_g0_2__1163001515.mp4) | 실패 | 확인 | 600.295 |
| [spatial_cem_v5__00016_train_g0_2__1163001616.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00016_train_g0_2__1163001616.mp4) | 실패 | 미달 | 600.447 |
| [spatial_cem_v5__00017_train_g0_2__1163001717.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00017_train_g0_2__1163001717.mp4) | 실패 | 확인 | 600.1 |
| [spatial_cem_v5__00018_train_g0_2__1163001818.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00018_train_g0_2__1163001818.mp4) | 실패 | 미달 | 600.4 |
| [spatial_cem_v5__00020_train_g0_2__1163002020.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00020_train_g0_2__1163002020.mp4) | 실패 | 확인 | 600.376 |
| [spatial_cem_v5__00021_train_g0_3__1163002121.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00021_train_g0_3__1163002121.mp4) | 실패 | 확인 | 265.224 |
| [spatial_cem_v5__00022_train_g0_3__1163002222.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00022_train_g0_3__1163002222.mp4) | 실패 | 확인 | 600.157 |
| [spatial_cem_v5__00023_train_g0_3__1163002323.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00023_train_g0_3__1163002323.mp4) | 실패 | 미달 | 600.236 |
| [spatial_cem_v5__00024_train_g0_3__1163002424.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00024_train_g0_3__1163002424.mp4) | 실패 | 확인 | 600.2 |
| [spatial_cem_v5__00025_train_g0_3__1163002525.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v5__00025_train_g0_3__1163002525.mp4) | 성공 | 확인 | 446.382 |
| [spatial_cem_v6__00000_train_g0_0__1191300000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00000_train_g0_0__1191300000.mp4) | 성공 | 확인 | 283.90099999999995 |
| [spatial_cem_v6__00001_train_g0_0__1191300101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00001_train_g0_0__1191300101.mp4) | 성공 | 확인 | 375.1 |
| [spatial_cem_v6__00002_train_g0_0__1191300202.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00002_train_g0_0__1191300202.mp4) | 성공 | 확인 | 345.2 |
| [spatial_cem_v6__00003_train_g0_0__1191300303.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00003_train_g0_0__1191300303.mp4) | 실패 | 확인 | 600.058 |
| [spatial_cem_v6__00004_train_g0_0__1191300404.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00004_train_g0_0__1191300404.mp4) | 실패 | 확인 | 409.664 |
| [spatial_cem_v6__00005_train_g0_0__1191300505.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00005_train_g0_0__1191300505.mp4) | 성공 | 확인 | 545.157 |
| [spatial_cem_v6__00006_train_g0_0__1191300606.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00006_train_g0_0__1191300606.mp4) | 실패 | 확인 | 600.4 |
| [spatial_cem_v6__00007_train_g0_1__1191300707.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00007_train_g0_1__1191300707.mp4) | 성공 | 확인 | 460.84 |
| [spatial_cem_v6__00008_train_g0_1__1191300808.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00008_train_g0_1__1191300808.mp4) | 성공 | 확인 | 343.2 |
| [spatial_cem_v6__00009_train_g0_1__1191300909.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00009_train_g0_1__1191300909.mp4) | 성공 | 확인 | 562.7 |
| [spatial_cem_v6__00010_train_g0_1__1191301010.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00010_train_g0_1__1191301010.mp4) | 실패 | 확인 | 600.418 |
| [spatial_cem_v6__00011_train_g0_1__1191301111.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00011_train_g0_1__1191301111.mp4) | 실패 | 확인 | 564.387 |
| [spatial_cem_v6__00012_train_g0_1__1191301212.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00012_train_g0_1__1191301212.mp4) | 실패 | 확인 | 600.431 |
| [spatial_cem_v6__00013_train_g0_1__1191301313.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00013_train_g0_1__1191301313.mp4) | 성공 | 확인 | 246.7 |
| [spatial_cem_v6__00014_train_g0_2__1191301414.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00014_train_g0_2__1191301414.mp4) | 성공 | 확인 | 117.189 |
| [spatial_cem_v6__00015_train_g0_2__1191301515.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00015_train_g0_2__1191301515.mp4) | 성공 | 확인 | 380.888 |
| [spatial_cem_v6__00016_train_g0_2__1191301616.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00016_train_g0_2__1191301616.mp4) | 성공 | 확인 | 259.376 |
| [spatial_cem_v6__00017_train_g0_2__1191301717.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00017_train_g0_2__1191301717.mp4) | 실패 | 미달 | 600.314 |
| [spatial_cem_v6__00018_train_g0_2__1191301818.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00018_train_g0_2__1191301818.mp4) | 성공 | 확인 | 198.006 |
| [spatial_cem_v6__00019_train_g0_2__1191301919.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00019_train_g0_2__1191301919.mp4) | 성공 | 확인 | 287.761 |
| [spatial_cem_v6__00020_train_g0_2__1191302020.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00020_train_g0_2__1191302020.mp4) | 실패 | 미달 | 600.4 |
| [spatial_cem_v6__00021_train_g0_3__1191302121.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00021_train_g0_3__1191302121.mp4) | 성공 | 확인 | 163.754 |
| [spatial_cem_v6__00022_train_g0_3__1191302222.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/spatial_cem_v6__00022_train_g0_3__1191302222.mp4) | 실패 | 확인 | 600.0 |
| [strict_approach_regression_v1__case_0__1163000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/strict_approach_regression_v1__case_0__1163000000.mp4) | 성공 | 확인 | 496.132 |
| [tb4_platform_cem_v1__00000_train_g0_0__1195000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/tb4_platform_cem_v1__00000_train_g0_0__1195000000.mp4) | 실패 | 확인 | 600.502 |
| [tb4_platform_cem_v1__00001_train_g0_0__1195000101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/tb4_platform_cem_v1__00001_train_g0_0__1195000101.mp4) | 실패 | 확인 | 600.419 |
| [tb4_platform_screen_v2__1194900000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/tb4_platform_screen_v2__1194900000.mp4) | 실패 | 미달 | 60.257 |
| [tf_restamp_v1__regression__case_0__1121200000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/tf_restamp_v1__regression__case_0__1121200000.mp4) | 성공 | 확인 | 231.867 |
| [tf_restamp_v1__regression__case_1__1121200101.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/tf_restamp_v1__regression__case_1__1121200101.mp4) | 성공 | 확인 | 229.859 |
| [velocity_calibration_regression_v1__case_0__1163000000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/velocity_calibration_regression_v1__case_0__1163000000.mp4) | 성공 | 확인 | 204.2 |
| [windowed_witness_regression_v2__case_0__1171300000.mp4](https://github.com/peter010905/simul/releases/download/simulation-videos-2026-11/windowed_witness_regression_v2__case_0__1171300000.mp4) | 성공 | 확인 | 236.793 |

</details>

<!-- SIMULATION_VIDEO_INDEX:END -->
