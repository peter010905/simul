# TurtleBot4 실물 주행 세팅 가이드 (`Mixed v1.5.2.74s v17b`)

팀원이 **실제 TurtleBot4 Standard + OAK-D + Ubuntu 24.04 (ROS 2 Jazzy)** 환경에서 최종 끝판왕 정책(**`1.5.2.74s-fast-sector-v17b`**)을 그대로 재현·주행할 수 있도록 실제 사용 중인 전체 설정을 정리한 문서입니다.

- **Gazebo 현실 강의실 32시드 검증 성적 (`summary_v17b_clean32.json`)**:
  - **통과율**: **`32 / 32` (`100.0%`)** — 양옆 의자 벽 강의실 `24/24`, 개방형 강의실 `8/8`
  - **충돌(`bumper_events`)**: **`0`회** (32회 연속 무충돌, 누적 주행 `1,654 m`)
  - **후진 탈출(`bak`) / 액션 타임아웃(`to`) / 멈춤**: **`0`회 / `0`회 / `0`회**
  - **평균 소요 시간**: **`284.3초` (`4분 44초`)** *(최소 `67.6s`, 최대 `472.0s` — 전 시드 2분 이상 여유)*
  - **마커 위치 오차**: 중앙값 **`3.2 cm`** (`1.3 ~ 10.0 cm`) · 단위 테스트 **`22 / 22` 통과**

---

## 1. 네트워크 & ROS 2 통신 세팅

| 항목 | 실물 사용 값 | 비고 |
|---|---|---|
| **로봇 (Pi 4) IP** | `192.168.185.3` | 유선 이더넷 직결 (핑 ~`0.7 ms`) |
| **제어 PC / VM (`osp-jazzy`) IP** | `192.168.185.6/24` (로봇 망) / `192.168.252.2/24` (호스트 망) | Mac USB-LAN(`en8` 등)을 VM `enp0s2`로 브리지 |
| **`ROS_DOMAIN_ID`** | **`4`** | 로봇·제어기·보드 모두 동일하게 `4` |
| **시간 동기화 (NTP)** | 로봇(`192.168.185.3`) 기준 동기화 | `robot_session.py` 실행 시 `--ntp-server 192.168.185.3` |

> **연결 확인 명령 (제어 PC / VM)**
> ```bash
> ping -c 2 192.168.185.3
> source /opt/ros/jazzy/setup.bash
> export ROS_DOMAIN_ID=4
> ros2 topic list | grep -E "^/(scan|odom|oakd/rgb)"
> ```
> 정상이라면 `/scan`, `/odom`, `/oakd/rgb/image_raw/compressed`, `/oakd/rgb/camera_info`가 보여야 합니다.

---

## 2. 로봇(Pi 4) OAK-D 카메라 세팅 (`1280×720 MJPEG`)

실물에서 가장 성능이 안정적이었던 카메라 프로필입니다 (`oakd_720p_mjpeg.yaml` 기준, 실물 `10 fps` 동작):

- **해상도**: **`1280 × 720`** (`1080P` 센서에서 `2/3` ISP 다운스케일링, `fx ≈ 1020.2`)
- **전송 방식**: **MJPEG 압축** (`i_low_bandwidth: true`, `i_low_bandwidth_quality: 85`, `i_publish_compressed: true`)
- **발행 토픽**:
  - 이미지: `/oakd/rgb/image_raw/compressed`
  - 카메라 정보: `/oakd/rgb/camera_info`
- **주요 파라미터**:
  - `i_pipeline_type: RGB` (Depth/IMU/IR 꺼서 USB·CPU 부하 최소화)
  - `i_enable_preview: false` (또는 켜져 있어도 아래 `robot_session.py` 패치로 720p 우선 선택)
  - `i_max_q_size: 2` (지연 누적 방지)
  - `r_set_autoexposure_limit: true`, `r_auto_exposure_limit: 9000` (9 ms 노출 상한 → 회전 시 모션 블러 억제)
  - `i_fps: 10.0` *(실물 주행 시 10 fps 사용; 네트워크 불안정 시 5.0 fps로 하향 가능)*

---

## 3. 제어 PC / VM 정책 적용 및 빌드 (`v17b`)

### ① 정책 패치 적용 (`mixed74_fast_sector_ws`)
기존 `osp_mission` 워크스페이스(예: `mixed74_physical_fix_ws` 복사본 또는 `mixed74_fast_sector_ws`)에 공유 ZIP의 `policy/`를 적용합니다:

```bash
# 1) 정책 파일 복사 + detector.py / hardware72.launch.py / nav2_hardware_profile.yaml 자동 패치
python3 mixed74_fast_sector_v10_to_v17b/policy/apply_fast_sector.py --in-place /home/ubuntu/mixed74_fast_sector_ws

# 2) 빌드
source /opt/ros/jazzy/setup.bash
cd /home/ubuntu/mixed74_fast_sector_ws
colcon build --packages-select osp_mission

# 3) 단위 테스트 검증 (17/17 + reacquisition 5/5 = 22/22 통과 확인)
source /home/ubuntu/mixed74_fast_sector_ws/install/setup.bash
PYTHONPATH="mixed74_fast_sector_v10_to_v17b/policy:$PYTHONPATH" python3 -m unittest -v mixed74_fast_sector_v10_to_v17b/policy/test_fast_sector.py
pytest -v /home/ubuntu/mixed74_fast_sector_ws/src/osp_mission/test/test_reacquisition_runtime.py
```

### ② `robot_session.py` 720p 탐색 패치 (중요!)
기본 `robot_session.py`는 `/oakd/rgb/image_raw/compressed` 탐색을 `0.8초`만 기다려서 간헐적으로 `360×360` 프리뷰로 폴백하는 버그가 있습니다.
공유 ZIP의 `extras/robot_session_720p_fix.patch`를 적용하거나, `scripts/robot_session.py`의 해당 구간을 아래와 같이 **3.0초 대기 + `camera_info` 동시 확인**으로 맞춰주세요:

```python
if compressed_camera:
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if (
            self.node.count_publishers("/oakd/rgb/image_raw/compressed") > 0
            and self.node.count_publishers("/oakd/rgb/camera_info") > 0
        ):
            rgb_topic = "/oakd/rgb/image_raw/compressed"
            info_topic = "/oakd/rgb/camera_info"
            break
        rclpy.spin_once(self.node, timeout_sec=0.05)
```

---

## 4. 핵심 런타임 파라미터 요약 (`v17b`)

### ① Nav2 주행 속도 & 안전 제어 (`frozen-config/nav2_hardware_profile.yaml`)
- **컨트롤러**: `RegulatedPurePursuitController` + `collision_monitor` (`/scan`, **`FootprintApproach.min_points: 6`**)
- **직선 속도 (`desired_linear_vel`)**: **`0.36 m/s`** *(장애물/곡률 근접 시 `0.12 m/s`까지 자동 감속)*
- **제자리 방향 정렬 (`rotate_to_heading_angular_vel`)**: **`0.65 rad/s`**
- **속도 스무더 (`velocity_smoother.max_velocity`)**: **`[0.36, 0.0, 0.65]`**
- **스캔 회전 속도 (`scan_rotational_vel`)**: **`0.45 rad/s`** *(카메라 스캔 중 모션 블러 방지)*
- **인플레이션 반경 (`live_mask.configure`)**: **`0.30 m`**
- **목표 허용 오차**: `xy_goal_tolerance: 0.25 m`, `yaw_goal_tolerance: 0.25 rad`

### ② 실물 전용 미션 파라미터 (`config/physical72.yaml` & `hardware72.launch.py`)
- `camera_profile:=720p`, `rgb_compressed:=true`, `decode_native_only:=true`
- `body_scan_filter:=true`, `planner:=edge`, `planner_start_ignore_radius_m:=0.30`
- `navigation_flow_enabled:=true`, `allow_mid_route_wall_inspection:=false`
- `camera_max_age_s: 1.5`, `camera_scan_max_dt_s: 0.6`, `camera_tf_fallback: true`
- `observation_settle_min_s: 0.35`, `observation_settle_max_s: 0.8`, `observation_fresh_frames: 2`
- `duration:=600.0`, `expected_marker_count:=3` *(환경변수 `OSP_PUBLIC_MARKER_COUNT`)*

### ③ `v10b → v17b` 핵심 개선 통합 요약
- **확정 마커 SLAM 드리프트 근접 재앵커링 (`v11`)**: `base_link` 기준 `1.5 m` 이내 직접 LiDAR 4프레임(`>= 22 px`, 편차 `<= 0.20 m`) 합의 시 재보정 → 접근 완료(`verified_ids`) 누락 방지.
- **소형 마커 대응 (`v12`)**: 저장애물 LiDAR 필터 `apparent_size_m < 0.045 m` (`8 cm` 소형 마커 정상 인식).
- **양옆 의자 벽 오탐 차단 + 독립 박스 우선 (`v14/v15/v17b`)**: 비평면 의자/책상 다리(`owner < 0`)는 항상 **`1.0×`** 고정; 평면 피팅 통과(`owner >= 0`) 중 다면 독립 박스(`≥70°`, `4~28빈`) **`3.5×`**, 소형 1면 평면(`3~14빈`, `≤1.2m`) **`2.0×`**.
- **구역별 쾌속 스윕 & 방 횡단 억제 (`v17b`)**: `Stage 1` 개활지 허브 스윕 + 완만한 볼록 거리 비용 `travel/0.34 × (1 + travel/12.0)` 결합으로 빠른 탐색 속도를 유지하면서 `10~16 m` 반대편 왕복 억제.
- **계획-관측 광학 정합 & 2프레임 확인 (`v17b`)**: 계획(`0.50m..R`, `≤45°`) $\subset$ 관측 인정(`0.42m..R+0.15`, `≤47°`, `|ω|≤0.50`, 10fps `≥2프레임`) → 스쳐 지나가며 마커를 놓치고 "이미 본 벽"으로 지우는 문제 제거.
- **온디맨드 평면 전용 `fallback` (`v17b`)**: 도달 가능한 미관측 표면을 모두 끝낸 시점에만 `fallback`이 활성화되며, 이미 본 의자 다리 대신 평면 벽·박스(`owner ≥ 0`)만 2시점 재탐색.
- **제자리 반복 & 유리벽 360° 헛회전 차단 (`v16d/v17b`)**: `cover()`에 `guard_dists < 0.45 m` 무조건 제외 + 모든 guard 모드 도착 시 실시간 `unseen_sector` 통일 + `frontier` 최소 간격 `2.60 m`.
- **실물 의자 다리 앞 정체 & 마커 후 멈춤 완벽 방어 (`v16/v16b/v16c/v17b`)**:
  - `connected_nav_near_start(0.24 m)` + `note_no_plan()` + MPPI `status==6` abort 추적 + `startup` 잠금 자동 해제
  - `12s / max_disp < 0.45 m` 포켓 진동 감지
  - **무한 루프 불가 1회전 DAG 복구** (`clearing → retry → 최대 1회 BackUp(0.22m, 후방 LiDAR 검증) → 최대 1회 열린 방향 Spin/DriveOnHeading`)

---

## 5. 실물 보드 실행 & 주행 절차

### ① 실물 보드 서버 실행 (`osp-jazzy` 기준)
```bash
cd /home/ubuntu/simul
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=4
python3 -u dashboard/robot_board.py \
  --domain 4 \
  --host 0.0.0.0 \
  --port 8767 \
  --enable-control \
  --control-workspace /home/ubuntu/face_intent_flow_v4r2_ws
```
*(보드 메뉴 등록: `dashboard/robot_board_control.py`에 `("mixed74-fast-sector", "mixed74_fast_sector_ws", "Mixed v1.5.2.74s · 고속 섹터 스캔 (연속회전·중복억제)")` 추가)*

### ② 브라우저에서 주행 시작
1. 브라우저에서 `http://<제어PC_또는_VM_IP>:8767/` 접속 (예: `http://192.168.252.2:8767/`)
2. 정책 드롭다운에서 최상단 **`Mixed v1.5.2.74s · 고속 섹터 스캔 (연속회전·중복억제)`** 선택
3. 로봇 도킹 해제 상태·주변 안전 확인 후 **Prepare → Start** 클릭
4. 로그(`console.log`)에 `[robot_session] camera selected: rgb=/oakd/rgb/image_raw/compressed info=/oakd/rgb/camera_info`가 찍혔는지 확인 (720p 정상 연결 확인)

---

## 6. 실물 트러블슈팅 체크리스트

1. **카메라가 `360×360` 프리뷰로 잡힐 때**
   - `robot_session.py` 3.0초 대기 패치가 적용됐는지 확인하고, 로봇 Pi 4에서 `/oakd/rgb/image_raw/compressed`와 `/oakd/rgb/camera_info`가 발행 중인지 `ros2 topic hz`로 확인.
2. **Mac + Multipass VM 사용 시 USB-LAN 브리지 에러 (`unsupported ifname 'en5'`)**
   - USB 이더넷 어댑터 포트 번호가 재부팅 후 `en5 → en8` 등으로 바뀔 수 있음 → `ifconfig`로 새 인터페이스명 확인 후 `/var/root/Library/Application Support/multipassd/qemu/multipassd-vm-instances.json`의 브리지 인터페이스명 수정 후 `multipassd` 재시작.
3. **디스크 용량 확인 (`rosbag` 누적 주의)**
   - 실물 주행 1회당 rosbag이 `0.6~1.9 GB` 쌓이므로, 주행 전 `df -h /`로 최소 **5 GB 이상** 여유 공간 확보 필수!
