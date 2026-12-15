# Mixed v1.5.2.74s · Champion 고속 섹터 스캔 정책 패키지 (`v10b → v17b`)

TurtleBot4(실물 OAK-D `1280×720 @ 10 fps` 및 Gazebo 시뮬레이션)용 범용 ArUco 마커 탐색 정책 **최종 끝판왕 누적본(`1.5.2.74s-fast-sector-v17b`)** 입니다.
특정 맵 암기·학습 없이 **100% 일반화된 기하학·광학·탐색·안전 복구 개선**만으로 **현실 강의실 32시드 `32 / 32 (100%)` 통과, 충돌 `0`회, 평균 `4분 44초`**를 달성했습니다.

---

## 1. 최종 검증 성적 (`benchmarks/summary_v17b_clean32.json`)

- **32-시드 현실 강의실 벤치마크 (`640×480 @ 10 fps`, 양옆 의자 벽 24개 + 개방형 8개)**
  - **통과율**: **`32 / 32` (`100.0%`)**
  - **총 충돌 횟수(`bumper_events`)**: **`0회`** (32회 연속 무충돌, 누적 주행 `1,654 m`)
  - **후진 탈출(`bak`) / 액션 타임아웃(`to`) / 멈춤**: **`0회 / 0회 / 0회`**
  - **평균 소요 시간**: **`284.3초` (`4분 44초`)** *(최소 `67.6초`, 최대 `472.0초` — 전 시드 10분 제한 대비 2분 이상 여유)*
  - **평균 주행 거리**: **`51.7 m`** / **평균 정지 시간**: **`93.7초`**
  - **마커 위치 오차**: 중앙값 **`3.2 cm`** (`1.3 ~ 10.0 cm`), 오탐 ID `0`건
- **단위 테스트**: **`22 / 22` 통과** (`test_fast_sector.py` 17/17 + `test_reacquisition_runtime.py` 5/5)

---

## 2. 버전별 핵심 개선 이력 (`v10b → v17b`)

- **`v10b`**: 2D LiDAR 의자/책상 다리 점 노이즈 필터(`>= 18셀`, `2×2` opening), 낮은 장애물 `apparent_size_m` 필터.
- **`v11`**: 확정 마커 SLAM 드리프트 근접 재앵커링(`confirmed_close_reanchor`, 1.5m 이내 4프레임 합의) + `robot_session.py` 720p 대기 `3.0s` 패치.
- **`v12`**: 소형 8~12 cm 마커 대응(`apparent_size_m >= 0.045m`), 박스 4면 법선 중복 제거, 막힌 포켓 차단(`1.15m / 75s`), 정체 취소 `6.5s`.
- **`v13`**: `RegulatedPurePursuit` 개활지 주행 가속(`0.25 → 0.36 m/s`, `0.50 → 0.65 rad/s`; 스캔 회전 `0.45 rad/s` & `collision_monitor.min_points: 6` 유지).
- **`v14/v15`**: `WallCoverageMap` 평면 피팅 통과(`owner >= 0`) 독립 다면 박스 `3.5×` 우선 가중치 + 의자 벽 돌출부 오탐 차단.
- **`v16/v16b/v16c`**: 실물 의자 다리 앞 1분 정체 & 마커 1개 후 멈춤 완벽 해결 — `connected_nav_near_start(0.24m)`, `note_no_plan()`, MPPI `status==6` abort 추적, `startup` 자동 해제, `12s / max_disp < 0.45m` 진동 감지, **무한 루프 불가 1회전 DAG 복구** (`clearing → retry → max-1 BackUp(0.22m, 후방 LiDAR 검증) → max-1 Spin/DriveOnHeading`).
- **`v16d`**: 개방형 유리벽 `frontier` 360° 헛회전 제거 (모든 guard 모드 도착 시 실시간 `unseen_sector` 통일 + `frontier` 간격 `2.60m`).
- **`v17b` (최종 끝판왕)**:
  1. `Stage 1` 개활지 허브 스윕 + 완만한 볼록 거리 비용 `travel/0.34 × (1 + travel/12.0)` 결합 → `10~16m` 방 횡단 왕복 억제와 빠른 탐색 속도 양립.
  2. **계획-관측 광학 정합 & 2프레임 확인**: 계획(`0.50m..R`, `≤45°`) ⊂ 관측 인정(`0.42m..R+0.15`, `≤47°`, `|ω|≤0.50`, 10fps `≥2프레임`) → 스쳐 지나가며 마커를 놓치고 "이미 본 벽" 처리하는 문제 차단.
  3. **온디맨드 평면 전용 `fallback`**: 미관측 표면을 모두 끝냈을 때만 자동 진입하며, 이미 본 의자 다리 대신 평면 벽·박스(`owner ≥ 0`)만 2시점 재탐색.
  4. **계층형 평면 박스 가중치**: 비평면(`owner < 0`) 항상 `1.0×`, 다면 평면 박스(`≥70°`, `4~28빈`) `3.5×`, 소형 1면 평면(`3~14빈`, `≤1.2m`) `2.0×`.
  5. **`cover()` `guard_dists < 0.45m` 하드 중복 차단**: 제자리 반복(`turns=[]`) 루프 원천 차단.

---

## 3. 빠른 적용 및 검증 방법

자세한 실물 네트워크·OAK-D 720p·보드 실행 절차는 동봉된 **`../../docs/REAL_ROBOT_SETUP_GUIDE.md`**를 참고하세요.

```bash
python3 mixed74_fast_sector_v10_to_v17b/policy/apply_fast_sector.py --in-place /home/ubuntu/mixed74_fast_sector_ws
source /opt/ros/jazzy/setup.bash
cd /home/ubuntu/mixed74_fast_sector_ws && colcon build --packages-select osp_mission
source /home/ubuntu/mixed74_fast_sector_ws/install/setup.bash
PYTHONPATH="mixed74_fast_sector_v10_to_v17b/policy:$PYTHONPATH" python3 -m unittest -v mixed74_fast_sector_v10_to_v17b/policy/test_fast_sector.py
```
