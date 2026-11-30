# 3802 장시간 정지와 Gazebo 복구 후보

기준 .72.2는 고정 시드 3802 한 차례를 222.51초에 strict 3/3으로 완주했다. Gazebo 후진 성공 뒤 대기만 1초에서 0초로 바꾼 후보는 별도 주행에서 600초에 0/3으로 종료했다. 전체 Freeze는 551.56초(91.93%), 최대 NavigateToPose 공백은 28.67초였다. 이 주행에서는 Nav2 BackUp이 실행되지 않았다. 후진 뒤 대기를 줄인 것이 정지 원인이라는 근거는 없다. [독립 채점 결과](failed-parent-3802.json)

로봇은 52.9초부터 마지막 자세까지 월드 좌표 (−3.57, 3.09)m에 머물렀다. 로봇의 지도 셀은 free였고 가장 가까운 Occupied 셀까지 거리는 0.206m였다. 로봇 셀의 전역·지역 비용은 각각 93, 76이었다. 기존 `Mission.open_escape()`는 LiDAR ±15° 구간에서 최소 거리가 가장 큰 방향을 골라 0.6m 앞 좌표를 발행했다. Nav2 로그에 지도 좌표 (−52.69, 19.21)m로 향하는 동일한 계획 실패가 24회 기록됐다. NavFn은 potential을 계산한 다음 경로를 추출하는 단계에서 실패했다.

## 변경 사항과 동작 검증

- 복구 목표는 LiDAR와 로봇 기준 좌표로 변환한 전역·지역 비용지도를 함께 사용한다. 두 비용지도 모두 끝점은 비용 0, 통로는 기존 이동 가능 비용 0~98이어야 한다. 입력이 오래되거나 비용과 스캔 통과 여부가 불명확하면 그 후보를 제외한다.
- 남은 후보 중 통로 비용이 낮은 방향을 선택한다. 같은 자리에서 보낸 복구점 주변 0.24m를 기록하고, 로봇이 0.30m 벗어나거나 해당 통로의 비용이 뚜렷이 개선될 때 재시도한다. 일반 탐색은 기존 NavFn을 쓴다. 복구 전용 BT는 SmacPlanner2D `RecoveryGrid`로 경로를 구하고 기존 `FollowPath` MPPI로 추종한다.
- 실패 시점에서 채집한 전역 **원시** 비용지도와 시작 자세를 동일하게 사용해 Jazzy의 두 플래너를 실행했다. 원래 목표와 대안 4곳 모두 NavFn이 경로를 추출하지 못했다. SmacPlanner2D는 네 대안 각각에서 자세 13개로 구성된 경로를 반환했다. [입력 지문과 각 목표의 결과](grid-replay.json)
- 같은 SDF 월드에서 실패 당시의 위치와 방향으로 로봇을 다시 생성했다. 기록된 센서 입력으로 고른 첫 후보의 상대 방향을 당시의 실제 주행 방향에 맞춰 새 지도에 변환했다. 복구 BT와 실시간 MPPI를 통해 Nav2가 4.28초에 도착 성공을 반환했다. 월드 자세에서 측정한 순이동은 0.581m였고 범퍼 접촉은 0회였다. 이 시험은 단일 복구 동작을 검사한다. [실제 자세와 동작 결과](gazebo-probe.json)

## 같은 월드에서 전체 미션 재검증

| 3802 주행 | strict | 종료 | Freeze | 최대 NavigateToPose 공백 | 범퍼 |
|---|---|---:|---:|---:|---:|
| 후진 대기 0초 부모 | 0/3 | 600.00초 | 91.93% | 28.67초 | 0 |
| 복구 수정 후보 | 3/3 | 257.68초 | 13.88% | 4.45초 | 0 |

두 주행은 동일 SDF와 원래 출발 자세를 썼다. 수정 후보는 오등록 0건, 저장 좌표 최대 오차 3.84cm로 기존 strict와 등록 이후 원본 자세 검산을 모두 통과했다. 전체 재시험에서 복구 분기 발행은 0회였다. 따라서 이 두 실행의 시간 차이로 복구의 효과를 추정할 수 없다. 실제 실패 자세에서 복구 행동의 도착 성공과 순이동은 위의 별도 시험에서 확인했다. [전체 재시험의 독립 채점](result-3802.json)

복구·동작 회귀 17개와 반복 평가기의 후보 판정 테스트 4개가 통과했다. 전체 패키지는 372개 통과, 32개 실패였고 실패 목록은 동결한 .72.2와 일치했다.

## 설치와 재생

`stage.py`는 별도의 새 워크스페이스를 만들며 기준 .72.2 또는 실패한 `backup0-yaw0` 부모의 소스와 .71.2 SLAM 지문을 검증한다. 설치 후 Gazebo·Jazzy 환경에서 빌드한다.

```bash
python3 stage.py PARENT NEW
cd NEW
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select osp_mission
source install/setup.bash
python3 -m pytest /path/to/candidate/test_escape.py
```

원시 입력은 평가 VM의 `~/mixed722-rotation/failed-3802-live-inputs.npz`와 `~/mixed722-rotation/navfn_raw.npz`에 보존한다. 후보 디렉터리에서 별도 ROS 도메인으로 플래너를 재생한다.

```bash
cmake -S replay -B /tmp/escape-plugin-check
cmake --build /tmp/escape-plugin-check
ROS_DOMAIN_ID=171 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 replay/check.py \
    ~/mixed722-rotation/failed-3802-live-inputs.npz ~/mixed722-rotation/navfn_raw.npz \
    /tmp/escape-plugin-check/replay_navfn
```

격리 행동 시험에는 `probe/sitecustomize.py`와 `probe/run.sh`를 사용했다. 이 어댑터는 별도 `adapter` 폴더에 두고 진단 프로세스에서만 활성화한다. 원래 출발점의 600초 평가와 정책 설치 파일에는 어댑터가 포함되지 않는다.
