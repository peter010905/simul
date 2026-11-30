# Mixed v1.5.2.72 벽 커버리지와 재관찰

부모는 2026-11-30_mixed_71_relook의 **v1.5.2.71.2**다. 전방 RGB, 촬영 시점 TF, 속도, LiDAR, SLAM과 Nav2 costmap으로 관측점을 정한다. 출발 방향·마커 ID·방 좌표는 입력하지 않는다. 같은 seed를 비교할 때는 독립 평가기가 해당 seed의 시작 자세를 재사용한다.

## 설치와 카메라

ROS Jazzy에서 아래 명령으로 새 디렉터리에 설치한다. 설치기는 부모 manifest와 변경 대상 소스의 SHA-256을 대조하고, 패치 후 결과 해시까지 검증한다.

    python3 install.py /path/to/stage-71-2 /path/to/mixed72
    cd /path/to/mixed72
    source /opt/ros/jazzy/setup.bash
    colcon build --symlink-install
    source install/local_setup.bash

- **Gazebo**는 부모의 robot.launch.py와 격리 조건을 계승한다. config/gazebo72.yaml의 wall_front_snap과 peek_enabled는 개별 설정할 수 있다. 비교 평가는 기존 trial runner를 사용한다.
- **TurtleBot4**는 설치기에 --hardware 옵션을 주고 별도 경로에 설치한다. 이 프로파일은 고해상도에서 실제 도안을 식별했지만 환산 크기가 5px 미만인 경우에도 방위만 보관한다. 즉시 이동·등록으로 승격하지 않는다. 설치된 hardware72.launch.py에서 config/physical72.yaml을 읽는다. 동일 워크스페이스의 frozen-config/policy.json을 policy_file에, nav2_override.yaml을 nav2_params에 전달한다. RGB 기본 토픽은 oakd/rgb/image_raw/compressed, 보정값은 oakd/rgb/camera_info다. 640×480 원본 영상은 rgb_compressed:=false와 실제 RGB·CameraInfo 토픽을 지정한다. 두 토픽의 영상 치수가 일치해야 한다.
- **OAK-D 드라이버**에는 config/oakd72.yaml을 별도로 적용한다. 1920×1080 센서 출력에서 ISP 2/3 스케일로 1280×720, 5fps, MJPEG 품질 85, 자동노출 상한 9ms를 요청한다. AF 렌즈에서만 rgb.r_set_man_focus와 보정된 rgb.r_focus 값을 설정한다. 설치된 드라이버에서 실제 적용된 해상도·노출과 프레임 주기는 실기 검증 항목이다. [Luxonis 파라미터 문서](https://docs.luxonis.com/software-v3/depthai/ros/parameters)
- **SLAM** 파일의 SHA-256은 f014705463cdb13688294b5db57a2b3001ca1b9ee199f9a7f0de82283931a101이다. scan_buffer_size=30, max_laser_range=12.0, minimum_travel_distance=0.12, minimum_travel_heading=0.10을 그대로 유지한다. 부모 주행의 SLAM 위치 오차와 이 후보의 마커 좌표 오차는 별도 측정값이다.

## 주행 결정

| 상황 | 동작과 판단 근거 |
|---|---|
| 작은 코드가 보임 | 짧은 변을 250px 폭 기준으로 환산한다. 프레임 주기는 노출 스탬프 차이의 EMA로 구한다. 일관성 창은 max(0.85, 5.5/max(fps,2))초이고 관측자 이동 허용치는 10fps에서 0.25m, 5fps에서 0.35m다. |
| 두 프레임에서 도안이 맞음 | 동일 ID의 odom 방위 차가 0.06rad 이하면 Strong 후보가 된다. 확인된 마커 접근과 위험 복구는 유지하고 일반 주행은 재계획할 수 있다. 연결된 안전 경로가 있어야 발행한다. |
| OpenCV에서 같은 ID가 반복됨 | 3개 프레임의 쌍별 방위 차가 0.05rad 이내면 Soft 후보가 된다. Soft 발행은 미션당 3회, 10px 미만 일반 Relook은 ID별 1회·총 4회이며 같은 방향 ±0.20rad를 중복 처리한다. 단발 관측도 원점·방위를 보관한다. |
| 관찰점 도착 | Nav2 성공 후 0속도를 명령하고 max(0.35,2.5/max(fps,2))초 기다린다. 저속 새 프레임 두 장을 기다리는 추가 시간은 최대 1초다. 미검출 시 도착 방향 기준 −18°, +18°로 돌고 각 위치에서 0.35초 이상 정지한다. 회전은 충돌 검사가 있는 Nav2 Spin을 사용한다. |
| 외벽과 기둥 탐색 | 점유 연결요소의 표면과 법선을 0.25m 셀에 저장한다. 촬영 거리 2.2m 이내, 시야·입사각 45° 이내, 개방 시선, 회전 속도 0.25rad/s 이하여야 관측 처리한다. 1.6~1.9m 정면 관측점에서 costmap 0·이격 0.40m 이상·연결 경로를 검사하고 장애물 앞에서는 거리와 방향을 바꿔 검사한다. |
| 벽 순회 종료 | 도달 가능한 외벽·기둥 셀 중 85%를 관측하거나, 다른 자세와 인접 연결 구간까지 검사한 뒤 이어지는 경유점이 없거나, 240초에 도달하면 내부 탐색으로 전환한다. 45° 이상 꺾이는 곳에서는 가까운 미관측 옆면을 우선한다. 이후에도 벽과 상자 미관측 면의 이득을 이동·회전 예상시간으로 나눠 비교한다. |
| 의자·책상 배치 변화 | 연결 범위 0.30m 이상은 표면, 0.25m 미만은 주변 0.50m 내 작은 점군 수로 나눈다. 이웃 0~1개는 고립 다리, 3개 이상은 밀집 의자다. 이웃 2개 또는 0.25~0.30m인 경우에도 점유 장애물은 유지한다. 의자 점군을 반경 0.40m closing으로 묶고 두 Nav2 costmap의 마스크를 갱신한다. 다리 기억 TTL은 2.5초이고 0으로 끌 수 있다. 0.5m 이내에서 두 스캔 연속 사라진 다리는 먼저 소거한다. |
| 420초 이후에도 등록이 3개 미만 | 보관 방위에서 현재 지도의 첫 표면을 찾고 1.5m 이내 정지 확인할 관측점을 우선한다. 벽·상자도 1.4m 기준으로 다시 판정한다. 관찰점 이동에서 7초간 진전이 없으면 목표를 취소하고 기존 60초 실패 제외를 적용한다. |

등록은 기존 도안·거리·시간 합의·ID 검사를 사용한다. 최종 좌표를 보정할 때는 기존 인라이어 3개·서로 다른 SLAM 노드 3개 조건을 먼저 만족해야 한다. 그 안에서 정지 관측에 가중치 2를 준다.

## 재현과 판정

- 지정 회귀 및 관련 검출·좌표 테스트와 신규 정책 테스트는 **49/49** 통과했다. 별도로 동결 워크스페이스 전체 404개를 실행한 결과 부모·후보 모두 **372 통과, 32 실패**였고 실패한 테스트 이름 집합이 같았다.
- 3801 부모 주행의 299~303초 구간에서 ID 154는 300.136초에 첫 도안 일치, 300.336초에 Strong이 된다. 301.436초와 301.536초 프레임은 도안 검사에서 탈락한다. 재생은 기록된 로봇 자세로 카메라 방위를 근사한다. 이동과 근접 등록은 폐루프 평가 대상이다. [프레임별 기록](encounter_3801.json)
- 부모 주행 12회의 JPEG 50,016장을 비교했다. 엄격 인식 경로에 들어간 ID와 모서리 좌표는 프레임별로 모두 같았다. 장면에 없는 ID도 Strong 3건, Soft 10건에서 재관찰 문턱을 넘었다(주행·ID·단계별 집계). 원래 로그의 오등록은 0건이다. JPEG에는 동기화된 거리·TF 전체가 없어 새 주행의 오등록률은 따로 측정한다. [주행별 재생 결과](archive_replay.json)
- 실제 04:06 주행은 .67에서 ID 2만 저장했다. 고해상도 프로파일을 저장된 RGB·보정값·노출 시점 TF로 재생했다. 총 3,024프레임에서 ID 7은 5px 미만의 도안 일치 6프레임이 보관됐다. 원래 주행에서 관측했던 ID 7의 원거리 방향을 회수한 결과이며, 실제 근접 등록 여부는 새 실물 주행이 필요하다. 고해상도 프로파일은 관련 테스트 50/50 통과다. [실물 로그 재생](physical_0406_replay.json)
- 독립 평가 기준은 3개 ID, 등록 후 1.5m 접근, 온보드 근접 RGB, 최대 최종 좌표 오차 0.25m, 오등록·범퍼 0회, 600초 제한이다. score_episode.py는 종료 시 독립 judge 결과와 저장 CSV를 함께 검토한다. [측정 결과](results.json)

빌드된 후보 환경에서 다음 명령을 실행한다.

    python3 -m pytest -q /path/to/candidate/test_wall_recovery.py
    python3 /path/to/candidate/replay.py /path/to/parent/marker_pair.py /path/to/archived-run --first 299 --last 303
    python3 /path/to/candidate/score_episode.py /path/to/finished-run
