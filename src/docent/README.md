# docent_robot — 커스텀 도슨트 로봇 + 박물관 월드 (시뮬레이션 전용)

원통형 몸체, 양옆 구동 바퀴 2개, 전면 카메라, 2D 라이다, 상단 패널(외형 전용)을 가진 로봇과
12 m × 9 m 박물관 홀 월드. 대상: ROS 2 Lyrical, Gazebo Jetty, Nav2.

> **검증 상태 (2026-11-10)**
> - 화면에서 확인: Gazebo에서 월드·로봇·텔레옵, SLAM 지도 작성, Nav2 주행
> - headless 통합 시험으로 확인(`tools/run_tour_test.sh`): 작품 순회, 관람객 대응, 취소
> - 아직 확인하지 않음: 새 정차 위치를 GUI에서 눈으로 확인, 카메라 영상

## 구성
| 경로 | 내용 |
|---|---|
| `models/docent/model.sdf` | 로봇 (몸체 r=0.18 m, 바퀴 r=0.10 m·폭 0.08 m·간격 0.40 m, 캐스터 r=0.05 m 2개, 라이다, 카메라, 패널, 전체 키 1.0 m) |
| `worlds/museum.sdf` | 박물관 홀 (벽, 입구 1.5 m, 중앙 섬, 전시대 5, 벤치 2, 전시 표지, 바닥 정차점 표식) |
| `config/bridge.yaml` | Gazebo ↔ ROS 토픽 연결 (`/cmd_vel /odom /tf /scan /camera/image_raw /clock ...`) |
| `config/slam_toolbox.yaml` | 지도 작성 설정 |
| `launch/sim.launch.py` | 월드 + 로봇 생성 + 브리지 + 센서 TF |
| `launch/slam.launch.py`, `launch/nav.launch.py` | 지도 작성 / 저장한 지도로 Nav2 (관람 띠 키프아웃 기본 켜짐) |
| `maps/museum_map.*` | 저장한 지도 (지도 좌표 = 월드 좌표 + (3.5, 3.2)) |
| `maps/keepout_mask.*` | 관람 띠 진입 금지 마스크 |
| `tools/generate_assets.py` | **단일 원천.** 치수·정차점 상수만 고치고 다시 실행하면 SDF, `exhibits.yaml`, `tour.yaml`, 키프아웃 마스크가 갱신됨 |
| `tools/validate_assets.py` | 정적 검증 (통로, 도달성, 정차점과 장애물·관람 띠 간격) |
| `tools/make_nav2_params.py` | Nav2 기본 파라미터를 복사해 robot_radius 0.27 등으로 수정 |
| `tools/run_tour_test.sh` | headless 통합 시험 (Gazebo 서버 + Nav2 + `tour_node`, 격리 도메인) |
| `data/exhibits.yaml` | 전시 데이터 (월드 좌표, 정차점, 관람 띠) |
| `data/tour.yaml` | 순회 지점과 순서 (지도 좌표, 1순위·2순위 정차점) |
| `docent_robot/tour_*.py` | 작품 순회 노드 |
| `tests/test_tour_logic.py` | 순회 로직 단위 시험 |

## 빌드
```bash
cd ~/dosont_ws                 # 패키지 위치: src/docent
colcon build --symlink-install --packages-select docent_robot
source install/setup.bash
```

## 실행 순서
1. **월드 + 로봇**: `ros2 launch docent_robot sim.launch.py`
2. **키보드 조종**: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
3. **지도 작성**: `ros2 launch docent_robot slam.launch.py` → 월드를 한 바퀴 돈 뒤
   `ros2 run nav2_map_server map_saver_cli -f ~/museum_map` (확장자 없이)
4. **Nav2 파라미터 만들기**: `python3 tools/make_nav2_params.py` → `~/nav2_params_docent.yaml`
5. **Nav2 실행**: sim을 다시 켠 상태에서
   `ros2 launch docent_robot nav.launch.py map:=$HOME/museum_map.yaml params_file:=$HOME/nav2_params_docent.yaml`
   (관람 띠 키프아웃이 기본으로 켜진다. 끄기: `use_keepout_zones:=False`)
   → RViz(`ros2 launch nav2_bringup rviz_launch.py`)에서 2D Pose Estimate로 위치 지정
6. **좌표 확정**: Publish Point로 전시 지점을 찍어 `/clicked_point` 값을 `data/exhibits.yaml` 에 기록

TurtleBot3는 "Nav2 주행 확인용"으로만 쓰고, 이후 작업은 이 로봇으로 한다.

## 작품 순회 노드 (`tour_node`)

`data/tour.yaml` 의 지점을 순서대로 방문한다 (기본: 입구 → E1 → E2 → E3 → E4 → E5 → 입구 → HOME). 각 지점에서 `dwell_sec` 머문다.

```bash
# Gazebo → Nav2 → RViz 를 켜고 2D Pose Estimate 로 초기 위치를 지정한 뒤
ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true
ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true -p dwell_sec:=3.0 -p clear_wait_sec:=5.0
```

### 정차 자리와 관람객 대응
작품은 건너뛰지 않는다. 정차점은 전시대 **옆**이고, 작품 앞 관람 띠는 키프아웃이라 로봇이 들어가지 않는다.

1. **1순위 자리**(순회 방향에서 먼저 닿는 쪽 옆)로 간다. 1.5 m 안에서 그 자리에 사람이 보이면 멈춘다.
2. 비켜 달라고 요청(`/tour/say`)하고 최대 10초 기다린다. 비켜 주면 1순위 자리로 간다.
3. 비켜 주지 않으면 **2순위 자리**(반대편 옆)로 간다.
4. 2순위도 막혔으면 1순위 근처의 **여유 있는 빈자리**로 간다.
5. 설 수 있는 자리가 하나도 없을 때만 건너뛴다(SKIPPED).

자리에 사람이 있는지는 Nav2 전역 비용지도(`/global_costmap/costmap`)로 판단한다.

### 인터페이스
| 이름 | 종류 | 설명 |
|---|---|---|
| `/tour/status` | `std_msgs/String` 발행 | MOVING / ARRIVED / FAILED / SKIPPED / CANCELED / DONE, 자리 찾기: BLOCKED / APPROACH / ASK_CLEAR / CLEARED / NOT_CLEARED / ALT_STAND / NEARBY_FREE |
| `/tour/say` | `std_msgs/String` 발행 | 관람객에게 할 말 (음성 합성·패널이 구독할 자리) |
| `/tour/cancel` | `std_srvs/Trigger` 서비스 | 이동을 취소하고 순회를 끝낸다 |
| `/global_costmap/costmap` | `nav_msgs/OccupancyGrid` 구독 | 정차 자리 판단 |

### 파라미터
| 이름 | 기본값 | 뜻 |
|---|---|---|
| `tour_file` | `share/docent_robot/data/tour.yaml` | 순회 데이터 |
| `dwell_sec` | 5.0 | 도착 후 머무는 시간(초) |
| `max_retries` | 1 | 막힘이 아닌 이동 실패 시 재시도 횟수 |
| `clear_wait_sec` | 10.0 | 비켜 달라고 한 뒤 기다리는 시간(초) |
| `near_dist` | 1.5 | 이 거리(m) 안에서 자리가 막혀 있으면 멈추고 요청 |
| `nearby_max_cost` | 30 | 근처 빈자리로 고를 칸의 최대 비용(0~98, 낮을수록 넓은 곳) |

종료 코드: 0 = 완주, 2 = 취소 또는 건너뛴 지점 있음, 130 = Ctrl+C.

### 구조와 시험
- `tour_plan.py`: 데이터·후보 자리·비용지도 조회 (ROS 없음)
- `tour_runner.py`: 순회 규칙 (ROS 없음, 내비게이터를 인자로 받음)
- `tour_node.py`: Nav2 연동
- 확장 자리: 도착 시 호출되는 `on_arrive(stop)` 에 전시 요약과 질문 응답이 붙는다.
- 단위 시험 (ROS 없이): `python3 -m pytest -q tests`
- 통합 시험 (headless): `tools/run_tour_test.sh`. 관람객 배치·비켜 주기·취소는 파일 머리 주석 참고.
- 정차점 좌표를 바꾸려면 `tools/generate_assets.py` 상수를 고치고 다시 실행한다. `tour.yaml` 을 직접 고치지 않는다.

## 처음 실행 시 확인할 것 (Lyrical/Jetty에서 달라질 수 있는 부분)
- [x] 월드가 열리고 로봇이 HOME(-3.5, -3.2)에 서 있다. 로봇이 땅에 박히거나 튀지 않는다
- [ ] `ros2 topic list` 에 `/scan /odom /camera/image_raw /cmd_vel /tf` 가 있다
- [ ] `ros2 topic echo /scan --once` 의 `header.frame_id` 가 `lidar_link`, 카메라는 `camera_link`
      (다르면 `model.sdf` 의 `gz_frame_id` 가 이 버전에서 안 먹는 것 → 알려 주기)
- [x] `ros2 run tf2_tools view_frames` : `odom → base_link → lidar_link / camera_link` 가 이어진다
- [x] 키보드 조종 시 로봇이 움직이고 `/odom` 이 변한다 (`/clock` 이 나오는지도)
- [ ] RViz에서 LaserScan이 벽과 맞고, 로봇 자신(기둥/패널)이 스캔에 점으로 찍히지 않는다
- [ ] 카메라 영상이 보이고 전시대의 색 표지·막대(번호)가 보인다
- [ ] 플러그인 로드 오류(`gz-sim-...-system`)가 터미널에 뜨지 않는다

## 설계 메모
- `base_link` 원점 = 바퀴 축 중심. 외곽 반경 약 0.26 m(바퀴 모서리 기준) → Nav2 `robot_radius: 0.27`. 바퀴 축은 지면에서 0.10 m.
- 라이다는 월드 높이 약 0.39 m. 패널·기둥은 이 평면 위/안쪽(0.2 m 미만)에 있어 스캔에서 제외된다
  (`LIDAR_MIN=0.2`). Gazebo 라이다는 충돌 형상이 아니라 **보이는 형상**을 쏘므로 패널 같은 외형도 찍힐 수 있다.
- 전시 표지는 라이다 평면보다 높은(0.47 m 이상) 전시대 앞면에 붙였다. 카메라 시야에 들어오게 하기 위해 벽 위쪽이 아니라 전시대 앞면에 둔다.
- 휠 TF(`base_link → wheel`)는 발행하지 않는다 (RViz에서 바퀴가 안 보이는 것은 정상). 필요하면 robot_state_publisher 추가.
- 정차점은 전시대 옆: 앞으로 `진열장 반깊이 + 0.25 m`, 옆으로 `진열장 반길이 + 로봇 반경 0.27 + 여유 0.20 m`. 방향은 관람 띠 가운데.
- 관람 띠: 전시대 앞면에서 1.2 m, 폭은 진열장 길이. 키프아웃 칸은 부풀리지 않으므로 로봇 몸 가장자리가 띠 가장자리를 최대 0.27 m 스칠 수 있다.
- 벤치 사이 0.4 m는 막다른 틈이라 경로에 쓰이지 않는다.
