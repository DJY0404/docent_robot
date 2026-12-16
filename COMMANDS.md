# 실행 명령어 모음

> 도슨트 로봇(`~/dosont_ws`, 패키지 `docent_robot`)을 실행할 때 쓰는 명령을 한곳에 모았다.
> 각 명령은 **새 터미널**에서 실행한다고 가정한다. 터미널마다 먼저 0번을 실행한다.
> 문제의 원인과 해결 과정은 `TROUBLESHOOTING.md`에 자세히 있다.

---

## 0. 터미널 준비 (터미널마다 매번)

```bash
source /opt/ros/lyrical/setup.bash
source ~/dosont_ws/install/setup.bash
```

---

## 1. 빌드

```bash
cd ~/dosont_ws
colcon build --symlink-install --packages-select docent_robot
source install/setup.bash
```

- 파이썬 코드만 고쳤고 `--symlink-install`로 빌드해 두었다면 다시 빌드하지 않아도 된다.
- `setup.py`, `launch/`, `data/`, `maps/`를 고쳤으면 다시 빌드한다.

---

## 2. 기본 실행: 시뮬레이션 + Nav2 + 순회

**터미널을 4개 연다. 순서대로 실행한다.** 기존 Gazebo·Nav2 프로세스는 모두 끄고 시작한다.

### 터미널 1: Gazebo (월드 + 로봇 + 브리지)
```bash
ros2 launch docent_robot sim.launch.py
```
- 로봇 시작 위치 바꾸기: `ros2 launch docent_robot sim.launch.py x:=0.0 y:=-3.4 yaw:=1.5708`
- 기본값 HOME = 월드 좌표 (-3.5, -3.2, 0)

### 터미널 2: Nav2 (저장한 지도 + 관람 띠 키프아웃)
```bash
ros2 launch docent_robot nav.launch.py map:=$HOME/dosont_ws/src/docent/maps/museum_map.yaml params_file:=$HOME/nav2_params_docent.yaml
```
- 키프아웃 끄기: 명령 끝에 `use_keepout_zones:=False`를 붙인다.

### 터미널 3: RViz
```bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true
```
- 로봇이 HOME에서 시작했다면 **초기 위치를 지정하지 않아도 된다.** AMCL이 HOME = 지도 원점 (0, 0, 0)으로 자동 설정한다(`make_nav2_params.py`).
- 로봇을 다른 곳에서 시작했거나 위치가 어긋나 보이면, RViz 툴바의 **2D Pose Estimate**로 바로잡는다. Nav2가 켜진 뒤 언제 해도 된다.
- 라이다 점이 지도 벽과 겹치면 정상이다.
- 2D Pose Estimate가 안 되면 아래 명령으로 위치를 직접 보낸다.
```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}"
```

### 터미널 4: 작품 순회
```bash
ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true
```
파라미터를 바꿔 실행하는 예시:
```bash
ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true -p dwell_sec:=3.0 -p clear_wait_sec:=5.0
```

| 파라미터 | 기본값 | 뜻 |
|---|---|---|
| `dwell_sec` | 5.0 | 도착 후 머무는 시간(초) |
| `max_retries` | 1 | 이동 실패 시 재시도 횟수 |
| `clear_wait_sec` | 10.0 | 비켜 달라고 한 뒤 기다리는 시간(초) |
| `near_dist` | 1.5 | 이 거리(m) 안에서 자리가 막혀 있으면 멈추고 요청 |
| `nearby_max_cost` | 30 | 근처 빈자리로 고를 칸의 최대 비용 (낮을수록 넓은 곳) |
| `tour_file` | 패키지의 `data/tour.yaml` | 순회 데이터 파일 |

---

---

## 2-1. 호출 실행: 관람객이 부르면 그 작품으로 이동

터미널 1~3(Gazebo, Nav2, RViz)은 2장과 같다. 터미널 4만 `tour_node` 대신 `call_node`를 켠다.

### 터미널 4: 호출 노드
```bash
ros2 run docent_robot call_node --ros-args -p use_sim_time:=true -r /call/request:=/clicked_point
```
- `-r /call/request:=/clicked_point`: RViz **Publish Point**로 클릭한 위치를 호출로 받는다.
- `max_dist`(기본 1.5 m): 클릭한 위치가 작품에서 이 거리 안이어야 그 작품 호출로 본다.

### 호출하기
RViz 툴바 **Publish Point** → 작품 앞(관람 띠 근처)을 클릭한다. 툴바에 없으면 오른쪽 끝 `+`로 추가한다.

### 확인·조작 (새 터미널)
```bash
ros2 topic echo /call/status     # QUEUED / REJECTED / MOVING / ARRIVED / CALL_CANCELED ...
```
```bash
ros2 topic echo /call/say        # 도착 인사, 비켜 달라는 말
```
```bash
ros2 service call /call/cancel std_srvs/srv/Trigger    # 이동 취소 + 대기열 비우기 → HOME 복귀
```

| 상태 | 뜻 |
|---|---|
| `QUEUED E3` | 대기열에 들어감 |
| `REJECTED not_near_exhibit` | 클릭한 곳 근처에 작품이 없음 |
| `REJECTED duplicate E3` | 이미 대기 중이거나 가는 중인 작품 |
| `CALL_CANCELED` | 취소 처리 끝 (대기열 비움) |

동작: 대기열 순서대로 작품에 가서 인사하고 `dwell_sec` 동안 머문다. 대기열이 비면 HOME으로 돌아간다(인사·대기 없음). HOME으로 가는 중에 호출이 오면 멈추고 그 작품으로 간다.
## 3. 순회 중 확인·조작 (새 터미널)

```bash
ros2 topic echo /tour/status        # 진행 상황 (MOVING, ARRIVED, ASK_CLEAR ...)
```
```bash
ros2 topic echo /tour/say           # 관람객에게 하는 말
```
```bash
ros2 service call /tour/cancel std_srvs/srv/Trigger    # 순회 취소
```
`tour_node` 터미널에서 Ctrl+C를 눌러도 취소된다.

### Gazebo에 관람객(원기둥) 세워 보기
관람객 `visitor1`을 E1 1순위 자리(월드 -5.2, -3.07)에 세운다. 위치 x, y는 **월드 좌표**다.
```bash
ros2 run ros_gz_sim create -name visitor1 -x -5.2 -y -3.07 -z 0.85 -string "<sdf version='1.10'><model name='visitor1'><static>true</static><link name='l'><collision name='c'><geometry><cylinder><radius>0.2</radius><length>1.7</length></cylinder></geometry></collision><visual name='v'><geometry><cylinder><radius>0.2</radius><length>1.7</length></cylinder></geometry></visual></link></model></sdf>"
```
지운다(비켜 줌):
```bash
gz service -s /world/museum/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "visitor1" type: MODEL'
```

정차점 월드 좌표 (1순위 / 2순위):

| 전시 | 1순위 | 2순위 |
|---|---|---|
| E1 | (-5.2, -3.07) | (-5.2, -0.93) |
| E2 | (-5.2, 0.93) | (-5.2, 3.07) |
| E3 | (-1.07, 3.7) | (1.07, 3.7) |
| E4 | (5.2, 3.07) | (5.2, 0.93) |
| E5 | (5.2, -0.93) | (5.2, -3.07) |

---

## 4. 지도 다시 만들기 (SLAM)

SLAM과 Nav2는 동시에 쓰지 않는다. Nav2를 끄고 진행한다.

터미널 1: Gazebo
```bash
ros2 launch docent_robot sim.launch.py
```
터미널 2: SLAM
```bash
ros2 launch docent_robot slam.launch.py
```
터미널 3: 키보드 조종으로 홀을 한 바퀴 돈다.
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
터미널 4: 저장한다. 확장자 없이 이름만 쓴다. **기존 `museum_map`을 덮어쓰므로 먼저 백업한다** (`cp museum_map.pgm museum_map.pgm.bak` 등).
```bash
cd ~/dosont_ws/src/docent/maps && ros2 run nav2_map_server map_saver_cli -f museum_map
```
- **지도를 다시 만들면 원점이 달라질 수 있다.** 그러면 `tools/generate_assets.py`의 `MAP_FROM_WORLD`를 확인하고, 키프아웃 마스크를 다시 만든다(5번).

---

## 5. 도구 (`~/dosont_ws/src/docent` 에서 실행)

```bash
cd ~/dosont_ws/src/docent
```

| 하는 일 | 명령 |
|---|---|
| 생성 파일 다시 만들기 (SDF, `exhibits.yaml`, `tour.yaml`, 키프아웃 마스크) | `python3 tools/generate_assets.py` |
| 정적 검증 (통로, 도달성, 정차점 간격) | `python3 tools/validate_assets.py` |
| Nav2 파라미터 파일 만들기 → `~/nav2_params_docent.yaml` | `python3 tools/make_nav2_params.py` |
| 단위 시험 (ROS 없이) | `python3 -m pytest -q tests` |

- `generate_assets.py`는 생성 파일을 **덮어쓴다.** 생성 파일을 직접 고쳤다면 먼저 백업한다.
- 정차점·치수를 바꿀 때는 생성기 맨 위 상수만 고친다.
- 생성기를 돌린 뒤에는 1번(빌드)을 다시 한다.
- `make_nav2_params.py` 옵션: `--radius 0.27`(로봇 반경), `--speed 0.4`(최대 속도), `--init-x 0 --init-y 0 --init-yaw 0`(AMCL 시작 위치, 지도 좌표·라디안), `-o 경로`(출력 파일)
- 다시 만들면 `~/nav2_params_docent.yaml`을 덮어쓴다. 먼저 백업한다: `cp ~/nav2_params_docent.yaml ~/nav2_params_docent.yaml.bak`

---

## 6. 화면 없는 통합 시험 (headless)

사용자 화면과 섞이지 않도록 격리 도메인(173)을 쓴다. 한 번에 10~15분 걸린다.

```bash
cd ~/dosont_ws
```
기본 순회:
```bash
src/docent/tools/run_tour_test.sh
```
25초 뒤 취소:
```bash
CANCEL_AFTER=25 src/docent/tools/run_tour_test.sh
```
관람객 시나리오 (E1·E3 양쪽·E4에 관람객, E4 관람객은 요청 후 비켜 줌):
```bash
VISITORS="v_e1:-5.2:-3.07 v_e3a:-1.07:3.7 v_e3b:1.07:3.7 v_e4:5.2:3.07" MOVE_ON="ASK_CLEAR E4:v_e4" src/docent/tools/run_tour_test.sh
```
결과 보기 (MOVING·남은 거리 줄은 빼고):
```bash
grep -vE 'remaining=|MOVING' ~/dosont_ws/test_logs/tour/tour.log
```

- 로그는 `~/dosont_ws/test_logs/tour/`에 남는다. 다음 시험을 하면 덮어쓰므로, 남길 로그는 이름을 바꿔 둔다.
- 종료 코드: 0 = 완주, 2 = 취소 또는 건너뛴 지점 있음.

---

## 7. 문제가 생겼을 때

남아 있는 Gazebo·Nav2 프로세스 찾기:
```bash
ps -eo pid,cmd | grep -E "gz sim|component_container|parameter_bridge|tour_node" | grep -v grep
```
찾은 프로세스 끄기 (`<PID>`를 위 결과의 번호로 바꾼다):
```bash
kill -INT <PID>
```

TF 트리 확인 (`frames_*.pdf` 생성):
```bash
ros2 run tf2_tools view_frames
```
토픽 확인:
```bash
ros2 topic list
```

| 증상 | 확인할 것 |
|---|---|
| RViz에 TF·스캔 에러 | RViz를 `use_sim_time:=true`로 실행했는가 |
| 목표를 보내면 `Goal was rejected by server` | Nav2 시작이 중단된 상태다. Nav2 터미널에 `Aborting bringup`이 있는지 본다. 흔한 원인: AMCL 초기 위치가 1분 안에 없어서 `planner_server`가 실패함 → `~/nav2_params_docent.yaml`에 `set_initial_pose: true`가 있는지 확인(없으면 `make_nav2_params.py`로 다시 만듦). Nav2를 껐다 다시 켠다 |
| `map` 프레임 없음 | AMCL이 초기 위치를 받지 못했다. 위 `set_initial_pose` 설정을 확인하거나 2D Pose Estimate로 지정 |
| 시작 직후 `KeepoutFilter ... map frame does not exist` | AMCL이 켜지기 전 몇 초 동안은 정상. 계속 나오면 위 항목 확인 |
| Nav2가 움직이지 않음 | `~/nav2_params_docent.yaml`을 `make_nav2_params.py`로 만들었는가 |
| 지도 로드 실패 | `.yaml`과 `.pgm`이 같은 폴더에 있는가 |
