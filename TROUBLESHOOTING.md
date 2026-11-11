# 문제 해결 기록 (TROUBLESHOOTING)

> 노트북에서 겪은 문제를 **증상 → 원인 → 해결 → 교훈** 순서로 남긴다.
> 공개 저장소의 `docs/troubleshooting.md`(이전 대화에서 작성, 이 워크스페이스에는 없음)에 옮길 때 이 파일을 쓴다.
> 짧은 증상별 대처는 `COMMANDS.md` 7장에 있다.

---

## T1. 로봇과 지도는 보이는데 움직이지 않음: `Goal was rejected by server` (2026-11-10)

### 증상
- Gazebo와 RViz에 로봇과 지도가 정상으로 나온다.
- `tour_node`를 실행해도 로봇이 움직이지 않는다.
- RViz에서 Nav2 Goal을 보내면 아래 오류가 뜬다.
  ```
  [ERROR] [rviz_navigation_dialog_action_client]: Goal was rejected by server
  ```
- 2D Pose Estimate로 초기 위치를 지정하면 위치는 잡힌다. 그래도 계속 움직이지 않는다.

### 원인
Nav2는 노드들을 **정해진 순서로 하나씩** 켠다(`lifecycle_manager`). 중간에 하나라도 실패하면 **전체 시작을 중단**하고, 다시 시도하지 않는다.

Nav2 로그(`~/.ros/log/component_container_<PID>_*.log`)를 시간순으로 정리하면 다음과 같다.

| Nav2 시작 후 | 일어난 일 |
|---|---|
| 0~6초 | `map_server` → `amcl` → `controller_server` → `smoother_server` 순서로 켜짐 |
| 6초 | `planner_server`를 켜려 함. 전역 비용지도가 `base_link → map` 변환을 기다림 |
| 6~68초 | `Timed out waiting for transform from base_link to map` 반복. **`map` 프레임은 AMCL이 초기 위치를 받아야 생긴다** |
| 68초 | `Failed to activate global_costmap` → `Failed to bring up all requested nodes. Aborting bringup.` |
| 118초~ | 사용자가 2D Pose Estimate로 위치 지정 → `Setting pose (0, 0, 0)` (정상 처리) |
| 이후 | 시작은 이미 중단된 상태. `bt_navigator`가 비활성으로 남음 → `Action server is inactive. Rejecting the goal.` |

**요약**: 초기 위치를 **Nav2를 켜고 약 1분 안에** 주지 않으면 Nav2가 반쯤 켜진 채 멈춘다. 그 뒤에 위치를 줘도 되살아나지 않는다.

### 해결
로봇은 항상 HOME에서 시작하고 HOME = 지도 원점 (0, 0, 0°)이다. 그래서 AMCL이 시작할 때 이 위치를 스스로 쓰도록 했다.

`tools/make_nav2_params.py` → `~/nav2_params_docent.yaml`
```yaml
amcl:
  ros__parameters:
    set_initial_pose: true
    initial_pose: {x: 0.0, y: 0.0, z: 0.0, yaw: 0.0}
```
- AMCL이 켜지자마자 `map → odom`을 낸다. 그래서 `planner_server`가 기다릴 일이 없다.
- 다른 곳에서 시작하면 2D Pose Estimate로 바로잡는다. Nav2가 다 켜진 뒤라면 언제 해도 된다.
- 다른 시작 위치를 기본값으로 쓰려면 `make_nav2_params.py --init-x X --init-y Y --init-yaw YAW`.

**확인**: `SKIP_INITIALPOSE=1 tools/run_tour_test.sh`로 `/initialpose`를 전혀 보내지 않고 시험했다. `Managed nodes are active`가 나왔고 8개 지점을 완주했다.

### 이미 이 상태에 빠졌다면
Nav2(터미널 2)를 Ctrl+C로 끄고 다시 켠다. 위 설정이 없다면 다시 켠 뒤 1분 안에 2D Pose Estimate를 지정한다.

### 왜 간과하기 쉬웠나 (교훈)
1. **오류가 원인과 멀리 떨어진 곳에 나타난다.**
   - 사용자가 보는 오류는 RViz의 `Goal was rejected`다.
   - 진짜 원인은 그보다 약 1분 전 Nav2 터미널에 한 번 찍힌 `Aborting bringup`이다. 그 줄은 수많은 INFO 줄에 묻힌다.
2. **원인을 고쳐도 증상이 사라지지 않는다.** 나중에 초기 위치를 주면 AMCL은 정상으로 동작한다. 그래서 "위치도 잡혔는데 왜 안 되지?"가 된다. 시작이 중단된 상태는 스스로 회복되지 않는다.
3. **시간에 따라 될 때도 있고 안 될 때도 있다.**
   - 1분 안에 위치를 찍으면 문제가 없다. 손이 빠르면 안 보이고, 느리면 보인다.
   - 이전 세션에서 해결한 "map 프레임 없음"(초기 위치를 지정해서 해결)과 같은 뿌리다. 그때는 시간 제한이 있다는 것을 몰랐다.
4. **자동 시험이 문제를 가렸다.** headless 시험 스크립트는 Nav2를 켜고 20초 뒤 초기 위치를 자동으로 보냈다. 그래서 시험은 늘 통과했고, 사람이 손으로 할 때만 문제가 났다. → 시험은 **사람이 실제로 하는 순서와 시간**도 흉내 내야 한다. 그래서 `SKIP_INITIALPOSE` 옵션을 추가했다.
5. **"켜졌다"와 "준비됐다"는 다르다.** 프로세스가 떠 있고 RViz에 지도가 나와도 Nav2가 준비된 것은 아니다. 준비 완료의 기준은 Nav2 터미널의 **`Managed nodes are active`** 한 줄이다.

### 비슷한 문제를 만나면 볼 곳
- Nav2 터미널(또는 `~/.ros/log/component_container_*.log`)에서 `Aborting bringup`, `Failed to change state`, `Managed nodes are active`를 검색한다.
  ```bash
  grep -nE "Aborting bringup|Failed to change state|Managed nodes are active" $(ls -t ~/.ros/log/component_container_*.log | head -1)
  ```
- 각 노드 상태(`active`이어야 정상):
  ```bash
  ros2 lifecycle get /bt_navigator
  ```
