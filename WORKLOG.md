# 작업 기록 (WORKLOG)

> 기준 문서는 `HANDOFF.md`. 이 파일은 2026-11-05 ~ 11-06 노트북 Claude Code 작업의 흐름과 결과를 정리한다.
> 표기: ✅ 확인됨 / ⚠️ 확인 안 됨 / 🐞 환경·버그 기록(증상 → 원인 → 해결)

---

## 0. 한눈에 보기

| 단계 | 한 일 | 결과 |
|---|---|---|
| 1 | 패키지 정리 (최신 zip 반영, 모듈 폴더 이름 변경) | ✅ 빌드·`tour_node` 실행 파일 생성 |
| 2 | `filters: []` 버그 수정 | ✅ Nav2 정상 기동 |
| 3 | 지도 좌표 검증 + `tour_node` 첫 실연동 | ✅ 8/8 지점 도착, 취소 동작 |
| 4 | 키프아웃 필터 질문 → 설계 논의 | 사용자 결정: **작품을 건너뛰지 않는다** |
| 5 | 정차점을 전시대 **옆**으로 이동 + 관람 띠 키프아웃 | ✅ 생성기·검증기 통과 |
| 6 | 자리 찾기 로직(비켜 달라고 요청 → 반대편 → 근처 빈자리) | ✅ 단위 시험 33개 통과 |
| 7 | 관람객 시나리오 실연동 1차 | ✅ 완주(DONE). 문제 2개 발견 → 수정 |
| 8 | 수정 후 같은 시나리오 재시험 + 취소 시험 (11/10) | ✅ 완주·취소 모두 정상, 남은 프로세스 없음 |

---

## 1. 작업 흐름 (왜 이렇게 바뀌었나)

1. **HANDOFF.md 대로 진행** → 워크스페이스 패키지가 옛 버전이라 최신 zip(`~/Downloads/docent_robot(2)`)으로 맞춤.
2. **Nav2 가 안 뜸** → `make_nav2_params.py` 가 `filters: []` 를 써서 생긴 문제. 고친 뒤 순회 노드 실연동 성공.
3. **질문: "키프아웃 필터는 왜 있나?"**
   → 답: 작품 앞 관람 공간(관람 띠)으로 로봇이 지나가지 않게 하는 '진입 금지 구역'.
4. **질문: "정차 좌표가 관람 공간과 다르면 어차피 거기 안 서지 않나? 정차 자리에 사람이 서 있는 경우를 고려한 건가?"**
   → 당시 코드는 사람이 막고 있으면 실패 → 결국 건너뜀(SKIPPED)이었다.
5. **사용자 결정 (설계 요구사항)**
   - 도슨트가 작품을 건너뛰는 것은 좋지 않다.
   - 정차점 = **순회 방향 기준 전시대 옆**(먼저 닿는 쪽).
   - 그 자리에 관람객이 있으면 **비켜 달라고 요청 → 잠시 대기**.
   - 비켜 주지 않으면 **반대편 전시대 옆**으로.
   - 거기도 사람이 있으면 **근처 빈자리**로.
   - 키프아웃 = 로봇이 주행을 피하는 곳 → **관람객 공간에는 최대한 들어가지 않게**.
6. 위 요구사항을 생성기(좌표·마스크) → 순회 로직 → 노드 → 시험 순서로 구현.

---

## 2. 바뀐 설계

### 2.1 정차점 위치 (전시대 옆)

```
          관람 띠 (키프아웃, 폭 = 진열장 길이, 깊이 1.2 m)
       ┌──────────────────────┐
  [1순위]│                      │[2순위]      ← 순회 방향 →
   옆자리 ├──────────────────────┤ 옆자리
       │       진열장           │
       └──────────────────────┘
```

- 1순위 = 순회 방향에서 **먼저 닿는 쪽 옆**, 2순위 = 반대편 옆.
- 진열장 옆으로 `진열장 반길이 + 로봇 반경 0.27 + 여유 0.20(STAND_GAP)`, 앞으로 `진열장 반깊이 + 0.25(STAND_OUT)`.
- 방향(yaw)은 관람 띠 가운데를 바라보게.

정차점 (지도 좌표, 단위 m / 도)

| 지점 | 1순위 (x, y, yaw) | 2순위 (x, y, yaw) |
|---|---|---|
| E1 | -1.70, 0.13, 72 | -1.70, 2.27, -72 |
| E2 | -1.70, 4.13, 72 | -1.70, 6.27, -72 |
| E3 | 2.43, 6.90, -18 | 4.57, 6.90, -162 |
| E4 | 8.70, 6.27, -108 | 8.70, 4.13, 108 |
| E5 | 8.70, 2.27, -108 | 8.70, 0.13, 108 |

ENTRANCE (3.5, -0.2, 90), HOME (0, 0, 0). 지도 = 월드 + (3.5, 3.2).

### 2.2 관람 띠 키프아웃

- `maps/keepout_mask.pgm/.yaml`: 지도와 같은 크기·원점(242×185, 0.05 m), 관람 띠만 검정(2880칸).
- `nav.launch.py` 가 Nav2 bringup 에 `use_keepout_zones:=True`, `keepout_mask:=share/maps/keepout_mask.yaml` 전달. 끄기: `use_keepout_zones:=False`.
- 속도 제한 구역은 마스크가 없어 끔(`use_speed_zones: False`).
- ⚠️ 한계: 키프아웃 칸은 부풀리지 않으므로 로봇 몸 가장자리가 띠 가장자리를 최대 0.27 m 스칠 수 있다.

### 2.3 자리 찾기 흐름 (`tour_runner.visit`)

```
1순위 자리로 이동
 ├─ 도착 → ARRIVED (primary)
 └─ 가까이(1.5 m 안) 와서 자리에 사람 → 멈춤 → BLOCKED
       ├─ (멀리서 막힘을 알았다면) 근처 여유 있는 자리로 먼저 다가감 → APPROACH
       ├─ "잠시만 자리를 비켜 주시겠어요?" → ASK_CLEAR (/tour/say)
       ├─ 최대 10초 대기
       │   ├─ 비켜 줌 → CLEARED → 1순위 자리 도착
       │   └─ 그대로 → NOT_CLEARED
       ▼
2순위 자리(반대편 옆) → ALT_STAND  (이미 막힌 게 보이면 가지 않음)
       ▼
1순위 자리 근처 빈자리(가까운 순, 벽·사람과 여유 있는 칸) → NEARBY_FREE
       ▼
그래도 없으면 → SKIPPED (최후 수단)
```

"사람이 있다"의 판단 = Nav2 전역 비용지도(`/global_costmap/costmap`)에서 그 칸이 막혔는가(값 ≥ 99).
근처 빈자리는 더 엄격하게 비용 ≤ 30(장애물까지 약 0.55 m)인 칸만 고른다.

---

## 3. 파일별 변경

| 파일 | 변경 |
|---|---|
| `tools/generate_assets.py` | **단일 원천**. 전시대에 순회 방향(`TOUR_DIR`)·정면 방향 추가. `view_band()`, `stands()`, `tour_yaml()`, `keepout_mask()` 추가. `data/tour.yaml`, `maps/keepout_mask.*`, 바닥 표식(`stand_E#`, `stand_E#_alt`)까지 생성 |
| `tools/validate_assets.py` | 정차점·2순위 자리가 장애물·관람 띠에서 0.27 m 이상, 띠를 피해서 도달 가능한지 검사 |
| `tools/make_nav2_params.py` | `filters` 손대는 코드 전부 제거 (키프아웃은 launch 인자로 켜고 끔) |
| `launch/nav.launch.py` | 키프아웃 인자 전달 |
| `setup.py` | `maps/*.yaml`, `maps/*.pgm` 설치 |
| `docent_robot/tour_plan.py` | `Stop.alt`, `Stop.moved()`, `nearby_spots()`, `CostGrid`(`cost/is_free/is_open`) |
| `docent_robot/tour_runner.py` | 위 자리 찾기 흐름, `stop_nav()`(취소 완료까지 대기), `TourResult.skipped/spot` |
| `docent_robot/tour_node.py` | `/tour/say` 발행, 비용지도 구독, 파라미터 추가 |
| `tests/test_tour_logic.py` | 17 → 33개 |

### `tour_node` 인터페이스·파라미터

| 이름 | 종류 | 설명 |
|---|---|---|
| `/tour/status` | String 발행 | MOVING / ARRIVED / FAILED / SKIPPED / CANCELED / DONE + BLOCKED / APPROACH / ASK_CLEAR / CLEARED / NOT_CLEARED / ALT_STAND / NEARBY_FREE |
| `/tour/say` | String 발행 | 관람객에게 할 말 (나중에 TTS·패널이 구독) |
| `/tour/cancel` | Trigger 서비스 | 순회 취소 |
| `/global_costmap/costmap` | OccupancyGrid 구독 | 자리 판단 (transient local) |
| `tour_file` | 파라미터 | 기본 share/data/tour.yaml |
| `dwell_sec` | 파라미터 | 5.0 |
| `max_retries` | 파라미터 | 1 |
| `clear_wait_sec` | 파라미터 | 10.0 (비켜 달라고 한 뒤 대기) |
| `near_dist` | 파라미터 | 1.5 (이 안에서 막혀 있으면 멈춤) |
| `nearby_max_cost` | 파라미터 | 30 (근처 빈자리 최대 비용) |

종료 코드: 0 = 완주, 2 = 취소 또는 건너뛴 지점 있음, 130 = Ctrl+C.

---

## 4. 시험 결과

### 4.1 단위·자산 시험 ✅ (2026-11-06 재확인)
- `python3 -m pytest -q tests` → **33 passed**
- `python3 tools/validate_assets.py` → **모두 통과**

### 4.2 실연동 (headless Gazebo + Nav2, 격리 도메인 173)

| 시험 | 결과 |
|---|---|
| 기본 순회 (관람객 없음, 옛 정차점) | ✅ 8/8, 종료 0, KeepoutFilter 경고 0 |
| 이동 중 `/tour/cancel` | ✅ CANCELED, 종료 2 |
| 관람객 시나리오 1차 (새 정차점) | ✅ DONE, 종료 0 — 아래 표 |

관람객 시나리오 1차: 원기둥(반경 0.2 m) 관람객을 E1·E3 양쪽·E4 1순위 자리에 세움. E4 관람객은 요청 3초 뒤 사라지게 함.

| 지점 | 흐름 | 선 자리 |
|---|---|---|
| E1 | BLOCKED → ASK_CLEAR → 10초 뒤 NOT_CLEARED → ALT_STAND | 2순위 ✅ |
| E2 | 바로 도착 | 1순위 ✅ |
| E3 | ASK_CLEAR → NOT_CLEARED → 2순위도 막힘(가까이 가서야 보임) → NEARBY_FREE | 근처 (1.82, 7.25) ✅ |
| E4 | ASK_CLEAR → 약 5초 뒤 CLEARED | 1순위 ✅ |
| E5·ENTRANCE·HOME | 바로 도착 | ✅ |

1차에서 찾은 문제 → 수정 (✅ 11/10 재시험으로 확인, 4.2.1)

- 🐞 **취소 직후 새 목표가 바로 실패**
  - 증상: `FAILED ... attempt=1`이 즉시 뜸. bt_navigator 로그에 `Failed to get result for follow_path in node halt!`가 남음.
  - 원인: `cancelTask()` 뒤 Nav2가 정리를 끝내기 전에 새 목표를 보내서, 새 목표까지 중단(abort)됨.
  - 해결: `stop_nav()`가 `isTaskComplete()`가 될 때까지(최대 3초) 기다린다.
- 🐞 **근처 빈자리가 너무 비좁음**
  - 증상: E3 근처 자리가 북쪽 벽에서 약 0.18 m.
  - 원인: "설 수 있다"(비용 < 99)만 확인했다.
  - 해결: `CostGrid.is_open`(비용 ≤ 30)으로 여유 있는 칸을 고른다. 파라미터는 `nearby_max_cost`.

### 4.2.1 재시험 (2026-11-10, 수정 후) ✅

시험 도구를 `src/docent/tools/run_tour_test.sh` 로 옮겼다. 세션 임시 폴더가 지워져서 저장소에 넣었다.
로그: `~/dosont_ws/test_logs/visitors_2026-11-10/`, `test_logs/cancel_2026-11-10/`

관람객 시나리오 (1차와 같은 배치, E4 관람객은 요청 3초 뒤 비켜 줌) → **DONE, 종료 0**

| 지점 | 흐름 | 선 자리 |
|---|---|---|
| E1 | BLOCKED → ASK_CLEAR → 10초 뒤 NOT_CLEARED → ALT_STAND | 2순위 ✅ |
| E2 | 바로 도착 | 1순위 ✅ |
| E3 | ASK_CLEAR → NOT_CLEARED → 2순위 막힘 → NEARBY_FREE **첫 후보에 바로 도착** | 근처 (1.73, 6.90) ✅ |
| E4 | ASK_CLEAR → 4초 뒤 CLEARED | 1순위 ✅ |
| E5·ENTRANCE·HOME | 바로 도착 | ✅ |

- **취소 직후 즉시 FAILED: 0건** (1차에는 있었음) → `stop_nav()` 수정 확인.
- **E3 근처 자리 여유**: 1차 자리 (1.824, 7.25)는 장애물까지 0.50 m였다. 이번 자리 (1.73, 6.90)는 장애물까지 0.85 m(로봇 외곽 기준 약 0.58 m), 관람 띠까지 1.20 m다. → `is_open` 수정 확인.
- 관찰: E3 → E4 이동 중 Nav2 컨트롤러(MPPI)가 잠깐 경로를 못 따라가 `Controller patience exceeded`로 follow_path를 2번 중단했다. Nav2가 스스로 다시 계획해서 순회에는 영향이 없었다(tour 로그에 FAILED 없음). 반복되면 컨트롤러 파라미터를 볼 것.

취소 시험 (`CANCEL_AFTER=25`, dwell 1초) → E1로 가는 중 `CANCELED (visited=['ENTRANCE'])`, **종료 2** (정상).
두 시험 모두 끝난 뒤 Gazebo·Nav2 프로세스가 남지 않았다. 프로세스 그룹 단위로 종료한 효과다.

### 4.2.2 GUI 확인 중 'Goal was rejected' (2026-11-10) 🐞 → ✅
- **증상**: Gazebo와 RViz에 로봇·지도가 나오지만 로봇이 움직이지 않는다. RViz에서 목표를 보내면 `Goal was rejected by server`가 뜬다.
- **원인**: Nav2를 켜고 약 2분 뒤 초기 위치를 지정했다.
  1. `planner_server`가 `map` 프레임을 약 1분 기다리다 실패했다.
  2. `lifecycle_manager`가 `Aborting bringup`으로 시작을 중단했다.
  3. `bt_navigator`가 비활성으로 남아 목표를 거절했다.
  - 근거: `~/.ros/log/component_container_62310_*.log`
- **해결**: `make_nav2_params.py`에 AMCL `set_initial_pose: true`, `initial_pose` = HOME(0, 0, 0)을 추가하고 `~/nav2_params_docent.yaml`을 다시 만들었다(백업 `.bak-2026-11-10`).
- **확인**: `SKIP_INITIALPOSE=1`로 `/initialpose`를 보내지 않고 시험했다.
  - AMCL이 스스로 `Setting pose 0, 0, 0`을 하고 `Managed nodes are active`가 나왔다.
  - 8개 지점을 완주했고 종료 코드는 0이었다.
  - 로그: `test_logs/no_initialpose_2026-11-10/`
- headless 시험에서 드러나지 않은 이유: 스크립트가 Nav2를 켜고 20초 뒤 초기 위치를 자동으로 보냈다.
- **GUI 재확인 ✅**: 사용자가 2D Pose Estimate 없이 실행해 정상 주행을 확인했다.
- 자세한 기록과 교훈: `TROUBLESHOOTING.md` T1.

### 4.3 환경 기록 🐞

| 증상 | 원인 | 해결 |
|---|---|---|
| `validate_assets.py` 가 scipy 없음 | pip·venv 를 쓸 수 없는 환경 | 사용자가 `sudo apt install python3-scipy` |
| `filters: []` → `controller_server`·`planner_server` 생성 실패 | 빈 목록은 ROS 파라미터 타입을 정할 수 없음 | 키를 넣지 않음 |
| 시험 후 Nav2 프로세스가 도메인 173 에 남음 | 시험 스크립트가 최상위 프로세스만 종료 | 사용자가 직접 kill. 스크립트를 프로세스 그룹 단위 종료로 수정 |
| 시작 직후 KeepoutFilter `map frame does not exist` | 초기 위치 지정 전이라 map 프레임이 아직 없음 | 정상. 초기 위치 후 사라짐 |

---

## 5. 확인하지 못한 것 ⚠️
- GUI(Gazebo·RViz)에서 눈으로 확인. 바닥 표식(`stand_E#`) 포함
- `dwell_sec` 기본값 5초로 전체 순회
- 실제 음성 합성. 지금은 `/tour/say` 토픽 발행만 함
- 관람객이 **움직이는** 경우. 시험에서는 정지 원기둥만 썼음
- 키프아웃 띠 가장자리를 로봇 몸이 스치는지 여부 (2.2 한계)

## 6. 다음 할 일
1. ~~관람객 시나리오 재시험~~ ✅ 11/10
2. ~~취소 시험 재실행~~ ✅ 11/10
3. ~~HANDOFF.md·패키지 README 갱신~~ ✅ 11/10. 실행 명령 모음 `COMMANDS.md` 추가
4. ~~GUI 확인~~ ✅ 11/10 정상 주행(초기 위치 문제 해결 후) → 다음: HANDOFF 8장 순서 F2 호출 → F3 요약 → F4 질의응답 → F7 관제 → F8 패널
5. TwistStamped 전환은 사용자가 요청할 때까지 하지 않음
6. 개발 기준 정함 (11/12): ROS 2 / 순수 파이썬 / C++ 나누기 → [`docs/dev-guidelines.md`](docs/dev-guidelines.md). **먼저 모두 파이썬으로 구현하고, C++ 교체는 기능 완성 뒤 한 부분만.**
7. F2 호출 설계 진행 중: 작품별 패널(호출·취소·메뉴), 대기열 FIFO, 관제 취소 최우선. 첫 구현 범위는 로봇 1대·도우미 모드·터미널 명령으로 패널 대신. 투어·여러 대·GUI는 나중

## 부록: 시험 방법 (headless)
- 격리 환경:
  - `ROS_DOMAIN_ID=173`
  - `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
  - `GZ_PARTITION=claude_tour_test_173`
  - `gz sim -s -r --headless-rendering`
- 실행 순서:
  1. 로봇 스폰
  2. 관람객 원기둥 스폰
  3. 브리지·정적 TF
  4. `nav.launch.py`
  5. `/initialpose (0,0)`
  6. `tour_node`
- 관람객이 비켜 주는 상황: 로그에 `ASK_CLEAR E4`가 뜨고 3초 뒤 `gz service /world/museum/remove`로 모델을 제거한다.
- 시험 스크립트: `src/docent/tools/run_tour_test.sh` (사용법은 파일 머리 주석). 로그 기본 위치 `~/dosont_ws/test_logs/tour/`.

## 부록: 학습 노트 (개인용, 공개 문서와 분리)
- `notes/code_qa.md` — 코드 질문 정리 (파일 역할, 클래스 vs 함수, dataclass, return·참조, C++ 포인터 비교, nearby_spots)
- `notes/design_thinking.md` — 아이디어를 떠올리는 방법 (설계 사고·패턴), 연습 과제(나중에)
