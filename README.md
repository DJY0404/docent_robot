# 자율주행 박물관 도슨트 로봇 (시뮬레이션)

박물관 관람객을 안내하는 도슨트 로봇을 ROS 2와 Gazebo로 만드는 프로젝트다. 로봇은 전시를 순회하고, 관람객이 서 있으면 자리를 비켜 달라고 요청하며, 요약 해설과 질문 응답을 목표로 한다.

- 환경: Ubuntu 26.04, ROS 2 Lyrical, Gazebo Jetty, Nav2, slam_toolbox
- 언어: Python (선택적으로 C++ 노드 교체)
- 실물 하드웨어 없이 시뮬레이션만 사용한다.

## 저장소 구성

| 경로 | 내용 |
|---|---|
| [`src/docent/`](src/docent/) | ROS 2 패키지 `docent_robot`: 로봇·월드 생성기, launch, Nav2 설정, 작품 순회 노드, 시험. 자세한 내용은 [패키지 README](src/docent/README.md) |
| [`docs/project-plan.md`](docs/project-plan.md) | 기획서: 기능 범위(F1~F8), 시스템 설계, 일정 |
| [`docs/world-design.md`](docs/world-design.md) | 박물관 월드와 로봇 설계 |
| [`docs/dev-guidelines.md`](docs/dev-guidelines.md) | 개발 기준: ROS 2 / 순수 파이썬 / C++ 나누기 |
| [`COMMANDS.md`](COMMANDS.md) | 실행 명령 모음: 빌드, 시뮬레이션, Nav2, 순회, SLAM, 시험 |
| [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) | 문제 해결 기록: 증상 → 원인 → 해결 → 교훈 |
| [`WORKLOG.md`](WORKLOG.md) | 작업 기록: 설계 변경 이유와 시험 결과 |

## 빠른 시작

```bash
git clone git@github.com:DJY0404/docent_robot.git ~/dosont_ws && cd ~/dosont_ws   # 저장소 루트가 곧 colcon 워크스페이스
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select docent_robot
source install/setup.bash
python3 src/docent/tools/make_nav2_params.py   # ~/nav2_params_docent.yaml 생성
```

실행 순서는 [COMMANDS.md](COMMANDS.md) 2장을 따른다.

## 현재 진행 상황

| 기능 | 상태 |
|---|---|
| 로봇·박물관 월드, SLAM 지도 | 완료 |
| Nav2 주행 (관람 띠 진입 금지 구역 포함) | 완료 |
| 작품 순회: 전시대 옆 정차, 관람객에게 비켜 달라고 요청, 반대편·근처 빈자리로 대체 | 완료 (headless 통합 시험, GUI 주행 확인) |
| 이동 취소 | 완료 |
| 호출 (F2) | 설계 중 |
| 전시 요약, 질문 응답, 관제·패널 화면 | 예정 |
