#!/bin/bash
# 격리 도메인에서 headless Gazebo + Nav2 + tour_node 순회 시험 (화면 없음)
#
#   tools/run_tour_test.sh                                   # 기본 순회
#   CANCEL_AFTER=40 tools/run_tour_test.sh                   # 40초 뒤 /tour/cancel
#   VISITORS="v1:-5.2:-3.07 v2:5.2:3.07" MOVE_ON="ASK_CLEAR E4:v2" tools/run_tour_test.sh
#
# 환경 변수
#   VISITORS      "이름:x:y ..." 월드 좌표에 정지 원기둥 관람객(반경 0.2 m, 높이 1.7 m)
#   MOVE_ON       "상태문자열:모델이름" 로그에 상태문자열이 나오고 3초 뒤 그 관람객을 지운다(비켜 줌)
#   CANCEL_AFTER  초. tour_node 시작 후 이 시간이 지나면 /tour/cancel 호출
#   DWELL         지점에서 머무는 시간(기본 1초, 시험 시간 단축용)
#   EXTRA_TOUR_ARGS  tour_node 에 더 넘길 인자 (예: "-p clear_wait_sec:=5.0")
#   LOG_DIR       로그 폴더 (기본 ~/dosont_ws/test_logs/tour)
#   SKIP_INITIALPOSE=1  /initialpose 를 보내지 않는다 (AMCL set_initial_pose 설정만으로 시작되는지 확인용)
#
# 사용자 화면과 섞이지 않도록 ROS_DOMAIN_ID=173, GZ_PARTITION 을 따로 쓴다.
L=${LOG_DIR:-$HOME/dosont_ws/test_logs/tour}; rm -rf "$L"; mkdir -p "$L"
export ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=claude_tour_test_173
source /opt/ros/lyrical/setup.bash
source "$HOME/dosont_ws/install/setup.bash"
PKG=$(ros2 pkg prefix docent_robot)/share/docent_robot
DWELL=${DWELL:-1.0}
EXTRA_TOUR_ARGS=${EXTRA_TOUR_ARGS:-}

# setsid 로 띄운 프로세스는 각자 프로세스 그룹을 가진다. 그룹 전체를 꺼야 자식(Nav2 컨테이너 등)까지 남지 않는다.
pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 8
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
}
trap cleanup EXIT

setsid gz sim -s -r --headless-rendering "$PKG/worlds/museum.sdf" > "$L/gz.log" 2>&1 & pids+=($!)
sleep 8
ros2 run ros_gz_sim create -file "$PKG/models/docent/model.sdf" -name docent -x -3.5 -y -3.2 -z 0.11 -Y 0.0 > "$L/spawn.log" 2>&1
for v in $VISITORS; do IFS=: read -r n vx vy <<< "$v"
  ros2 run ros_gz_sim create -name "$n" -x "$vx" -y "$vy" -z 0.85 -string "<sdf version='1.10'><model name='$n'><static>true</static><link name='l'><collision name='c'><geometry><cylinder><radius>0.2</radius><length>1.7</length></cylinder></geometry></collision><visual name='v'><geometry><cylinder><radius>0.2</radius><length>1.7</length></cylinder></geometry></visual></link></model></sdf>" >> "$L/spawn.log" 2>&1
done
setsid ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$PKG/config/bridge.yaml" -p use_sim_time:=true > "$L/bridge.log" 2>&1 & pids+=($!)
setsid ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.29 --frame-id base_link --child-frame-id lidar_link > /dev/null 2>&1 & pids+=($!)
setsid ros2 run tf2_ros static_transform_publisher --x 0.12 --y 0 --z 0.255 --frame-id base_link --child-frame-id camera_link > /dev/null 2>&1 & pids+=($!)
sleep 5
setsid ros2 launch docent_robot nav.launch.py map:="$PKG/maps/museum_map.yaml" params_file:="$HOME/nav2_params_docent.yaml" > "$L/nav.log" 2>&1 & pids+=($!)
sleep 20
# 초기 위치: HOME = 지도 원점 (0, 0, 0°)
[ -n "$SKIP_INITIALPOSE" ] || for i in 1 2 3; do
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
   "{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}" > /dev/null 2>&1
  sleep 3
done
setsid ros2 topic echo /tour/status std_msgs/msg/String > "$L/status.log" 2>&1 & pids+=($!)
setsid ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true -p dwell_sec:="$DWELL" $EXTRA_TOUR_ARGS > "$L/tour.log" 2>&1 &
TOUR=$!; pids+=($TOUR)

if [ -n "$MOVE_ON" ]; then IFS=: read -r trig model <<< "$MOVE_ON"
  ( until grep -q "$trig" "$L/tour.log" 2>/dev/null; do sleep 0.5; done; sleep 3
    gz service -s /world/museum/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 \
      --req "name: \"$model\" type: MODEL" > "$L/remove.log" 2>&1; date +%T >> "$L/remove.log" ) &
fi
if [ -n "$CANCEL_AFTER" ]; then
  sleep "$CANCEL_AFTER"
  ros2 service call /tour/cancel std_srvs/srv/Trigger > "$L/cancel.log" 2>&1
fi
wait $TOUR; code=$?
echo "tour_node exit=$code" >> "$L/tour.log"
exit $code
