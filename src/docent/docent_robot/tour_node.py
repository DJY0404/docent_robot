"""작품 순회 노드: tour.yaml 의 지점을 순서대로 방문한다.

    ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true
    ros2 run docent_robot tour_node --ros-args -p use_sim_time:=true -p tour_file:=/경로/tour.yaml -p dwell_sec:=3.0

사용 전: Gazebo + Nav2 가 켜져 있고, RViz 에서 초기 위치를 이미 지정했어야 한다.

바깥으로 열어 둔 인터페이스 (화면이나 다른 노드가 쓰는 부분. 구현 언어를 바꿔도 이것만 지키면 된다)
  /tour/status  (std_msgs/String)       진행 상황 문자열
                  MOVING / ARRIVED / FAILED / SKIPPED / CANCELED / DONE
                  + 자리 찾기: BLOCKED / APPROACH / ASK_CLEAR / CLEARED / NOT_CLEARED / ALT_STAND / NEARBY_FREE
  /tour/say     (std_msgs/String)       관람객에게 할 말 (나중에 음성 합성·패널 화면이 구독)
  /tour/cancel  (std_srvs/Trigger)      호출하면 이동을 취소하고 순회를 끝낸다
구독
  /global_costmap/costmap (nav_msgs/OccupancyGrid)  정차 자리에 사람·장애물·관람 띠가 있는지 판단
"""
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from docent_robot.tour_plan import CostGrid, load_tour, yaw_deg_to_quat
from docent_robot.tour_runner import run_tour


class TourNavigator(BasicNavigator):
    """BasicNavigator 에 '순회용 입출력'(상태·안내 발행, 취소 서비스, 비용지도 조회)을 덧붙인 노드.

    BasicNavigator 안에서 isTaskComplete() 가 호출될 때마다 노드가 잠깐 spin 된다.
    그래서 같은 노드에 서비스·구독을 만들어 두면, 이동 중에도 취소 요청과 새 비용지도를 받는다.
    """

    def __init__(self,node_name='tour_navigator',prefix='/tour'):
        super().__init__(node_name=node_name)
        self._cancel_requested = False
        self._grid = None
        self._status_pub = self.create_publisher(String, f'{prefix}/status', 10)
        self._say_pub = self.create_publisher(String, f'{prefix}/say', 10)
        self.create_service(Trigger, f'{prefix}/cancel', self._on_cancel)
        # Nav2 비용지도는 'transient local'(늦게 구독해도 마지막 값을 받음)로 발행된다. 같은 QoS 로 받는다.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._on_costmap, qos)

    def _on_cancel(self, request, response):
        self._cancel_requested = True
        response.success = True
        response.message = '취소 요청을 받았습니다'
        return response

    def _on_costmap(self, msg):
        info = msg.info
        self._grid = CostGrid(info.width, info.height, info.resolution,
                              info.origin.position.x, info.origin.position.y, msg.data)

    @property
    def cancel_requested(self):
        return self._cancel_requested

    def is_free(self, x, y):
        """정차 자리 (x, y)에 설 수 있는가. 비용지도를 아직 못 받았으면 막혔다고 보지 않는다."""
        if self._grid is None:
            return True
        return self._grid.is_free(x, y)

    def is_open(self, x, y):
        """근처 빈자리 후보로 고를 만한가 (벽·사람과 여유가 있는가)."""
        if self._grid is None:
            return True
        return self._grid.is_open(x, y, self.nearby_max_cost)

    def publish_status(self, text):
        self.get_logger().info(text)
        self._status_pub.publish(String(data=text))

    def say(self, text):
        self.get_logger().info(f'[안내] {text}')
        self._say_pub.publish(String(data=text))


def main(args=None):
    rclpy.init(args=args)
    nav = TourNavigator()

    default_file = os.path.join(get_package_share_directory('docent_robot'), 'data', 'tour.yaml')
    nav.declare_parameter('tour_file', default_file)
    nav.declare_parameter('dwell_sec', 5.0)
    nav.declare_parameter('max_retries', 1)
    nav.declare_parameter('clear_wait_sec', 10.0)   # 비켜 달라고 한 뒤 기다리는 시간
    nav.declare_parameter('near_dist', 1.5)         # 이 거리 안에서 자리가 막혀 있으면 멈추고 요청
    nav.declare_parameter('nearby_max_cost', 30)    # 근처 빈자리로 고를 칸의 최대 비용(0~98). 낮을수록 넓은 곳

    tour_file = nav.get_parameter('tour_file').value
    dwell_sec = float(nav.get_parameter('dwell_sec').value)
    max_retries = int(nav.get_parameter('max_retries').value)
    clear_wait_sec = float(nav.get_parameter('clear_wait_sec').value)
    near_dist = float(nav.get_parameter('near_dist').value)
    nav.nearby_max_cost = int(nav.get_parameter('nearby_max_cost').value)

    try:
        frame_id, stops = load_tour(tour_file)
    except (OSError, ValueError) as err:
        nav.get_logger().error(f'순회 데이터를 읽을 수 없습니다: {err}')
        nav.destroy_node()
        rclpy.shutdown()
        return 1

    def make_pose(stop):
        """Stop 하나를 Nav2 가 이해하는 목표 자세(PoseStamped)로 바꾼다."""
        pose = PoseStamped()
        pose.header.frame_id = frame_id        # 좌표가 어느 기준인지 (map)
        # stamp 를 비워 두면(0) 'TF 의 가장 최근 값'을 쓰므로 시뮬레이션 시간과 어긋날 일이 없다.
        pose.pose.position.x = stop.x
        pose.pose.position.y = stop.y
        z, w = yaw_deg_to_quat(stop.yaw_deg)
        pose.pose.orientation.z = z
        pose.pose.orientation.w = w
        return pose

    nav.get_logger().info(f'지점 {len(stops)}개: ' + ' -> '.join(s.id for s in stops))
    nav.get_logger().info('Nav2 활성화를 기다립니다 (RViz 에서 초기 위치를 먼저 지정하세요)')
    nav.waitUntilNav2Active()

    exit_code = 0
    try:
        result = run_tour(
            nav, stops, make_pose, TaskResult,
            dwell_sec=dwell_sec, max_retries=max_retries,
            status=nav.publish_status, say=nav.say, is_free=nav.is_free, spot_ok=nav.is_open,
            clear_wait_sec=clear_wait_sec, near_dist=near_dist,
            cancelled=lambda: nav.cancel_requested,
            spin=lambda timeout: rclpy.spin_once(nav, timeout_sec=timeout),
        )
        exit_code = 0 if result.ok else 2
    except KeyboardInterrupt:
        nav.get_logger().warning('Ctrl+C: 이동을 취소합니다')
        nav.cancelTask()
        exit_code = 130
    finally:
        nav.destroy_node()
        rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
