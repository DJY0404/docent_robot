import os
import rclpy
from geometry_msgs.msg import PointStamped,PoseStamped
from docent_robot.call_plan import CallQueue, find_exhibit
from docent_robot.call_runner import call_tour
from docent_robot.tour_node import TourNavigator
from ament_index_python.packages import get_package_share_directory
from docent_robot.tour_plan import load_tour,yaw_deg_to_quat
from nav2_simple_commander.robot_navigator import TaskResult

class CallNavigator(TourNavigator):


    def __init__(self):
        super().__init__(node_name='call_navigator',prefix='/call')
        self.ready_queue = CallQueue()
        self.stops = []
        self.max_dist = 1.5
        self._call_req_sub = self.create_subscription(PointStamped,'/call/request',self._on_request,10)
    
    def _on_request(self,msg):
        x,y= msg.point.x, msg.point.y
        stop = find_exhibit(x,y,self.stops,self.max_dist)
        if stop is None:
            self.publish_status('REJECTED not_near_exhibit')
            return
    
        if self.ready_queue.add(stop):
            self.publish_status(f'QUEUED {stop.id}')
        else:
            self.publish_status(f'REJECTED duplicate {stop.id}')
            
    def reset_cancel(self):
        self._cancel_requested = False
    
    
def main(args=None):
    rclpy.init(args=args)
    nav = CallNavigator()
    default_file = os.path.join(get_package_share_directory('docent_robot'), 'data', 'tour.yaml')
    nav.declare_parameter('tour_file', default_file)
    nav.declare_parameter('dwell_sec', 5.0)
    nav.declare_parameter('max_retries', 1)
    nav.declare_parameter('clear_wait_sec', 10.0)   # 비켜 달라고 한 뒤 기다리는 시간
    nav.declare_parameter('near_dist', 1.5)         # 이 거리 안에서 자리가 막혀 있으면 멈추고 요청
    nav.declare_parameter('nearby_max_cost', 30)    # 근처 빈자리로 고를 칸의 최대 비용(0~98). 낮을수록 넓은 곳
    nav.declare_parameter('max_dist',1.5)
    
    tour_file = nav.get_parameter('tour_file').value
    dwell_sec = float(nav.get_parameter('dwell_sec').value)
    max_retries = int(nav.get_parameter('max_retries').value)
    clear_wait_sec = float(nav.get_parameter('clear_wait_sec').value)
    near_dist = float(nav.get_parameter('near_dist').value)
    nav.nearby_max_cost = int(nav.get_parameter('nearby_max_cost').value)
    nav.max_dist = float(nav.get_parameter('max_dist').value)
    
    try:
        frame_id, stops = load_tour(tour_file)
    except (OSError, ValueError) as err:
        nav.get_logger().error(f'순회 데이터를 읽을 수 없습니다: {err}')
        nav.destroy_node()
        rclpy.shutdown()
        return 1
    
    nav.stops = stops
    home = None
    for stop in stops:
        if stop.id == 'HOME':
            home=stop
    if home is None:
        nav.get_logger().error(f'{tour_file}에 HOME지점이 없습니다.')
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

    nav.get_logger().info(f'작품 {len(stops)}, HOME({home.x},{home.y})')
    nav.get_logger().info('NAV2 활성화 대기 중')
    nav.waitUntilNav2Active()
    try:
        call_tour(    
        nav.ready_queue,
        home,
        nav,
        make_pose,
        TaskResult,
        dwell_sec=dwell_sec,
        max_retries=max_retries,
        status=nav.publish_status,
        cancelled=lambda: nav.cancel_requested,
        spin=lambda timeout: rclpy.spin_once(nav,timeout_sec=timeout),
        on_arrive=lambda stop:nav.say(f'안녕하세요. {stop.name} 앞입니다.'),
        is_free=nav.is_free,
        say=nav.say,
        clear_wait_sec=clear_wait_sec,
        near_dist=near_dist,
        spot_ok=nav.is_open,
        keep_running=rclpy.ok,
        ack_canceled=nav.reset_cancel
        )
    except KeyboardInterrupt:
        nav.get_logger().warning('Ctrl+C: 이동을 취소합니다')
        nav.cancelTask()
    finally:
        nav.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())