"""순회 계획 데이터: 파일을 읽어 '어디를 어떤 순서로 갈지' 목록으로 만든다.

ROS 를 전혀 쓰지 않는다. 그래서 ROS 없이도 시험할 수 있고,
나중에 투어 매니저나 화면이 같은 데이터를 그대로 읽을 수 있다.
"""
import math
from dataclasses import dataclass, replace

import yaml


@dataclass(frozen=True)
class Stop:
    """한 번 멈추는 지점. 좌표는 지도(map) 기준이다.

    x, y, yaw_deg = 1순위 정차점. alt = 2순위 정차점 (x, y, yaw_deg) 또는 None.
    """
    id: str
    name: str
    x: float
    y: float
    yaw_deg: float
    alt: tuple = None

    def moved(self, x, y, yaw_deg=None):
        """같은 지점(id, 이름)이지만 실제로 서는 자리만 바꾼 Stop 을 돌려준다."""
        return replace(self, x=float(x), y=float(y),
                       yaw_deg=self.yaw_deg if yaw_deg is None else float(yaw_deg))


def yaw_deg_to_quat(yaw_deg):
    """평면 회전각(도) -> 쿼터니언 (z, w). 평면 로봇은 z축 회전만 쓰므로 x=y=0.

    ROS 의 자세는 각도가 아니라 쿼터니언으로 표현한다.
    z축으로 yaw 만큼 돌린 쿼터니언은 (0, 0, sin(yaw/2), cos(yaw/2)) 이다.
    """
    half = math.radians(yaw_deg) / 2.0
    return math.sin(half), math.cos(half)


def _pose(src, path, pid):
    try:
        return float(src['x']), float(src['y']), float(src.get('yaw_deg', 0.0))
    except (KeyError, TypeError, ValueError, AttributeError) as err:
        raise ValueError(f'{path}: {pid!r} 의 x, y, yaw_deg 를 확인하세요 ({err})') from err


def load_tour(path):
    """tour.yaml 을 읽어 (frame_id, 순서대로 방문할 Stop 목록)을 돌려준다.

    형식 오류는 조용히 넘기지 않고 ValueError 로 알린다
    (좌표가 비어 있는 채로 로봇이 엉뚱한 곳으로 가는 일을 막기 위해).
    """
    with open(path, encoding='utf-8') as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ValueError(f'{path}: 최상위가 딕셔너리여야 합니다')

    frame_id = data.get('frame_id', 'map')
    points = data.get('points')
    order = data.get('tour')
    if not points or not isinstance(points, dict):
        raise ValueError(f'{path}: points 항목이 비어 있습니다')
    if not order or not isinstance(order, list):
        raise ValueError(f'{path}: tour 순서 목록이 비어 있습니다')

    stops = []
    for pid in order:
        if pid not in points:
            raise ValueError(f'{path}: tour 의 {pid!r} 가 points 에 없습니다')
        p = points[pid]
        if not isinstance(p, dict):
            raise ValueError(f'{path}: {pid!r} 의 x, y, yaw_deg 를 확인하세요')
        x, y, yaw = _pose(p, path, pid)
        alt = _pose(p['alt'], path, f'{pid}.alt') if p.get('alt') is not None else None
        stops.append(Stop(id=str(pid), name=str(p.get('name', pid)), x=x, y=y, yaw_deg=yaw, alt=alt))
    return frame_id, stops


def nearby_spots(x, y, radii=(0.4, 0.7, 1.0, 1.3, 1.6), step_deg=30):
    """(x, y) 둘레의 후보 자리들을 가까운 순으로 돌려준다 (빈자리 찾기용).

    빈자리인지는 여기서 판단하지 않는다(그건 비용지도가 안다). 후보만 만든다.
    """
    spots = []
    for r in radii:
        for k in range(0, 360, step_deg):
            a = math.radians(k)
            spots.append((round(x + r * math.cos(a), 3), round(y + r * math.sin(a), 3)))
    return spots


class CostGrid:
    """Nav2 비용지도(nav_msgs/OccupancyGrid 의 값)를 좌표로 조회한다. ROS 없이 쓸 수 있다.

    OccupancyGrid 값: 0(빈칸) ~ 100(장애물), -1(모름).
    Nav2 비용 253(로봇 중심이 여기 오면 몸이 닿음) → 99, 254(장애물) → 100 으로 바뀌어 들어온다.
    키프아웃(관람 띠)도 비용지도에 장애물로 표시되므로 여기서 함께 걸러진다.
    """

    BLOCKED = 99   # 이 값 이상이면 로봇 중심이 설 수 없다

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        self.width, self.height = int(width), int(height)
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin_x), float(origin_y)
        self.data = data

    def cost(self, x, y):
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        if not (0 <= col < self.width and 0 <= row < self.height):
            return None                               # 지도 밖
        return self.data[row * self.width + col]       # OccupancyGrid 는 아래 줄(row 0)부터 저장

    def is_free(self, x, y):
        """로봇 중심이 (x, y)에 설 수 있는가. 지도 밖이나 모르는 칸은 서지 않는다."""
        c = self.cost(x, y)
        return c is not None and 0 <= c < self.BLOCKED

    def is_open(self, x, y, max_cost=30):
        """빈자리 후보로 고를 만한가: 설 수 있을 뿐 아니라 부풀린 비용이 max_cost 이하(벽·사람과 여유가 있음).

        기본 파라미터(inflation_radius 0.7, cost_scaling_factor 4.5)에서 30 은
        가장 가까운 장애물까지 약 0.55 m (로봇 외곽 기준 약 0.28 m 여유)에 해당한다.
        """
        c = self.cost(x, y)
        return c is not None and 0 <= c <= max_cost
