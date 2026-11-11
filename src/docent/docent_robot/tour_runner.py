"""순회 로직: 지점을 하나씩 방문하고, 자리가 막혔으면 다른 자리를 찾고, 취소를 처리한다.

이 파일도 ROS 를 import 하지 않는다. 필요한 것들은 모두 인자로 받는다.
  nav        : goToPose / isTaskComplete / getFeedback / getResult / cancelTask 를 가진 객체
               (실제로는 Nav2 의 BasicNavigator, 시험에서는 가짜 객체)
  make_pose  : Stop -> 목표 자세 메시지
  TaskResult : SUCCEEDED / CANCELED / FAILED 를 가진 열거형
  is_free    : (x, y) -> 로봇이 그 자리에 설 수 있는가 (실제로는 Nav2 비용지도 조회)
이렇게 하면 '이동을 어떻게 시키는가'(Nav2)와 '무엇을 어떤 순서로 하는가'(순회)가 분리된다.

정차 자리가 막혔을 때 (작품은 건너뛰지 않는 것이 원칙)
  1. 1순위 자리(먼저 닿는 쪽 옆)로 간다. 가까이 와서 사람이 서 있으면 멈추고
     비켜 달라고 요청한 뒤 clear_wait_sec 동안 기다린다. 비켜 주면 그 자리로 간다.
  2. 비켜 주지 않으면 2순위 자리(반대편 옆)로 간다. (요청하지 않는다)
  3. 거기도 막혀 있으면 1순위 자리 근처의 빈자리 중 가까운 곳으로 간다.
  4. 갈 수 있는 자리가 하나도 없을 때만 건너뛴다(SKIPPED).
"""
import math
import time
from dataclasses import dataclass, field

from docent_robot.tour_plan import nearby_spots

ARRIVED, BLOCKED, FAILED, CANCELED = 'arrived', 'blocked', 'failed', 'canceled'


@dataclass
class TourResult:
    visited: list = field(default_factory=list)   # 도착한 지점 id
    skipped: list = field(default_factory=list)   # 어느 자리에도 서지 못해 건너뛴 지점 id
    canceled: bool = False                        # 중간에 취소되었는가
    spot: dict = field(default_factory=dict)      # 지점 id -> 실제로 선 자리 (primary / alt / nearby)

    @property
    def ok(self):
        return not self.canceled and not self.skipped


def default_ask_text(stop):
    return f'안녕하세요. 이 자리에서 {stop.name} 해설을 하려고 합니다. 잠시만 자리를 비켜 주시겠어요?'


class _Canceled(Exception):
    """순회 취소: 어느 깊이에서든 바로 빠져나가기 위해 쓴다."""


def run_tour(nav, stops, make_pose, task_result, *,
             dwell_sec=5.0, max_retries=1, feedback_period=2.0,
             status=print, cancelled=lambda: False,
             spin=lambda timeout: time.sleep(timeout), on_arrive=None,
             now=time.monotonic, is_free=lambda x, y: True, say=None,
             clear_wait_sec=10.0, near_dist=1.5, max_nearby=6, ask_text=default_ask_text,
             spot_ok=None):
    """stops 를 순서대로 방문한다. 결과는 TourResult 로 돌려준다.

    dwell_sec        도착 후 머무는 시간(초). 나중에 '요약 읽어 주기' 자리가 된다.
    max_retries      이동 실패(막힘이 아닌 실패) 시 같은 자리를 다시 시도하는 횟수
    status(text)     진행 상황을 알리는 함수 (로그, 토픽 발행 등)
    cancelled()      True 가 되면 즉시 이동을 취소하고 끝낸다
    spin(timeout)    대기하는 동안 ROS 콜백(취소 서비스, 비용지도 수신 등)을 처리하는 함수
    on_arrive(stop)  도착했을 때 호출할 함수 (선택). stop 의 x, y 는 실제로 선 자리다.
    is_free(x, y)    그 자리에 설 수 있는가 (사람·장애물·관람 띠가 없는가)
    say(text)        관람객에게 말하기 (음성/패널). 없으면 status 로만 알린다.
    clear_wait_sec   비켜 달라고 요청한 뒤 기다리는 최대 시간(초)
    near_dist        이 거리(m) 안에 들어왔을 때 자리가 막혀 있으면 멈추고 요청한다
    max_nearby       근처 빈자리를 최대 몇 곳까지 시도할지
    spot_ok(x, y)    근처 빈자리로 고를 만한가 (선택). 겨우 설 수 있는 칸이 아니라 벽·사람과 여유가 있는 칸.
                     없으면 is_free 를 쓴다.
    """
    result = TourResult()
    say = say or (lambda text: status(f'SAY {text}'))
    last = {'near': False}      # 마지막 이동에서 목표 가까이(near_dist 안)까지 왔는가
    spot_ok = spot_ok or is_free

    def stop_nav():
        """이동을 취소하고, Nav2 가 취소를 끝낼 때까지 기다린다.

        끝나기 전에 새 목표를 보내면 Nav2 가 정리하던 중이라 새 목표까지 중단(abort)해 버린다.
        """
        nav.cancelTask()
        end = now() + 3.0
        while not nav.isTaskComplete() and now() < end:
            spin(0.05)

    def check_cancel():
        if cancelled():
            raise _Canceled()

    def wait(seconds, until=lambda: False):
        """seconds 동안(또는 until() 이 True 가 될 때까지) 콜백을 돌리며 기다린다. until 결과를 돌려준다."""
        end = now() + seconds
        while now() < end:
            check_cancel()
            if until():
                return True
            spin(0.1)
        return until()

    def distance_to(feedback, target):
        """피드백의 현재 위치로 목표까지 직선거리. 위치가 없으면 남은 경로 길이를 쓴다."""
        try:
            p = feedback.current_pose.pose.position
            return math.hypot(p.x - target.x, p.y - target.y)
        except AttributeError:
            return getattr(feedback, 'distance_remaining', float('inf'))

    def go(target):
        """target 자리로 한 번 이동한다. ARRIVED / BLOCKED / FAILED 를 돌려준다 (취소는 예외)."""
        status(f'MOVING {target.id} to=({target.x:.2f},{target.y:.2f})')
        nav.goToPose(make_pose(target))
        last_report = now()
        last['near'] = False
        while not nav.isTaskComplete():
            if cancelled():
                stop_nav()
                raise _Canceled()
            feedback = nav.getFeedback()
            if feedback is not None:
                last['near'] = distance_to(feedback, target) <= near_dist
                if last['near'] and not is_free(target.x, target.y):
                    stop_nav()                  # 사람 앞까지 밀고 들어가지 않고 여기서 멈춘다
                    return BLOCKED
                if now() - last_report >= feedback_period:
                    status(f'MOVING {target.id} remaining={feedback.distance_remaining:.2f}m')
                    last_report = now()
        outcome = nav.getResult()
        if outcome == task_result.SUCCEEDED:
            return ARRIVED
        if outcome == task_result.CANCELED:
            raise _Canceled()                   # 외부에서 Nav2 목표를 취소한 경우
        return FAILED if is_free(target.x, target.y) else BLOCKED

    def try_spot(target):
        """막힘이 아닌 실패는 max_retries 번 다시 시도한다."""
        for attempt in range(1 + max_retries):
            outcome = go(target)
            if outcome != FAILED:
                return outcome
            status(f'FAILED {target.id} attempt={attempt + 1}')
        return FAILED

    def visit(stop):
        """stop 에 설 자리를 찾아 도착한다. 실제로 선 자리 이름을 돌려준다 (없으면 None)."""
        # 1) 1순위 자리
        outcome = try_spot(stop)
        if outcome == ARRIVED:
            return 'primary', stop
        if outcome == BLOCKED:
            status(f'BLOCKED {stop.id} (primary)')
            if not last['near']:
                # 멀리서 막힌 것을 알았다 → 말이 들리도록 근처 빈자리까지 먼저 다가간다
                for x, y in nearby_spots(stop.x, stop.y, radii=(0.7, 1.0, 1.3)):
                    if spot_ok(x, y):
                        status(f'APPROACH {stop.id}')
                        try_spot(stop.moved(x, y))
                        break
            status(f'ASK_CLEAR {stop.id}')
            say(ask_text(stop))
            if wait(clear_wait_sec, until=lambda: is_free(stop.x, stop.y)):
                status(f'CLEARED {stop.id}')
                if try_spot(stop) == ARRIVED:
                    return 'primary', stop
            else:
                status(f'NOT_CLEARED {stop.id} after {clear_wait_sec:.0f}s')

        # 2) 2순위 자리 (반대편 옆)
        if stop.alt is not None:
            alt = stop.moved(*stop.alt)
            status(f'ALT_STAND {stop.id}')
            if not is_free(alt.x, alt.y):
                status(f'BLOCKED {stop.id} (alt)')     # 이미 막힌 게 보이면 가지 않는다
            elif try_spot(alt) == ARRIVED:
                return 'alt', alt
            else:
                status(f'BLOCKED {stop.id} (alt)')

        # 3) 1순위 자리 근처의 빈자리 (가까운 순)
        status(f'NEARBY_FREE {stop.id}')
        tried = 0
        for x, y in nearby_spots(stop.x, stop.y):
            if tried >= max_nearby:
                break
            if not spot_ok(x, y):
                continue
            tried += 1
            spot = stop.moved(x, y)
            if try_spot(spot) == ARRIVED:
                return 'nearby', spot
        return None, None

    try:
        for index, stop in enumerate(stops, start=1):
            check_cancel()
            status(f'[{index}/{len(stops)}] {stop.id} ({stop.name})')
            where, spot = visit(stop)
            if spot is None:
                result.skipped.append(stop.id)
                status(f'SKIPPED {stop.id} (설 수 있는 자리를 찾지 못함)')
                continue

            result.visited.append(stop.id)
            result.spot[stop.id] = where
            status(f'ARRIVED {stop.id} ({where})')
            if on_arrive is not None:
                on_arrive(spot)
            wait(dwell_sec)                 # 머무는 동안에도 취소를 받는다
    except _Canceled:
        result.canceled = True
        status(f'CANCELED (visited={result.visited})')
        return result

    status('DONE' if result.ok else f'DONE with skipped={result.skipped}')
    return result
