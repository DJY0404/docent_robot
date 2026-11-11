"""순회 로직 시험 (ROS 없이 실행): python3 tests/test_tour_logic.py"""
import math
import os
import sys
import tempfile
import unittest
from enum import Enum

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from docent_robot.tour_plan import CostGrid, Stop, load_tour, nearby_spots, yaw_deg_to_quat  # noqa: E402
from docent_robot.tour_runner import run_tour  # noqa: E402

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


class TaskResult(Enum):
    SUCCEEDED = 1
    CANCELED = 2
    FAILED = 3


class Feedback:
    def __init__(self, distance=1.0):
        self.distance_remaining = distance


class FakeNav:
    """미리 정한 결과 순서대로 응답하는 가짜 내비게이터."""

    def __init__(self, outcomes, polls_per_goal=3, distance=1.0):
        self.outcomes = list(outcomes)   # 목표 하나당 결과 하나
        self.polls_per_goal = polls_per_goal
        self.distance = distance          # 피드백의 남은 거리 (near_dist 기본 1.5 보다 작으면 '가까이 옴')
        self.goals = []
        self.cancel_calls = 0
        self._polls = 0
        self._current = None

    def goToPose(self, pose):
        self.goals.append(pose)
        self._current = self.outcomes.pop(0)
        self._polls = 0

    def isTaskComplete(self):
        self._polls += 1
        return self._polls > self.polls_per_goal

    def getFeedback(self):
        return Feedback(self.distance)

    def getResult(self):
        return self._current

    def cancelTask(self):
        self.cancel_calls += 1


class FakeClock:
    """시간이 호출될 때마다 흐르는 가짜 시계 (대기 시간을 실제로 기다리지 않게 한다)."""

    def __init__(self, step=0.5):
        self.t = 0.0
        self.step = step

    def __call__(self):
        self.t += self.step
        return self.t


STOPS = [Stop('A', 'a', 1, 1, 0), Stop('B', 'b', 2, 2, 90), Stop('C', 'c', 3, 3, 180)]


def run(nav, **kw):
    log = []
    kw.setdefault('now', FakeClock())
    kw.setdefault('spin', lambda t: None)
    result = run_tour(nav, STOPS, lambda s: s.id, TaskResult, dwell_sec=1.0,
                      status=log.append, **kw)
    return result, log


class RunnerTests(unittest.TestCase):
    def test_all_succeed(self):
        nav = FakeNav([TaskResult.SUCCEEDED] * 3)
        result, log = run(nav)
        self.assertEqual(result.visited, ['A', 'B', 'C'])
        self.assertTrue(result.ok)
        self.assertEqual(nav.goals, ['A', 'B', 'C'])
        self.assertEqual(log[-1], 'DONE')

    def test_retry_then_success(self):
        nav = FakeNav([TaskResult.FAILED, TaskResult.SUCCEEDED, TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        result, _ = run(nav, max_retries=1)
        self.assertEqual(result.visited, ['A', 'B', 'C'])
        self.assertEqual(nav.goals, ['A', 'A', 'B', 'C'])   # A 를 두 번 시도

    def test_failed_primary_goes_to_nearby_spot(self):
        """막히지 않았는데 재시도까지 실패하면 건너뛰지 않고 근처 빈자리로 간다."""
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.FAILED, TaskResult.FAILED,
                       TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        result, log = run(nav, max_retries=1)
        self.assertEqual(result.visited, ['A', 'B', 'C'])
        self.assertEqual(result.spot['B'], 'nearby')
        self.assertTrue(result.ok)
        self.assertIn('NEARBY_FREE B', log)

    def test_no_retry(self):
        nav = FakeNav([TaskResult.FAILED, TaskResult.SUCCEEDED, TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        result, _ = run(nav, max_retries=0)
        self.assertEqual(result.spot['A'], 'nearby')
        self.assertEqual(nav.goals, ['A', 'A', 'B', 'C'])   # A 1순위 1번, A 근처 빈자리 1번

    def test_skip_only_when_no_free_spot(self):
        """어디에도 설 수 없을 때만 건너뛴다."""
        nav = FakeNav([TaskResult.SUCCEEDED] * 3)    # B 로는 출발했다가 가까이서 막힌 것을 보고 멈춘다
        blocked = {'B'}

        def is_free(x, y):
            return (x, y) in {(1, 1), (3, 3)}   # A, C 자리만 비어 있고 B(2,2)와 그 주변은 모두 막힘

        result, log = run(nav, is_free=is_free)
        self.assertEqual(result.visited, ['A', 'C'])
        self.assertEqual(result.skipped, list(blocked))
        self.assertFalse(result.ok)
        self.assertIn('DONE with skipped=[\'B\']', log[-1])

    def test_cancel_while_moving(self):
        nav = FakeNav([TaskResult.SUCCEEDED] * 3, polls_per_goal=100)
        calls = {'n': 0}

        def cancelled():
            calls['n'] += 1
            return nav.goals == ['A'] and nav._polls >= 3   # A 로 이동 중 3번째 확인에서 취소

        result, log = run(nav, cancelled=cancelled)
        self.assertTrue(result.canceled)
        self.assertEqual(nav.cancel_calls, 1)
        self.assertEqual(nav.goals, ['A'])           # B, C 로는 출발하지 않음
        self.assertEqual(result.visited, [])
        self.assertTrue(any(line.startswith('CANCELED') for line in log))

    def test_cancel_during_dwell(self):
        nav = FakeNav([TaskResult.SUCCEEDED] * 3)
        state = {'arrived': False}

        def on_arrive(stop):
            state['arrived'] = True

        result, _ = run(nav, on_arrive=on_arrive, cancelled=lambda: state['arrived'])
        self.assertTrue(result.canceled)
        self.assertEqual(result.visited, ['A'])     # A 에는 도착했고 머무는 중에 취소
        self.assertEqual(nav.cancel_calls, 0)        # 이동 중이 아니므로 cancelTask 는 불필요
        self.assertEqual(nav.goals, ['A'])

    def test_nav_reports_canceled(self):
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.CANCELED, TaskResult.SUCCEEDED])
        result, _ = run(nav)
        self.assertTrue(result.canceled)
        self.assertEqual(result.visited, ['A'])
        self.assertEqual(nav.goals, ['A', 'B'])

    def test_cancel_before_start(self):
        nav = FakeNav([])
        result, _ = run(nav, cancelled=lambda: True)
        self.assertTrue(result.canceled)
        self.assertEqual(nav.goals, [])

    def test_on_arrive_order(self):
        nav = FakeNav([TaskResult.SUCCEEDED] * 3)
        seen = []
        run(nav, on_arrive=lambda s: seen.append(s.id))
        self.assertEqual(seen, ['A', 'B', 'C'])

    def test_feedback_reported(self):
        nav = FakeNav([TaskResult.SUCCEEDED] * 3, polls_per_goal=6)
        _, log = run(nav, feedback_period=1.0)
        self.assertTrue(any('remaining=1.00m' in line for line in log))


P = Stop('E1', '전시 1', 0.0, 0.0, 90, alt=(4.0, 0.0, -90))   # 1순위 (0,0), 2순위 (4,0)


class Scenario:
    """막힌 자리 시나리오: blocked 에 든 자리는 막혀 있다. clear_after 번 확인한 뒤 1순위가 비워진다."""

    def __init__(self, blocked, clear_after=None):
        self.blocked = set(blocked)
        self.clear_after = clear_after
        self.checks_after_ask = 0
        self.said = []

    def say(self, text):
        self.said.append(text)

    def is_free(self, x, y):
        if self.said and self.clear_after is not None:
            self.checks_after_ask += 1
            if self.checks_after_ask > self.clear_after:
                self.blocked.discard((0.0, 0.0))
        return (round(x, 3), round(y, 3)) not in self.blocked


def run_one(nav, sc, **kw):
    log = []
    result = run_tour(nav, [P], lambda s: (round(s.x, 3), round(s.y, 3)), TaskResult,
                      dwell_sec=1.0, status=log.append, is_free=sc.is_free, say=sc.say,
                      now=FakeClock(0.1), spin=lambda t: None, clear_wait_sec=3.0, **kw)
    return result, log


class StandSelectionTests(unittest.TestCase):
    def test_free_primary(self):
        nav = FakeNav([TaskResult.SUCCEEDED])
        result, _ = run_one(nav, Scenario([]))
        self.assertEqual(result.spot, {'E1': 'primary'})
        self.assertEqual(nav.goals, [(0.0, 0.0)])

    def test_visitor_moves_after_request(self):
        """1순위에 사람이 있다 → 멈춰서 요청 → 비켜 주면 1순위로 간다."""
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        sc = Scenario([(0.0, 0.0)], clear_after=5)
        result, log = run_one(nav, sc)
        self.assertEqual(result.spot, {'E1': 'primary'})
        self.assertEqual(len(sc.said), 1)                   # 한 번 요청
        self.assertEqual(nav.cancel_calls, 1)               # 다가가다 멈춤
        self.assertEqual(nav.goals, [(0.0, 0.0), (0.0, 0.0)])
        self.assertIn('CLEARED E1', log)

    def test_visitor_stays_go_to_alt(self):
        """비켜 주지 않으면 반대편 옆(2순위)으로 간다. 2순위에서는 요청하지 않는다."""
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        sc = Scenario([(0.0, 0.0)])
        result, log = run_one(nav, sc)
        self.assertEqual(result.spot, {'E1': 'alt'})
        self.assertEqual(nav.goals, [(0.0, 0.0), (4.0, 0.0)])
        self.assertEqual(len(sc.said), 1)
        self.assertIn('NOT_CLEARED E1 after 3s', log)
        self.assertTrue(result.ok)

    def test_both_sides_taken_go_nearby(self):
        """양쪽 옆이 모두 막혔으면 1순위 근처의 빈자리 중 가장 가까운 곳으로 간다."""
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        first_nearby = nearby_spots(0.0, 0.0)[1]            # [0] 을 막아 두고 그다음을 기대
        sc = Scenario([(0.0, 0.0), (4.0, 0.0), nearby_spots(0.0, 0.0)[0]])
        result, log = run_one(nav, sc)
        self.assertEqual(result.spot, {'E1': 'nearby'})
        self.assertEqual(nav.goals, [(0.0, 0.0), first_nearby])   # 막힌 2순위로는 가지 않음
        self.assertIn('BLOCKED E1 (alt)', log)
        self.assertTrue(result.ok)

    def test_blocked_seen_from_far_approaches_first(self):
        """멀리서 Nav2 가 막힘으로 실패하면, 근처 빈자리까지 다가가서 요청한다."""
        nav = FakeNav([TaskResult.FAILED, TaskResult.SUCCEEDED, TaskResult.SUCCEEDED], distance=5.0)
        sc = Scenario([(0.0, 0.0)])
        result, log = run_one(nav, sc)
        self.assertIn('APPROACH E1', log)
        self.assertLess(log.index('APPROACH E1'), log.index('ASK_CLEAR E1'))
        self.assertEqual(nav.goals[1], nearby_spots(0.0, 0.0, radii=(0.7,))[0])
        self.assertEqual(result.spot, {'E1': 'alt'})

    def test_nearby_prefers_open_spot(self):
        """근처 빈자리는 spot_ok 를 통과한 곳만 고른다 (벽·사람에 바짝 붙은 칸 제외)."""
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        sc = Scenario([(0.0, 0.0), (4.0, 0.0)])
        cramped = set(nearby_spots(0.0, 0.0)[:5])
        result, _ = run_one(nav, sc, spot_ok=lambda x, y: sc.is_free(x, y) and (x, y) not in cramped)
        self.assertEqual(result.spot, {'E1': 'nearby'})
        self.assertEqual(nav.goals[1], nearby_spots(0.0, 0.0)[5])

    def test_waits_for_cancel_to_finish(self):
        """막혀서 멈출 때 취소가 끝날 때까지 기다린 뒤 다음 목표를 보낸다."""
        nav = FakeNav([TaskResult.SUCCEEDED, TaskResult.SUCCEEDED])
        sent_while_busy = []
        original = nav.goToPose

        def go(pose):
            # 직전 목표가 아직 끝나지 않았는데(polls 가 남았는데) 새 목표를 보내는가
            sent_while_busy.append(bool(nav.goals) and nav._polls <= nav.polls_per_goal)
            original(pose)
        nav.goToPose = go
        run_one(nav, Scenario([(0.0, 0.0)]))
        self.assertEqual(sent_while_busy, [False, False])

    def test_cancel_while_waiting_for_visitor(self):
        nav = FakeNav([TaskResult.SUCCEEDED])
        sc = Scenario([(0.0, 0.0)])
        result, _ = run_one(nav, sc, cancelled=lambda: bool(sc.said))
        self.assertTrue(result.canceled)
        self.assertEqual(result.visited, [])
        self.assertEqual(len(nav.goals), 1)                 # 2순위로 출발하지 않음


class CostGridTests(unittest.TestCase):
    def grid(self):
        # 4 x 3 칸, 0.5 m, 원점 (-1, -1). 아래 줄(row 0)부터 저장.
        data = [0, 0, 0, 0,
                0, 99, 50, -1,
                0, 0, 100, 0]
        return CostGrid(4, 3, 0.5, -1.0, -1.0, data)

    def test_lookup(self):
        g = self.grid()
        self.assertEqual(g.cost(-0.9, -0.9), 0)       # row 0, col 0
        self.assertEqual(g.cost(-0.4, -0.4), 99)      # row 1, col 1
        self.assertEqual(g.cost(0.1, 0.1), 100)       # row 2, col 2
        self.assertIsNone(g.cost(5, 5))

    def test_is_open(self):
        g = self.grid()
        self.assertTrue(g.is_open(-0.9, -0.9))
        self.assertFalse(g.is_open(0.1, -0.4))        # 50 > 30: 설 수는 있지만 장애물에 가까움
        self.assertTrue(g.is_open(0.1, -0.4, max_cost=60))

    def test_is_free(self):
        g = self.grid()
        self.assertTrue(g.is_free(-0.9, -0.9))
        self.assertTrue(g.is_free(0.1, -0.4))         # 50 = 부풀린 비용, 서도 됨
        self.assertFalse(g.is_free(-0.4, -0.4))       # 99 = 몸이 닿음
        self.assertFalse(g.is_free(0.6, -0.4))        # -1 = 모름
        self.assertFalse(g.is_free(5, 5))             # 지도 밖


class PlanTests(unittest.TestCase):
    def write(self, text):
        fh = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False, encoding='utf-8')
        fh.write(text)
        fh.close()
        self.addCleanup(os.unlink, fh.name)
        return fh.name

    def test_packaged_tour_loads(self):
        frame, stops = load_tour(os.path.join(PKG, 'data', 'tour.yaml'))
        self.assertEqual(frame, 'map')
        self.assertEqual([s.id for s in stops],
                         ['ENTRANCE', 'E1', 'E2', 'E3', 'E4', 'E5', 'ENTRANCE', 'HOME'])
        e1 = stops[1]
        self.assertEqual((e1.x, e1.y, e1.yaw_deg), (-1.7, 0.13, 72.0))
        self.assertEqual(e1.alt, (-1.7, 2.27, -72.0))
        self.assertIsNone(stops[0].alt)                 # 입구에는 2순위가 없다

    def test_packaged_tour_matches_design_offset(self):
        """tour.yaml 의 임시 좌표가 exhibits.yaml(월드 좌표) + (3.5, 3.2) 와 일치하는지."""
        import yaml
        with open(os.path.join(PKG, 'data', 'exhibits.yaml'), encoding='utf-8') as fh:
            world = yaml.safe_load(fh)
        _, stops = load_tour(os.path.join(PKG, 'data', 'tour.yaml'))
        by_id = {s.id: s for s in stops}
        for ex in world['exhibits']:
            s = by_id[ex['id']]
            self.assertAlmostEqual(s.x, ex['pose']['x'] + 3.5, places=6, msg=ex['id'])
            self.assertAlmostEqual(s.y, ex['pose']['y'] + 3.2, places=6, msg=ex['id'])
            self.assertAlmostEqual(s.yaw_deg % 360, ex['pose']['yaw_deg'] % 360, places=6, msg=ex['id'])
            self.assertAlmostEqual(s.alt[0], ex['alt_pose']['x'] + 3.5, places=6, msg=ex['id'])
            self.assertAlmostEqual(s.alt[1], ex['alt_pose']['y'] + 3.2, places=6, msg=ex['id'])
        ent = world['points']['ENTRANCE']
        self.assertAlmostEqual(by_id['ENTRANCE'].x, ent['x'] + 3.5)
        self.assertAlmostEqual(by_id['ENTRANCE'].y, ent['y'] + 3.2)

    def test_stands_beside_case_outside_view_band(self):
        """정차점은 전시대 옆, 관람 띠 밖이며 1순위가 순회 방향에서 먼저 닿는 쪽이다."""
        sys.path.insert(0, os.path.join(PKG, 'tools'))
        import generate_assets as G
        for eid in G.EXHIBITS:
            b = G.view_band(eid)
            for x, y, _ in G.stands(eid):
                # 로봇 원(반경 0.27)이 관람 띠와 겹치지 않는다
                dx = max(b[0] - x, 0, x - b[1])
                dy = max(b[2] - y, 0, y - b[3])
                self.assertGreaterEqual(math.hypot(dx, dy), G.FOOTPRINT_R, eid)
            (px, py, _), (ax, ay, _) = G.stands(eid)
            tx, ty = G.TOUR_DIR[eid]
            self.assertLess(px * tx + py * ty, ax * tx + ay * ty, eid)   # 진행 방향으로 1순위가 앞

    def test_keepout_mask_marks_view_bands(self):
        mask = os.path.join(PKG, 'maps', 'keepout_mask.pgm')
        if not os.path.exists(mask):
            self.skipTest('maps/keepout_mask.pgm 없음 (generate_assets.py 실행 필요)')
        import yaml
        with open(os.path.join(PKG, 'maps', 'keepout_mask.yaml'), encoding='utf-8') as fh:
            meta = yaml.safe_load(fh)
        with open(mask, 'rb') as fh:
            fh.readline()
            w, h = map(int, fh.readline().split())
            fh.readline()
            px = fh.read()

        def value(mx, my):
            col = int((mx - meta['origin'][0]) / meta['resolution'])
            row = h - 1 - int((my - meta['origin'][1]) / meta['resolution'])
            return px[row * w + col]
        _, stops = load_tour(os.path.join(PKG, 'data', 'tour.yaml'))
        for s in stops:
            self.assertEqual(value(s.x, s.y), 254, s.id)          # 정차점은 비어 있음
            if s.alt:
                self.assertEqual(value(s.alt[0], s.alt[1]), 254, s.id)
        self.assertEqual(value(-5.0 + 3.5, -2.0 + 3.2), 0)        # E1 관람 띠 한가운데(월드 -5.0, -2.0)

    def test_alt_parse_error(self):
        path = self.write('points: {A: {x: 0, y: 0, alt: {x: 1}}}\ntour: [A]\n')
        with self.assertRaises(ValueError):
            load_tour(path)

    def test_nearby_spots_sorted(self):
        spots = nearby_spots(1.0, 2.0)
        d = [round(math.hypot(x - 1.0, y - 2.0), 2) for x, y in spots]   # 좌표 반올림 오차 무시
        self.assertEqual(d, sorted(d))
        self.assertAlmostEqual(d[0], 0.4, places=3)

    def test_unknown_id(self):
        path = self.write('points: {A: {x: 0, y: 0}}\ntour: [A, B]\n')
        with self.assertRaises(ValueError):
            load_tour(path)

    def test_missing_coordinate(self):
        path = self.write('points: {A: {x: 0}}\ntour: [A]\n')
        with self.assertRaises(ValueError):
            load_tour(path)

    def test_non_numeric(self):
        path = self.write('points: {A: {x: abc, y: 0}}\ntour: [A]\n')
        with self.assertRaises(ValueError):
            load_tour(path)

    def test_empty_tour(self):
        path = self.write('points: {A: {x: 0, y: 0}}\ntour: []\n')
        with self.assertRaises(ValueError):
            load_tour(path)

    def test_yaw_quaternion(self):
        for deg, (z, w) in {0: (0, 1), 90: (math.sqrt(.5), math.sqrt(.5)),
                            180: (1, 0), -90: (-math.sqrt(.5), math.sqrt(.5))}.items():
            qz, qw = yaw_deg_to_quat(deg)
            self.assertAlmostEqual(qz, z, places=9)
            self.assertAlmostEqual(qw, w, places=9)
            self.assertAlmostEqual(qz ** 2 + qw ** 2, 1.0, places=9)   # 단위 쿼터니언


if __name__ == '__main__':
    unittest.main(verbosity=2)
