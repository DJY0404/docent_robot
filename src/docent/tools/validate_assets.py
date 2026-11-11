#!/usr/bin/env python3
"""생성된 SDF를 ROS/Gazebo 없이 정적으로 검사한다.

검사 항목
 1. XML/SDF 기본 구조 (모델·링크·조인트·플러그인·센서)
 2. 로봇 외곽 반경(풋프린트)과 Nav2 robot_radius 일치
 3. 월드 충돌 박스를 격자로 만들어 로봇 반경만큼 부풀린 뒤,
    모든 정차 지점이 서로 도달 가능한지, 가장 좁은 통로 폭은 얼마인지 계산
 4. 라이다 평면 높이와 전시 표지 높이가 겹치지 않는지

    python3 tools/validate_assets.py
이것은 '모델링 검증'이지 '시뮬레이션 실행'이 아니다. Gazebo 실행 결과는 따로 확인해야 한다.
"""
import math
import os
import sys
import xml.etree.ElementTree as ET
from collections import deque

import numpy as np
from scipy import ndimage

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(PKG, "tools"))
import generate_assets as G  # noqa: E402

ok = True


def check(cond, msg):
    global ok
    print(("[ OK ] " if cond else "[FAIL] ") + msg)
    ok = ok and cond


def floats(text):
    return [float(v) for v in text.split()]


# ── 1. 로봇 구조 ──
robot = ET.parse(os.path.join(PKG, "models/docent/model.sdf")).getroot()
model = robot.find("model")
links = {l.get("name") for l in model.findall("link")}
joints = {j.get("name"): j for j in model.findall("joint")}
check({"base_link", "left_wheel_link", "right_wheel_link"} <= links, f"링크: {sorted(links)}")
for j in joints.values():
    check(j.find("parent").text in links and j.find("child").text in links, f"조인트 {j.get('name')} 부모/자식 링크 존재")
plugins = {p.get("filename") for p in model.findall("plugin")}
check("gz-sim-diff-drive-system" in plugins, "DiffDrive 플러그인 존재")
dd = model.find("plugin[@filename='gz-sim-diff-drive-system']")
check(dd.find("left_joint").text in joints and dd.find("right_joint").text in joints, "DiffDrive 조인트 이름이 실제 조인트와 일치")
check(abs(float(dd.find("wheel_separation").text) - 2 * G.WHEEL_Y) < 1e-6, "wheel_separation = 2 × 바퀴 y")
check(abs(float(dd.find("wheel_radius").text) - G.WHEEL_R) < 1e-6, "wheel_radius 일치")
sensors = {s.get("name"): s for s in model.iter("sensor")}
check({"lidar", "camera"} <= set(sensors), f"센서: {sorted(sensors)}")
check(sensors["lidar"].find("gz_frame_id").text == "lidar_link", "라이다 gz_frame_id = lidar_link")
check(sensors["camera"].find("gz_frame_id").text == "camera_link", "카메라 gz_frame_id = camera_link")
# 관성 양수
for l in model.findall("link"):
    inertia = l.find("inertial/inertia")
    vals = [float(inertia.find(t).text) for t in ("ixx", "iyy", "izz")]
    check(all(v > 0 for v in vals) and float(l.find("inertial/mass").text) > 0, f"{l.get('name')} 질량·관성 양수")

# 접지: 바퀴 바닥(=-R)과 캐스터 바닥이 같은 높이
caster_bottom = G.CASTER_Z - G.CASTER_R
check(abs(caster_bottom + G.WHEEL_R) < 1e-6, f"캐스터 바닥({caster_bottom:.3f}) = 바퀴 바닥({-G.WHEEL_R:.3f})")
body_bottom = G.BODY_Z - G.BODY_H / 2
check(body_bottom > -G.WHEEL_R, f"몸체 바닥이 지면 위 ({body_bottom + G.WHEEL_R:.3f} m)")

# ── 2. 풋프린트 ──
foot = max(G.BODY_R, math.hypot(G.WHEEL_R, G.WHEEL_Y + G.WHEEL_W / 2))
check(foot <= G.FOOTPRINT_R, f"외곽 반경 {foot:.3f} m ≤ robot_radius {G.FOOTPRINT_R} m")
check(G.WHEEL_Y + G.WHEEL_W / 2 <= G.FOOTPRINT_R, "바퀴 바깥면이 풋프린트 안")

# ── 4. 라이다 평면 vs 구조물 ──
plane_z = G.LIDAR_Z  # base_link 기준
mast_x = abs(G.MAST_X)
check(mast_x < G.LIDAR_MIN, f"기둥이 라이다 최소 거리({G.LIDAR_MIN}) 안쪽 ({mast_x}) → 스캔에서 제외")
check(G.CAM_X < G.LIDAR_MIN, "카메라 외형이 라이다 최소 거리 안쪽")
panel_bottom = G.PANEL_Z - 0.11
check(panel_bottom > plane_z + 0.1, f"패널 하단({panel_bottom:.2f}) > 라이다 평면({plane_z:.2f}) + 0.1")
world_plane = G.WHEEL_R + plane_z
sign_bottom = 0.62 - 0.15
check(sign_bottom > world_plane + 0.05, f"전시 표지 하단 {sign_bottom:.2f} m > 라이다 평면(월드) {world_plane:.2f} m")

# ── 3. 월드 격자 ──
world = ET.parse(os.path.join(PKG, "worlds/museum.sdf")).getroot().find("world")
RES = 0.025
X0, X1, Y0, Y1 = -7.0, 7.0, -5.6, 5.6
nx, ny = int((X1 - X0) / RES), int((Y1 - Y0) / RES)
occ = np.zeros((ny, nx), bool)
xs = X0 + (np.arange(nx) + 0.5) * RES
ys = Y0 + (np.arange(ny) + 0.5) * RES
XX, YY = np.meshgrid(xs, ys)
for m in world.findall("model"):
    col = m.find("link/collision/geometry/box/size")
    if col is None:
        continue
    px, py = floats(m.find("pose").text)[:2]
    sx, sy, _ = floats(col.text)
    occ |= (np.abs(XX - px) <= sx / 2) & (np.abs(YY - py) <= sy / 2)
# 홀 바깥(벽 바깥)은 점유 처리
inside = (np.abs(XX) <= G.HALL_X / 2 + 0.3) & (np.abs(YY) <= G.HALL_Y / 2 + 0.3)
occ |= ~inside
dist = ndimage.distance_transform_edt(~occ) * RES  # 가장 가까운 장애물까지 거리


def idx(x, y):
    return int((y - Y0) / RES), int((x - X0) / RES)


pts = {k: (v[0], v[1]) for k, v in G.POINTS.items()}
for k in G.EXHIBITS:
    (px, py, _), (ax, ay, _) = G.stands(k)
    pts[k] = (px, py)
    pts[k + "_alt"] = (ax, ay)
# 관람 띠(키프아웃): 물리 장애물은 아니지만 로봇이 들어가지 않는 곳
band = np.zeros_like(occ)
for k in G.EXHIBITS:
    b = G.view_band(k)
    band |= (XX >= b[0]) & (XX <= b[1]) & (YY >= b[2]) & (YY <= b[3])
dist_keepout = ndimage.distance_transform_edt(~(occ | band)) * RES


def reach(radius, d=None):
    free = (dist if d is None else d) >= radius
    start = idx(*pts["HOME"])
    seen = np.zeros_like(free)
    q = deque([start])
    seen[start] = True
    while q:
        r, c = q.popleft()
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            rr, cc = r + dr, c + dc
            if 0 <= rr < ny and 0 <= cc < nx and free[rr, cc] and not seen[rr, cc]:
                seen[rr, cc] = True
                q.append((rr, cc))
    return seen


print()
for name, (x, y) in pts.items():
    d = dist[idx(x, y)]
    check(d >= G.FOOTPRINT_R, f"{name:9s} ({x:5.1f},{y:5.1f}) 장애물까지 {d:.2f} m ≥ {G.FOOTPRINT_R}")

# 다음 반경들에서 모든 지점이 HOME에서 도달 가능한가
print()
for label, r in (("로봇 반경", G.FOOTPRINT_R), ("반경+여유 0.10", G.FOOTPRINT_R + 0.10), ("반경+여유 0.25", G.FOOTPRINT_R + 0.25)):
    s = reach(r)
    unreachable = [n for n, p in pts.items() if not s[idx(*p)]]
    check(not unreachable, f"[{label} {r:.2f} m] 모든 지점 도달 가능" + (f" — 불가: {unreachable}" if unreachable else ""))

# 키프아웃(관람 띠)까지 피했을 때: 정차점이 띠 밖에 있고, 띠를 지나지 않고 모두 도달 가능한가
print()
for name, (x, y) in pts.items():
    d = dist_keepout[idx(x, y)]
    check(d >= G.FOOTPRINT_R, f"{name:9s} 장애물·관람 띠까지 {d:.2f} m ≥ {G.FOOTPRINT_R}")
s = reach(G.FOOTPRINT_R, dist_keepout)
unreachable = [n for n, p in pts.items() if not s[idx(*p)]]
check(not unreachable, "[관람 띠 회피, 로봇 반경] 모든 지점 도달 가능" + (f" — 불가: {unreachable}" if unreachable else ""))

# 입구 통과 가능 최대 반경: 입구 중심선(x=0, y=-4.6) 양쪽 벽까지 거리
gap = G.ENTR_W / 2
check(gap >= G.FOOTPRINT_R + 0.1, f"입구 반폭 {gap:.2f} m ≥ 로봇 반경 + 0.10")

# 가장 좁은 구간(전시·섬·벤치 사이) 폭: 로봇이 지나는 데 필요한 최소 clearance 탐색
print("\n[정보] 주요 간격 (장애물 면 사이, m)")
cases = {k: v for k, v in G.EXHIBITS.items()}
isl = G.ISLAND
info = {
    "섬 ↔ E3 전시대": (G.EXHIBITS['E3'][1] - G.EXHIBITS['E3'][3] / 2) - (isl[1] + isl[3] / 2),
    "섬 ↔ 서쪽 전시대 면": (isl[0] - isl[2] / 2) - (G.EXHIBITS['E1'][0] + G.EXHIBITS['E1'][2] / 2),
    "섬 ↔ 동쪽 전시대 면": (G.EXHIBITS['E4'][0] - G.EXHIBITS['E4'][2] / 2) - (isl[0] + isl[2] / 2),
    "E1 전시대 ↔ 벤치 윗면": (G.EXHIBITS['E1'][1] - G.EXHIBITS['E1'][3] / 2) - (G.BENCHES[0][1] + G.BENCHES[0][3] / 2),
    "벤치 1 ↔ 벤치 2": (G.BENCHES[1][0] - G.BENCHES[1][2] / 2) - (G.BENCHES[0][0] + G.BENCHES[0][2] / 2),
    "벤치 2 ↔ 입구 왼쪽 끝": (-G.ENTR_W / 2) - (G.BENCHES[1][0] + G.BENCHES[1][2] / 2),
}
for k, v in info.items():
    flag = "" if v >= 1.2 else "  ← 1.2 m 미만"
    print(f"  {k:28s} {v:5.2f}{flag}")

print(f"  {'정차점 로봇 외곽 ↔ 관람 띠 옆선':28s} {G.STAND_GAP:5.2f}  (설계값 STAND_GAP)")

print("\n결과:", "모두 통과" if ok else "실패 항목 있음")
sys.exit(0 if ok else 1)
