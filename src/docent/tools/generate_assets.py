#!/usr/bin/env python3
"""로봇 모델(SDF)과 박물관 월드(SDF)를 생성한다.

치수·좌표는 이 파일 맨 위 상수에서만 바꾼다. 바꾼 뒤 다시 실행하면
models/docent/model.sdf, worlds/museum.sdf, data/exhibits.yaml, data/tour.yaml 이 갱신되고,
maps/museum_map.yaml 이 있으면 키프아웃 마스크 maps/keepout_mask.(pgm|yaml) 도 만든다.

    python3 tools/generate_assets.py
"""
import math
import os

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ───────────────────────── 로봇 제원 ─────────────────────────
# base_link 원점 = 두 바퀴 축의 중심 (지면에서 WHEEL_R 높이)
BODY_R = 0.18          # 몸체 반지름 [m]
BODY_H = 0.28          # 몸체 높이 [m]
BODY_Z = 0.10          # 몸체 중심 높이 (base_link 기준) → 바닥면 = -0.04 (지면 위 0.06 m)
BODY_MASS = 4.5        # [kg]
WHEEL_R = 0.10
WHEEL_W = 0.08
WHEEL_Y = 0.20         # 바퀴 중심 y → 바퀴 간격 0.40
WHEEL_MASS = 0.3
CASTER_R = 0.05
CASTER_X = 0.13
CASTER_Z = CASTER_R - WHEEL_R   # 지면에 닿도록 (-0.02)
LIDAR_Z = 0.29         # 라이다 높이 (base_link 기준) → 월드 약 0.39 m
LIDAR_MIN = 0.20       # 이 거리 안쪽은 무시 (자기 몸체·기둥 오검출 방지)
LIDAR_MAX = 12.0
CAM_X, CAM_Z = 0.12, 0.255
MAST_X = -0.10
MAST_TOP = 0.88
PANEL_Z = 0.79
FOOTPRINT_R = 0.27     # Nav2 robot_radius 로 쓸 값

# ───────────────────────── 월드 제원 ─────────────────────────
HALL_X, HALL_Y = 12.0, 9.0
WALL_T, WALL_H = 0.2, 2.0
ENTR_W = 1.5
ISLAND = (0.0, 0.0, 2.0, 1.0)            # cx, cy, sx, sy
CASE_H = 1.0
BENCHES = [(-4.9, -4.2, 1.5, 0.5), (-3.0, -4.2, 1.5, 0.5)]   # cx, cy, sx, sy

# id: (case_cx, case_cy, case_sx, case_sy, normal_x, normal_y, color)
#   normal = 전시대 앞면이 바라보는 방향(관람객 쪽)
EXHIBITS = {
    "E1": (-5.7, -2.0, 0.5, 1.2, 1, 0, (0.85, 0.15, 0.15)),
    "E2": (-5.7, 2.0, 0.5, 1.2, 1, 0, (0.95, 0.55, 0.10)),
    "E3": (0.0, 4.2, 1.2, 0.5, 0, -1, (0.15, 0.65, 0.25)),
    "E4": (5.7, 2.0, 0.5, 1.2, -1, 0, (0.15, 0.35, 0.85)),
    "E5": (5.7, -2.0, 0.5, 1.2, -1, 0, (0.55, 0.20, 0.75)),
}
# 순회 진행 방향(시계 방향: 서쪽 벽을 따라 북쪽 → 북쪽 벽을 따라 동쪽 → 동쪽 벽을 따라 남쪽).
# 1순위 정차점 = 진행 방향에서 '먼저 닿는 쪽' 옆 → 관람 띠 앞을 지나지 않고 도착한다.
# 2순위 정차점 = 반대편 옆.
TOUR_DIR = {"E1": (0, 1), "E2": (0, 1), "E3": (1, 0), "E4": (0, -1), "E5": (0, -1)}
STAND_OUT = 0.25     # 정차점 중심: 전시대 앞면 선에서 관람객 쪽으로 [m]
STAND_GAP = 0.20     # 로봇 외곽 ↔ 관람 띠 옆선 여유 [m]
VIEW_DEPTH = 1.2     # 관람 띠(키프아웃) 깊이: 전시대 앞면에서 [m]. 폭 = 전시대 길이
POINTS = {  # 월드 좌표 (x, y, yaw_deg) — 설계 초안
    "ENTRANCE": (0.0, -3.4, 90),
    "HOME": (-3.5, -3.2, 0),
    "CALL_A": (-2.5, -1.5, 0),
    "CALL_B": (2.5, 1.8, 0),
}
NAMES = {"HOME": "대기 위치", "ENTRANCE": "입구", "CALL_A": "호출 A", "CALL_B": "호출 B",
         "E1": "전시 1", "E2": "전시 2", "E3": "전시 3", "E4": "전시 4", "E5": "전시 5"}
TOUR_ORDER = ["ENTRANCE", "E1", "E2", "E3", "E4", "E5", "ENTRANCE", "HOME"]
# 지도(map) = 월드 + MAP_FROM_WORLD. SLAM 을 HOME(-3.5, -3.2, 0°)에서 시작했으므로.
# 2026-11-05: 저장된 지도 범위·장애물 위치가 이 값과 5 cm 이내로 맞는 것을 확인 (Publish Point 실측은 아님).
MAP_FROM_WORLD = (3.5, 3.2)


def case_geometry(eid):
    """전시대 중심, 앞면 법선, 앞면까지 반두께, 앞면 반길이."""
    cx, cy, sx, sy, nx, ny, _ = EXHIBITS[eid]
    depth_half = (sx if nx else sy) / 2
    len_half = (sy if nx else sx) / 2
    return cx, cy, nx, ny, depth_half, len_half


def view_band(eid):
    """관람 띠(관람객이 서서 보는 곳) 사각형 (xmin, xmax, ymin, ymax), 월드 좌표."""
    cx, cy, nx, ny, dh, lh = case_geometry(eid)
    x0, y0 = cx + nx * dh, cy + ny * dh                      # 앞면 중심
    x1, y1 = x0 + nx * VIEW_DEPTH, y0 + ny * VIEW_DEPTH      # 띠 바깥쪽 끝
    if nx:
        return min(x0, x1), max(x0, x1), cy - lh, cy + lh
    return cx - lh, cx + lh, min(y0, y1), max(y0, y1)


def stands(eid):
    """[1순위(먼저 닿는 쪽 옆), 2순위(반대편 옆)] 정차점 (x, y, yaw_deg), 월드 좌표.

    방향(yaw)은 관람 띠 중심을 바라본다 → 패널 화면이 관람객 쪽을 향한다.
    """
    cx, cy, nx, ny, dh, lh = case_geometry(eid)
    tx, ty = TOUR_DIR[eid]
    lateral = lh + FOOTPRINT_R + STAND_GAP     # 전시대 중심선에서 옆으로
    out = dh + STAND_OUT                       # 전시대 중심에서 앞쪽으로
    bx, by = cx + nx * (dh + VIEW_DEPTH / 2), cy + ny * (dh + VIEW_DEPTH / 2)   # 관람 띠 중심
    result = []
    for side in (-1, 1):                       # -1 = 진행 방향 반대쪽 = 먼저 닿는 쪽
        x = round(cx + nx * out + side * tx * lateral, 3)
        y = round(cy + ny * out + side * ty * lateral, 3)
        yaw = round(math.degrees(math.atan2(by - y, bx - x)))
        result.append((x, y, yaw))
    return result


def to_map(x, y):
    return round(x + MAP_FROM_WORLD[0], 3), round(y + MAP_FROM_WORLD[1], 3)


def f(v):
    t = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if t in ("", "-0") else t


def pose(x=0, y=0, z=0, r=0, p=0, yw=0):
    return f"<pose>{f(x)} {f(y)} {f(z)} {f(r)} {f(p)} {f(yw)}</pose>"


def mat(c, emissive=False):
    r, g, b = c
    e = f"\n          <emissive>{f(r)} {f(g)} {f(b)} 1</emissive>" if emissive else ""
    return (f"<material>\n          <ambient>{f(r)} {f(g)} {f(b)} 1</ambient>\n"
            f"          <diffuse>{f(r)} {f(g)} {f(b)} 1</diffuse>{e}\n        </material>")


def box_visual(name, p, size, color, emissive=False):
    return (f"      <visual name=\"{name}\">\n        {p}\n        <geometry><box><size>{f(size[0])} {f(size[1])} {f(size[2])}</size></box></geometry>\n"
            f"        {mat(color, emissive)}\n      </visual>\n")


def box_collision(name, p, size):
    return (f"      <collision name=\"{name}\">\n        {p}\n        <geometry><box><size>{f(size[0])} {f(size[1])} {f(size[2])}</size></box></geometry>\n      </collision>\n")


def cyl_inertia(m, r, h):
    return (m * (3 * r * r + h * h) / 12.0, 0.5 * m * r * r)


# ───────────────────────── 로봇 SDF ─────────────────────────
def robot_sdf():
    ixy, izz = cyl_inertia(BODY_MASS, BODY_R, BODY_H)
    wxy, wzz = cyl_inertia(WHEEL_MASS, WHEEL_R, WHEEL_W)
    body = (0.85, 0.85, 0.88)
    dark = (0.15, 0.15, 0.18)
    mast_len = MAST_TOP - (BODY_Z + BODY_H / 2)
    mast_z = BODY_Z + BODY_H / 2 + mast_len / 2

    def wheel(name, y):
        return f"""
    <link name="{name}_link">
      {pose(0, y, 0, -1.5707, 0, 0)}
      <inertial>
        <mass>{f(WHEEL_MASS)}</mass>
        <inertia><ixx>{wxy:.6f}</ixx><iyy>{wxy:.6f}</iyy><izz>{wzz:.6f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="visual">
        <geometry><cylinder><radius>{f(WHEEL_R)}</radius><length>{f(WHEEL_W)}</length></cylinder></geometry>
        {mat(dark)}
      </visual>
      <collision name="collision">
        <geometry><cylinder><radius>{f(WHEEL_R)}</radius><length>{f(WHEEL_W)}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
    </link>
    <joint name="{name}_joint" type="revolute">
      <parent>base_link</parent>
      <child>{name}_link</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1.79769e+308</lower><upper>1.79769e+308</upper></limit>
      </axis>
    </joint>"""

    def caster(name, x):
        return f"""      <collision name="{name}_col">
        {pose(x, 0, CASTER_Z)}
        <geometry><sphere><radius>{f(CASTER_R)}</radius></sphere></geometry>
        <surface><friction><ode><mu>0.0</mu><mu2>0.0</mu2></ode></friction></surface>
      </collision>
      <visual name="{name}_vis">
        {pose(x, 0, CASTER_Z)}
        <geometry><sphere><radius>{f(CASTER_R)}</radius></sphere></geometry>
        {mat(dark)}
      </visual>
"""

    return f"""<?xml version="1.0" ?>
<!-- 자동 생성 파일: tools/generate_assets.py 를 수정하고 다시 실행하세요. -->
<sdf version="1.10">
  <model name="docent">
    <link name="base_link">
      <pose>0 0 0 0 0 0</pose>
      <inertial>
        <pose>0 0 0.1 0 0 0</pose>
        <mass>{f(BODY_MASS)}</mass>
        <inertia><ixx>{ixy:.5f}</ixx><iyy>{ixy:.5f}</iyy><izz>{izz:.5f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>

      <!-- 몸체: 원통 -->
      <collision name="body_col">
        {pose(0, 0, BODY_Z)}
        <geometry><cylinder><radius>{f(BODY_R)}</radius><length>{f(BODY_H)}</length></cylinder></geometry>
      </collision>
      <visual name="body_vis">
        {pose(0, 0, BODY_Z)}
        <geometry><cylinder><radius>{f(BODY_R)}</radius><length>{f(BODY_H)}</length></cylinder></geometry>
        {mat(body)}
      </visual>

      <!-- 보조 바퀴(캐스터): 마찰 0 -->
{caster("caster_front", CASTER_X)}{caster("caster_back", -CASTER_X)}
      <!-- 라이다 외형 (충돌 없음) -->
      <visual name="lidar_vis">
        {pose(0, 0, LIDAR_Z)}
        <geometry><cylinder><radius>0.04</radius><length>0.04</length></cylinder></geometry>
        {mat(dark)}
      </visual>

      <!-- 전면 카메라 외형 (충돌 없음) -->
      <visual name="camera_vis">
        {pose(CAM_X, 0, CAM_Z)}
        <geometry><box><size>0.03 0.06 0.03</size></box></geometry>
        {mat((0.05, 0.05, 0.05))}
      </visual>

      <!-- 상단 패널: 기둥 + 패널 + 화면 (외형 전용, 충돌 없음) -->
      <visual name="mast_vis">
        {pose(MAST_X, 0, mast_z)}
        <geometry><cylinder><radius>0.012</radius><length>{f(mast_len)}</length></cylinder></geometry>
        {mat(dark)}
      </visual>
      <visual name="panel_vis">
        {pose(MAST_X + 0.03, 0, PANEL_Z)}
        <geometry><box><size>0.02 0.34 0.22</size></box></geometry>
        {mat(dark)}
      </visual>
      <visual name="panel_screen_vis">
        {pose(MAST_X + 0.0415, 0, PANEL_Z)}
        <geometry><box><size>0.003 0.30 0.18</size></box></geometry>
        {mat((0.10, 0.30, 0.60), emissive=True)}
      </visual>

      <!-- 2D 라이다: base_link 기준 높이 {LIDAR_Z} m, 프레임 이름 lidar_link -->
      <sensor name="lidar" type="gpu_lidar">
        {pose(0, 0, LIDAR_Z)}
        <topic>/scan</topic>
        <gz_frame_id>lidar_link</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159</min_angle>
              <max_angle>3.14159</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>{f(LIDAR_MIN)}</min>
            <max>{f(LIDAR_MAX)}</max>
            <resolution>0.01</resolution>
          </range>
        </lidar>
      </sensor>

      <!-- 전면 카메라: 프레임 이름 camera_link -->
      <sensor name="camera" type="camera">
        {pose(CAM_X, 0, CAM_Z)}
        <topic>/camera/image_raw</topic>
        <camera_info_topic>/camera/camera_info</camera_info_topic>
        <gz_frame_id>camera_link</gz_frame_id>
        <update_rate>15</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>1.4</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip>
        </camera>
      </sensor>
    </link>
{wheel("left_wheel", WHEEL_Y)}
{wheel("right_wheel", -WHEEL_Y)}

    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>{f(2 * WHEEL_Y)}</wheel_separation>
      <wheel_radius>{f(WHEEL_R)}</wheel_radius>
      <topic>/cmd_vel</topic>
      <odom_topic>/odom</odom_topic>
      <tf_topic>/tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_link</child_frame_id>
      <odom_publish_frequency>30</odom_publish_frequency>
      <max_linear_velocity>0.6</max_linear_velocity>
      <min_linear_velocity>-0.6</min_linear_velocity>
      <max_angular_velocity>1.5</max_angular_velocity>
      <min_angular_velocity>-1.5</min_angular_velocity>
      <max_linear_acceleration>1.0</max_linear_acceleration>
      <min_linear_acceleration>-1.0</min_linear_acceleration>
      <max_angular_acceleration>2.0</max_angular_acceleration>
      <min_angular_acceleration>-2.0</min_angular_acceleration>
    </plugin>

    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>/joint_states</topic>
      <joint_name>left_wheel_joint</joint_name>
      <joint_name>right_wheel_joint</joint_name>
    </plugin>
  </model>
</sdf>
"""


# ───────────────────────── 월드 SDF ─────────────────────────
def static_box(name, cx, cy, sx, sy, sz, color, extra=""):
    return (f"    <model name=\"{name}\">\n      <static>true</static>\n      {pose(cx, cy, sz / 2)}\n      <link name=\"link\">\n"
            + box_collision("collision", "", (sx, sy, sz)).replace("        \n", "")
            + box_visual("visual", "", (sx, sy, sz), color).replace("        \n", "")
            + extra + "      </link>\n    </model>\n")


def exhibit_case(eid, spec):
    cx, cy, sx, sy, nx, ny, color = spec
    n = int(eid[1:])
    half = (sx if nx else sy) / 2          # 법선 방향 반두께
    z_rel = 0.62 - CASE_H / 2
    px, py = nx * (half + 0.006), ny * (half + 0.006)
    plate_size = (0.012, 0.40, 0.30) if nx else (0.40, 0.012, 0.30)
    extra = box_visual("sign_plate", pose(px, py, z_rel), plate_size, color)
    bar_col = (0.05, 0.05, 0.05) if eid == "E2" else (1.0, 1.0, 1.0)
    for i in range(n):  # 번호 = 흰(검은) 막대 개수
        off = (i - (n - 1) / 2) * 0.07
        bx = nx * (half + 0.018) + (0 if nx else off)
        by = ny * (half + 0.018) + (off if nx else 0)
        size = (0.012, 0.03, 0.16) if nx else (0.03, 0.012, 0.16)
        extra += box_visual(f"sign_bar_{i + 1}", pose(bx, by, z_rel), size, bar_col)
    return static_box(f"exhibit_{eid}", cx, cy, sx, sy, CASE_H, (0.78, 0.78, 0.75), extra)


def floor_marker(name, x, y, color):
    r, g, b = color
    return (f"    <model name=\"{name}\">\n      <static>true</static>\n      {pose(x, y, 0.002)}\n      <link name=\"link\">\n"
            f"        <visual name=\"visual\">\n          <geometry><cylinder><radius>0.15</radius><length>0.004</length></cylinder></geometry>\n"
            f"          {mat(color)}\n        </visual>\n      </link>\n    </model>\n")


def world_sdf():
    hx, hy = HALL_X / 2, HALL_Y / 2
    wc = (0.92, 0.92, 0.90)
    out = []
    # 벽 (바깥쪽으로 두께를 둔다: 안쪽 면이 정확히 ±hx, ±hy)
    out.append(static_box("wall_north", 0, hy + WALL_T / 2, HALL_X + 2 * WALL_T, WALL_T, WALL_H, wc))
    seg = hx + WALL_T - ENTR_W / 2
    out.append(static_box("wall_south_west", -(ENTR_W / 2 + seg / 2), -(hy + WALL_T / 2), seg, WALL_T, WALL_H, wc))
    out.append(static_box("wall_south_east", (ENTR_W / 2 + seg / 2), -(hy + WALL_T / 2), seg, WALL_T, WALL_H, wc))
    out.append(static_box("wall_west", -(hx + WALL_T / 2), 0, WALL_T, HALL_Y, WALL_H, wc))
    out.append(static_box("wall_east", (hx + WALL_T / 2), 0, WALL_T, HALL_Y, WALL_H, wc))
    out.append(static_box("island", ISLAND[0], ISLAND[1], ISLAND[2], ISLAND[3], 0.9, (0.55, 0.45, 0.35)))
    for i, (bx, by, bsx, bsy) in enumerate(BENCHES, 1):
        out.append(static_box(f"bench_{i}", bx, by, bsx, bsy, 0.45, (0.45, 0.30, 0.20)))
    for eid, spec in EXHIBITS.items():
        out.append(exhibit_case(eid, spec))
        (px, py, _), (ax, ay, _) = stands(eid)
        out.append(floor_marker(f"stand_{eid}", px, py, spec[6]))
        out.append(floor_marker(f"stand_{eid}_alt", ax, ay, tuple(0.5 + c / 2 for c in spec[6])))
    out.append(floor_marker("mark_HOME", POINTS["HOME"][0], POINTS["HOME"][1], (0.3, 0.3, 0.3)))
    out.append(floor_marker("mark_ENTRANCE", POINTS["ENTRANCE"][0], POINTS["ENTRANCE"][1], (0.3, 0.3, 0.3)))
    body = "".join(out)
    return f"""<?xml version="1.0" ?>
<!-- 자동 생성 파일: tools/generate_assets.py 를 수정하고 다시 실행하세요. -->
<sdf version="1.10">
  <world name="museum">
    <physics name="default_physics" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -1</direction>
    </light>

    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>
          <material><ambient>0.65 0.65 0.68 1</ambient><diffuse>0.65 0.65 0.68 1</diffuse></material>
        </visual>
      </link>
    </model>
{body}  </world>
</sdf>
"""


def exhibits_yaml():
    lines = ["# 전시 지점 데이터 (설계 좌표 = Gazebo 월드 기준).",
             "# 주의: Nav2에 쓰는 좌표는 지도(map) 기준이다. SLAM 후 RViz Publish Point 로 측정해 pose 를 덮어쓴다.",
             "frame_note: world-design-coordinates-provisional", "exhibits:"]
    for eid in EXHIBITS:
        (px, py, pyaw), (ax, ay, ayaw) = stands(eid)
        b = view_band(eid)
        lines += [f"  - id: {eid}", "    name: (전시 이름)",
                  f"    pose: {{x: {px}, y: {py}, yaw_deg: {pyaw}}}       # 1순위 정차점 (먼저 닿는 쪽 옆)",
                  f"    alt_pose: {{x: {ax}, y: {ay}, yaw_deg: {ayaw}}}   # 2순위 정차점 (반대편 옆)",
                  f"    view_band: [{f(b[0])}, {f(b[1])}, {f(b[2])}, {f(b[3])}]   # 관람 띠 xmin, xmax, ymin, ymax (키프아웃)",
                  "    summary: (30초 안팎의 요약)", "    details: (더 자세한 설명)",
                  "    kids_summary: (어린이용 요약)", "    sources: []"]
    lines += ["points:"]
    for k, (x, y, yaw) in POINTS.items():
        lines.append(f"  {k}: {{x: {x}, y: {y}, yaw_deg: {yaw}}}")
    return "\n".join(lines) + "\n"


def tour_yaml():
    lines = ["# 작품 순회 데이터 (자동 생성: tools/generate_assets.py). 좌표는 지도(map) 기준이다.",
             f"#   지도 = 월드 + {MAP_FROM_WORLD} (SLAM 시작 위치 = HOME). 저장된 지도와 5 cm 이내로 맞는 것을 확인했다.",
             "#   전시 지점: x, y = 1순위 정차점(먼저 닿는 쪽 옆), alt = 2순위(반대편 옆). 방향은 관람 띠를 바라본다.",
             "frame_id: map", "", "points:"]
    for pid, (x, y, yaw) in POINTS.items():
        mx, my = to_map(x, y)
        lines.append(f"  {pid}: {{name: {NAMES[pid]}, x: {mx}, y: {my}, yaw_deg: {yaw}}}")
    for eid in EXHIBITS:
        (px, py, pyaw), (ax, ay, ayaw) = stands(eid)
        mx, my = to_map(px, py)
        amx, amy = to_map(ax, ay)
        lines.append(f"  {eid}: {{name: {NAMES[eid]}, x: {mx}, y: {my}, yaw_deg: {pyaw}, "
                     f"alt: {{x: {amx}, y: {amy}, yaw_deg: {ayaw}}}}}")
    lines += ["", "# 방문 순서 (시계 방향). 같은 지점을 여러 번 써도 된다.",
              "tour: [" + ", ".join(TOUR_ORDER) + "]"]
    return "\n".join(lines) + "\n"


def keepout_mask(map_yaml_path):
    """저장된 지도와 같은 크기·원점의 키프아웃 마스크를 만든다. 검은 칸(0) = 들어가지 않는 곳.

    Nav2 KeepoutFilter 가 이 마스크를 읽어 관람 띠를 비용지도에 '진입 금지'로 표시한다.
    """
    import yaml
    with open(map_yaml_path, encoding="utf-8") as fh:
        meta = yaml.safe_load(fh)
    with open(os.path.join(os.path.dirname(map_yaml_path), meta["image"]), "rb") as fh:
        assert fh.readline().strip() == b"P5", "P5(바이너리) PGM 만 지원"
        line = fh.readline()
        while line.startswith(b"#"):
            line = fh.readline()
        width, height = map(int, line.split())
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    pixels = bytearray([254]) * (width * height)
    bands = [view_band(eid) for eid in EXHIBITS]
    for row in range(height):
        my = oy + (height - 1 - row + 0.5) * res          # PGM 첫 줄 = 지도 위쪽(y 최대)
        for col in range(width):
            mx = ox + (col + 0.5) * res
            wx, wy = mx - MAP_FROM_WORLD[0], my - MAP_FROM_WORLD[1]
            if any(b[0] <= wx <= b[1] and b[2] <= wy <= b[3] for b in bands):
                pixels[row * width + col] = 0
    pgm = f"P5\n{width} {height}\n255\n".encode() + bytes(pixels)
    yml = (f"image: keepout_mask.pgm\nmode: trinary\nresolution: {res}\n"
           f"origin: [{ox}, {oy}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return pgm, yml


def main():
    targets = {
        "models/docent/model.sdf": robot_sdf(),
        "worlds/museum.sdf": world_sdf(),
        "data/exhibits.yaml": exhibits_yaml(),
        "data/tour.yaml": tour_yaml(),
    }
    map_yaml = os.path.join(PKG, "maps", "museum_map.yaml")
    if os.path.exists(map_yaml):
        pgm, yml = keepout_mask(map_yaml)
        targets["maps/keepout_mask.pgm"] = pgm
        targets["maps/keepout_mask.yaml"] = yml
    for rel, text in targets.items():
        path = os.path.join(PKG, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if isinstance(text, bytes):
            with open(path, "wb") as fh:
                fh.write(text)
        else:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(text)
        print("wrote", rel)


if __name__ == "__main__":
    main()
