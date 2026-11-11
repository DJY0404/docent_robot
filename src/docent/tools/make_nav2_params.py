#!/usr/bin/env python3
"""설치된 nav2_bringup 의 기본 파라미터를 복사해 커스텀 로봇용으로 고친 파일을 만든다.

    python3 tools/make_nav2_params.py [-i 입력.yaml] [-o ~/nav2_params_docent.yaml]

바꾸는 것: robot_radius=0.27, footprint 제거, 속도 상한(기본 0.4 m/s), 기준 프레임 base_link,
속도 명령 타입을 Twist 로 고정(enable_stamped_cmd_vel=false, 아래 STAMPED_NODES),
AMCL 초기 위치를 HOME(지도 원점 0, 0, 0)으로 지정(set_initial_pose=true, --init-x/--init-y/--init-yaw 로 변경),
비용지도 filters(keepout/speed)는 그대로 둔다. 켜고 끄는 것은 nav.launch.py 의 use_keepout_zones / use_speed_zones 로 한다.
(주의: filters 를 [] 로 비우면 빈 목록의 파라미터 타입을 정할 수 없어 controller/planner 가 뜨지 않는다.)
YAML 주석은 사라진다. 어떤 값이 바뀌었는지 출력하니 확인할 것.
"""
import argparse
import os

import yaml

# Nav2 기본값은 TwistStamped 발행. 브리지는 Twist 만 받으므로 아래 노드를 모두 false 로 둔다.
STAMPED_NODES = ['behavior_server', 'collision_monitor', 'controller_server',
                 'docking_server', 'following_server', 'velocity_smoother']


def walk(node, path, changes, args):
    if isinstance(node, dict):
        if 'robot_radius' in node or 'footprint' in node:
            if node.get('robot_radius') != args.radius:
                changes.append((path + '.robot_radius', node.get('robot_radius'), args.radius))
            node['robot_radius'] = args.radius
            if 'footprint' in node:
                changes.append((path + '.footprint', node['footprint'], '(삭제)'))
                del node['footprint']
        for k in list(node):
            v = node[k]
            p = f'{path}.{k}' if path else k
            if k in ('max_vel_x', 'vx_max') and isinstance(v, (int, float)) and v > args.speed:
                changes.append((p, v, args.speed))
                node[k] = args.speed
            elif k in ('robot_base_frame', 'base_frame_id') and v != 'base_link':
                changes.append((p, v, 'base_link'))
                node[k] = 'base_link'
            else:
                walk(v, p, changes, args)
    elif isinstance(node, list):
        for i, v in enumerate(node):
            walk(v, f'{path}[{i}]', changes, args)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-i', '--input', default=None)
    ap.add_argument('-o', '--output', default=os.path.expanduser('~/nav2_params_docent.yaml'))
    ap.add_argument('--radius', type=float, default=0.27)
    ap.add_argument('--speed', type=float, default=0.4)
    ap.add_argument('--init-x', type=float, default=0.0, help='AMCL 초기 위치 x (지도 좌표, 기본 HOME)')
    ap.add_argument('--init-y', type=float, default=0.0, help='AMCL 초기 위치 y')
    ap.add_argument('--init-yaw', type=float, default=0.0, help='AMCL 초기 방향 (라디안)')
    args = ap.parse_args()
    src = args.input
    if src is None:
        from ament_index_python.packages import get_package_share_directory
        src = os.path.join(get_package_share_directory('nav2_bringup'), 'params', 'nav2_params.yaml')
    with open(src) as fh:
        data = yaml.safe_load(fh)
    changes = []
    walk(data, '', changes, args)
    for n in STAMPED_NODES:
        params = data.setdefault(n, {}).setdefault('ros__parameters', {})
        if params.get('enable_stamped_cmd_vel') is not False:
            changes.append((f'{n}.ros__parameters.enable_stamped_cmd_vel',
                            params.get('enable_stamped_cmd_vel'), False))
            params['enable_stamped_cmd_vel'] = False
    # AMCL 초기 위치: 로봇은 HOME 에서 시작하고 HOME = 지도 원점이다.
    # 초기 위치가 없으면 map 프레임이 생기지 않고, planner_server 가 약 1분 기다리다 실패해
    # Nav2 전체 시작이 중단된다(목표를 보내면 'Goal was rejected'). 그래서 시작 위치를 미리 넣어 둔다.
    amcl = data.setdefault('amcl', {}).setdefault('ros__parameters', {})
    pose = {'x': args.init_x, 'y': args.init_y, 'z': 0.0, 'yaw': args.init_yaw}
    if amcl.get('set_initial_pose') is not True or amcl.get('initial_pose') != pose:
        changes.append(('amcl.ros__parameters.set_initial_pose / initial_pose',
                        (amcl.get('set_initial_pose'), amcl.get('initial_pose')), (True, pose)))
        amcl['set_initial_pose'] = True
        amcl['initial_pose'] = pose
    with open(args.output, 'w') as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    print(f'입력: {src}\n출력: {args.output}')
    for p, old, new in changes:
        print(f'  {p}: {old} -> {new}')
    if not changes:
        print('  (바뀐 항목 없음 - 이미 같은 값이거나 키 이름이 다름)')


if __name__ == '__main__':
    main()
