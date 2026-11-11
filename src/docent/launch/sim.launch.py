"""박물관 월드를 열고 커스텀 도슨트 로봇을 생성(spawn)한다.

    ros2 launch docent_robot sim.launch.py
    ros2 launch docent_robot sim.launch.py x:=0.0 y:=-3.4 yaw:=1.5708
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('docent_robot')
    world = os.path.join(pkg, 'worlds', 'museum.sdf')
    model = os.path.join(pkg, 'models', 'docent', 'model.sdf')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': TextSubstitution(text='-r ' + world)}.items())

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-file', model, '-name', 'docent',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.11', '-Y', LaunchConfiguration('yaw')])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}])

    # base_link -> 센서 프레임 (model.sdf 의 센서 위치와 같은 값)
    def static_tf(x, z, child):
        return Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--x', str(x), '--y', '0', '--z', str(z),
                       '--yaw', '0', '--pitch', '0', '--roll', '0',
                       '--frame-id', 'base_link', '--child-frame-id', child])

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='-3.5'),      # HOME
        DeclareLaunchArgument('y', default_value='-3.2'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gz_sim, spawn, bridge,
        static_tf(0.0, 0.29, 'lidar_link'),
        static_tf(0.12, 0.255, 'camera_link'),
    ])
