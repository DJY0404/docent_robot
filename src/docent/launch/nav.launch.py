"""저장한 지도로 Nav2 실행: sim.launch.py 를 켠 상태에서 실행.

    ros2 launch docent_robot nav.launch.py map:=$HOME/museum_map.yaml params_file:=$HOME/nav2_params_docent.yaml
params_file 은 tools/make_nav2_params.py 로 만든다.

키프아웃(관람 띠 진입 금지)은 기본으로 켜진다. 마스크는 tools/generate_assets.py 가 만든 maps/keepout_mask.yaml.
    끄기: use_keepout_zones:=False      다른 마스크: keepout_mask:=/경로/mask.yaml
속도 제한 구역(speed filter)은 아직 마스크가 없으므로 끈다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('docent_robot')
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'use_keepout_zones': LaunchConfiguration('use_keepout_zones'),
            'keepout_mask': LaunchConfiguration('keepout_mask'),
            'use_speed_zones': 'False',
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('use_keepout_zones', default_value='True'),
        DeclareLaunchArgument('keepout_mask',
                              default_value=os.path.join(pkg, 'maps', 'keepout_mask.yaml')),
        nav2,
    ])
