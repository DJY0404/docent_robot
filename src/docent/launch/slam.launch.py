"""지도 만들기: sim.launch.py 를 켠 상태에서 실행.

    ros2 launch docent_robot slam.launch.py
    (키보드로 돌아다닌 뒤)  ros2 run nav2_map_server map_saver_cli -f museum_map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('docent_robot'), 'config', 'slam_toolbox.yaml')
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': cfg, 'use_sim_time': 'true'}.items())
    return LaunchDescription([slam])
