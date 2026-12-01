"""내비게이션 모드: 저장된 지도 + AMCL + Nav2 + RViz.

지도 선택 순서: map:=... 인자 → maps/office_slam.yaml(직접 만든 SLAM 지도) → maps/office_gt.yaml(정답 지도)

  ros2 launch tb3_mission_lab nav.launch.py
  ros2 launch tb3_mission_lab nav.launch.py map:=office_gt.yaml
  ros2 launch tb3_mission_lab nav.launch.py params_file:=$HOME/nav_lab_params.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _resolve(path, folder, pkg):
    return path if os.path.isabs(path) else os.path.join(pkg, folder, path)


def _include(context):
    pkg = get_package_share_directory('tb3_mission_lab')
    bringup = get_package_share_directory('nav2_bringup')
    world = _resolve(LaunchConfiguration('world').perform(context), 'worlds', pkg)
    map_arg = LaunchConfiguration('map').perform(context)
    if map_arg:
        map_yaml = _resolve(map_arg, 'maps', pkg)
    else:
        slam_map = os.path.join(pkg, 'maps', 'office_slam.yaml')
        gt_map = os.path.join(pkg, 'maps', 'office_gt.yaml')
        map_yaml = slam_map if os.path.exists(slam_map) else gt_map
    params = LaunchConfiguration('params_file').perform(context) or \
        os.path.join(bringup, 'params', 'nav2_params.yaml')
    print(f'[tb3_mission_lab] world  = {world}\n[tb3_mission_lab] map    = {map_yaml}\n'
          f'[tb3_mission_lab] params = {params}')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'world': world,
            'map': map_yaml,
            'slam': 'False',
            'params_file': params,
            'headless': LaunchConfiguration('headless').perform(context),
            'x_pose': '0.0', 'y_pose': '0.0', 'yaw': '0.0',
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='office_world.sdf'),
        DeclareLaunchArgument('map', default_value='', description='maps/ 안의 yaml 또는 절대 경로'),
        DeclareLaunchArgument('headless', default_value='False'),
        DeclareLaunchArgument('params_file', default_value=''),
        OpaqueFunction(function=_include),
    ])
