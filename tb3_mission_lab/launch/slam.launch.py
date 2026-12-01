"""SLAM 모드: Gazebo(사무실 월드) + TurtleBot3 + slam_toolbox + Nav2 + RViz.

  ros2 launch tb3_mission_lab slam.launch.py                 # 기본: office_world.sdf
  ros2 launch tb3_mission_lab slam.launch.py world:=my_world.sdf headless:=True
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(context):
    pkg = get_package_share_directory('tb3_mission_lab')
    bringup = get_package_share_directory('nav2_bringup')
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(pkg, 'worlds', world)
    params = LaunchConfiguration('params_file').perform(context) or \
        os.path.join(bringup, 'params', 'nav2_params.yaml')
    print(f'[tb3_mission_lab] world  = {world}\n[tb3_mission_lab] params = {params}')
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'tb3_simulation_launch.py')),
        launch_arguments={
            'world': world,
            'slam': 'True',
            'params_file': params,
            'headless': LaunchConfiguration('headless').perform(context),
            'x_pose': '0.0', 'y_pose': '0.0', 'yaw': '0.0',   # 레이아웃의 '@' = 원점
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='office_world.sdf',
                              description='worlds/ 안의 파일 이름 또는 절대 경로'),
        DeclareLaunchArgument('headless', default_value='False', description='Gazebo GUI 끄기'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Nav2 파라미터 (비우면 nav2_bringup 기본값)'),
        OpaqueFunction(function=_include),
    ])
