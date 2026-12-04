import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('lart_path_planner'), 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='lart_path_planner',
            executable='path_planner_node', #add_executable(path_planner_node) CMakeLists.txt
            name='path_planner_node', #Node("path_planner_node") path_planner.cpp
            parameters=[config],
            output='screen',
        ),
    ])