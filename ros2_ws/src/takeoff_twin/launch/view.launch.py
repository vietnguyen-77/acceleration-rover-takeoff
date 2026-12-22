"""View the rover model in RViz and move its joints with sliders (no rover needed).

Run it with:  ros2 launch takeoff_twin view.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('takeoff_twin')   # where colcon installed our files
    xacro_file = os.path.join(share, 'urdf', 'takeoff_rover.urdf.xacro')
    rviz_file = os.path.join(share, 'rviz', 'view.rviz')

    # run xacro on the file, the output (plain URDF) becomes robot_description
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        # model on /robot_description, link positions on /tf
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),

        # slider window, publishes /joint_states
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),

        # 3D view
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
