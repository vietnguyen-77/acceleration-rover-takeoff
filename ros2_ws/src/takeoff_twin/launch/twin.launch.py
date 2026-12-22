"""Live digital twin: the RViz rover moves with the real one (or the fake one).

Run it with:
    ros2 launch takeoff_twin twin.launch.py              # real rover, laptop on the TakeoffTune Wi-Fi
    ros2 launch takeoff_twin twin.launch.py fake:=true   # made-up data, no rover needed
    ros2 launch takeoff_twin twin.launch.py tuner:=true  # plus the tuner window
    ros2 launch takeoff_twin twin.launch.py sliders:=true  # move the joints by hand
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('takeoff_twin')
    xacro_file = os.path.join(share, 'urdf', 'takeoff_rover.urdf.xacro')
    rviz_file = os.path.join(share, 'rviz', 'twin.rviz')
    config_file = os.path.join(share, 'config', 'twin.yaml')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    fake = LaunchConfiguration('fake')   # value of the fake:= argument
    sliders = LaunchConfiguration('sliders')
    # real rover only when not faking and not using sliders
    real_rover = PythonExpression(["'", fake, "' != 'true' and '", sliders, "' != 'true'"])

    return LaunchDescription([
        # command line arguments
        DeclareLaunchArgument('fake', default_value='false', description='use the fake rover'),
        DeclareLaunchArgument('rover_url', default_value='http://192.168.4.1',
                              description="the rover's Wi-Fi address"),
        DeclareLaunchArgument('tuner', default_value='false', description='open the tuner window'),
        DeclareLaunchArgument('sliders', default_value='false',
                              description='joint sliders instead of rover data'),

        # model + /tf from /joint_states
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),

        # rover/status -> joint_states, odom -> base_link, trail, label
        Node(package='takeoff_twin', executable='twin_bridge', output='screen',
             parameters=[config_file],
             condition=UnlessCondition(sliders)),

        # where rover/status comes from: the fake rover, or the real one over Wi-Fi
        Node(package='takeoff_twin', executable='fake_rover', output='screen',
             condition=IfCondition(fake)),
        Node(package='takeoff_twin', executable='web_bridge', output='screen',
             parameters=[{'base_url': LaunchConfiguration('rover_url')}],
             condition=IfCondition(real_rover)),

        # sliders mode: no twin_bridge, so sliders move the joints and base_link sits still
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(sliders)),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_link', '--z', '0.03373'],
             condition=IfCondition(sliders)),

        # sliders window for the rover's settings
        Node(package='takeoff_twin', executable='tuner', output='screen',
             condition=IfCondition(LaunchConfiguration('tuner'))),

        # 3D view
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file]),
    ])
