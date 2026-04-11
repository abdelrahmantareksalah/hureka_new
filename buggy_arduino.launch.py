import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get the path to your folder
    home_path = os.path.expanduser('~')
    script_dir = os.path.join(home_path, 'hureka_new')

    rosbridge_dir = get_package_share_directory('rosbridge_server')

    return LaunchDescription([
        
        # 0. Start ROSBridge
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(rosbridge_dir, 'launch', 'rosbridge_websocket_launch.xml'))
        ),

        # 1. Start Arduino USB Bridge
        ExecuteProcess(
            cmd=['python3', os.path.join(script_dir, 'arduino_bridge.py')],
            output='screen'
        ),

        # 2. Start GPS Translator
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            output='screen',
            parameters=[os.path.join(script_dir, 'navsat.yaml')],
            remappings=[('gps/fix', '/flutter/gps'), ('imu', '/imu/data_raw')]
        ),

        # 3. Start EKF
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(script_dir, 'ekf.yaml')]
        )

    ])