import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    # Get the path to your folder
    home_path = os.path.expanduser('~')
    script_dir = os.path.join(home_path, 'hureka_new')

    return LaunchDescription([
        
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