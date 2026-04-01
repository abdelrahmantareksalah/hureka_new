import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    # Get the path to your folder
    home_path = os.path.expanduser('~')
    script_dir = os.path.join(home_path, 'hureka_new')

    return LaunchDescription([
        
        # 1. Start IMU Driver
        ExecuteProcess(
            cmd=['python3', os.path.join(script_dir, 'gy87_driver.py')],
            output='screen'.
        ),
        
        # 2. Start Encoder Driver
        ExecuteProcess(
            cmd=['python3', os.path.join(script_dir, 'encoder_driver.py')],
            output='screen'
        ),

        # 3. Start GPS Translator (This IS a formal ROS node, so we keep Node)
        Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            output='screen',
            parameters=[os.path.join(script_dir, 'navsat.yaml')],
            remappings=[('gps/fix', '/flutter/gps'), ('imu', '/imu/data_raw')]
        ),

        # 4. Start EKF (This IS a formal ROS node)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(script_dir, 'ekf.yaml')]
        ),

        # 5. Start Network
        ExecuteProcess(
            cmd=['python3', os.path.join(script_dir, 'network.py')],
            output='screen'
        ),

        # 6. Start Main Control
        ExecuteProcess(
            cmd=['python3', os.path.join(script_dir, 'main.py')],
            output='screen'
        )
    ])