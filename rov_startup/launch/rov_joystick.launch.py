"""Mode joystick: jalankan ROV dengan input dari joystick.

Prerequisite: mavlink-router sudah jalan (scripts/start_mavlink_router.sh).
Input: joystick di PC operator mengirim JSON ke port 5005.

Run:
    ros2 launch rov_startup rov_joystick.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rovros',
            executable='joyudp_node',
            name='joystick_receiver',
            output='screen',
        ),
        Node(
            package='rovros',
            executable='failsafe_node',
            name='rov_failsafe',
            output='screen',
        ),
        Node(
            package='rovros',
            executable='control_node',
            name='rov_control',
            output='screen',
        ),
        Node(
            package='rovros',
            executable='att_node',
            name='rov_attitude',
            output='screen',
        ),
        Node(
            package='rovros',
            executable='depth_node',
            name='rov_depth',
            output='screen',
        ),
        #comment this out if the Jetson runs headless
        Node(
            package='rovros',
            executable='camera_node',
            name='rov_camera',
            output='screen',
        ),
    ])
