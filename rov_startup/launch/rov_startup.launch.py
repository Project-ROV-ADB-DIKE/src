import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        # Contoh 1: Menjalankan node ROS 2 kustom Anda
        Node(
            package='rovros',  # Ganti dengan package node Anda
            executable='att_node',     # Ganti dengan nama executable node Anda
            name='rov_att',
            output='log'
        ),

        Node(
            package='rovros',  # Ganti dengan package node Anda
            executable='camera_node',     # Ganti dengan nama executable node Anda
            name='rov_cam',
            output='log'
        ),
        
        Node(
            package='rovros',  # Ganti dengan package node Anda
            executable='control_node',     # Ganti dengan nama executable node Anda
            name='rov_ctrl',
            output='log'
        ),
        
        Node(
            package='rovros',  # Ganti dengan package node Anda
            executable='depth_node',     # Ganti dengan nama executable node Anda
            name='rov_depth',
            output='log'
        ),             
        
        Node(
            package='rovros',  # Ganti dengan package node Anda
            executable='joyudp_node',     # Ganti dengan nama executable node Anda
            name='rov_joystk',
            output='log'
        ),               
    ])