"""Mode SAUVC kualifikasi di Gazebo: FPV -> deteksi -> misi.

Alur:
    Gazebo fpv_camera --bridge--> /sauvc/camera/image
    sauvc_cam    -> /sauvc/detection (ROVCamera) + /sauvc/debug
    sauvc_qual   -> /rov/control/command (ROVControl)
    control_node -> Pixhawk / ArduSub SITL

Prerequisite: SITL + mavlink-router sudah jalan (lihat RUNBOOK_SIMULASI.md).

Trigger misi di simulasi (tidak ada tangan untuk memiringkan ROV):
    ros2 topic pub --once /rov/mission/trigger std_msgs/msg/Empty

Trigger kedua saat misi berjalan = abort (netral + disarm).

Run:
    ros2 launch rov_startup sauvc_qual_sim.launch.py
    ros2 launch rov_startup sauvc_qual_sim.launch.py show_debug:=true
    ros2 launch rov_startup sauvc_qual_sim.launch.py world:=sauvc_qualification
    ros2 launch rov_startup sauvc_qual_sim.launch.py start_drivers:=false  # deteksi saja
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    world = LaunchConfiguration('world').perform(context)
    model = LaunchConfiguration('model').perform(context)
    use_rolltrig = LaunchConfiguration('use_rolltrig').perform(context)
    show_debug = LaunchConfiguration('show_debug').perform(context)
    start_drivers = LaunchConfiguration('start_drivers').perform(context)

    config = os.path.join(
        get_package_share_directory('rovros'), 'config', 'sauvc.yaml'
    )

    #Topic gambar dari sensor FPV di dalam world Gazebo
    gz_image_topic = (
        f'/world/{world}/model/{model}/link/base_link/sensor/fpv_camera/image'
    )

    actions = [
        #Gazebo (gz-transport) -> ROS 2
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='fpv_image_bridge',
            arguments=[f'{gz_image_topic}@sensor_msgs/msg/Image[gz.msgs.Image'],
            remappings=[(gz_image_topic, '/sauvc/camera/image')],
            output='screen',
        ),

        #Deteksi (satu-satunya node yang perlu diubah saat pindah ke YOLO:
        #cukup ganti model_path di config/sauvc.yaml)
        Node(
            package='rovros',
            executable='sauvc_cam',
            name='sauvc_cam',
            output='screen',
            parameters=[config],
        ),

        #ROS 2 -> Gazebo: gambar debug (bbox) supaya muncul di panel
        #"Detection (SAUVC)" pada worlds/fpv_gui.config.
        #']' = arah ROS -> gz, kebalikan dari bridge FPV di atas.
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='debug_image_bridge',
            arguments=['/sauvc/debug@sensor_msgs/msg/Image]gz.msgs.Image'],
            output='screen',
        ),

        #Algoritma kualifikasi
        Node(
            package='rovros',
            executable='sauvc_qual',
            name='sauvc_qual',
            output='screen',
            parameters=[config],
        ),
    ]

    #Driver ke Pixhawk/SITL. Matikan (start_drivers:=false) kalau hanya mau
    #menguji deteksi tanpa SITL/mavlink-router.
    drivers = [
        Node(
            package='rovros', executable='control_node',
            name='rov_control', output='screen',
            condition=IfCondition(start_drivers),
        ),
        Node(
            package='rovros', executable='depth_node',
            name='rov_depth', output='screen',
            condition=IfCondition(start_drivers),
        ),
        Node(
            package='rovros', executable='att_node',
            name='rov_attitude', output='screen',
            condition=IfCondition(start_drivers),
        ),
    ]
    actions.extend(drivers)

    #Trigger lewat kemiringan roll (robot asli). Di simulasi cukup publish
    #Empty ke /rov/mission/trigger.
    actions.append(
        Node(
            package='rovros', executable='rolltrig_node',
            name='rov_roll_trigger', output='screen',
            condition=IfCondition(use_rolltrig),
        )
    )

    #Jendela debug bounding box
    actions.append(
        ExecuteProcess(
            cmd=['rqt_image_view', '/sauvc/debug'],
            output='screen',
            condition=IfCondition(show_debug),
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value='sauvc_qualification',
            description='Nama world di dalam file .world (prefix topik Gazebo)',
        ),
        DeclareLaunchArgument(
            'model', default_value='bluerov2_heavy',
            description='Nama model ROV di dalam world',
        ),
        DeclareLaunchArgument(
            'use_rolltrig', default_value='false',
            description='true = pakai rolltrig_node (robot asli), '
                        'false = trigger manual lewat topik',
        ),
        DeclareLaunchArgument(
            'show_debug', default_value='false',
            description='true = buka rqt_image_view /sauvc/debug',
        ),
        DeclareLaunchArgument(
            'start_drivers', default_value='true',
            description='true = jalankan control/depth/att node (butuh SITL)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
