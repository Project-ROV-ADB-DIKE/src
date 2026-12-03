"""Mode video submission: misi AUV tanpa link ke laptop.

Prerequisite: mavlink-router sudah jalan (scripts/script_mavrouter.sh).
Trigger: miringkan robot ke kanan > 50 deg selama 0.4 s.
Abort: miringkan lagi saat misi masih berjalan.

Node yang dijalankan:
    control_node         - perintah ke Pixhawk
    att_node             - roll untuk trigger
    depth_node           - kedalaman (hanya untuk log)
    rolltrig_node        - deteksi trigger
    videosubmission_node - urutan fase misi

failsafe_node sengaja TIDAK dijalankan: dia juga menulis ke
/rov/control/command, sehingga bertabrakan dengan videosubmission_node.

camera_node tidak dijalankan di sini: untuk sekarang dia hanya menampilkan
jendela OpenCV (belum merekam ke file). Jalankan manual kalau perlu:
    ros2 run rovros camera_node

Run:
    ros2 launch rov_startup rov_videosubmission.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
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
        Node(
            package='rovros',
            executable='rolltrig_node',
            name='rov_roll_trigger',
            output='screen',
        ),
        Node(
            package='rovros',
            executable='videosubmission_node',
            name='rov_video_submission',
            output='screen',
        ),
        Node(
            package='rovros',
            executable='camera_node',
            name='rov_camera',
            output='screen',
        ),
    ])
