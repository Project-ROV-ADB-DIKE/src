"""Video submission node: menjalankan misi AUV dengan timer per fase.

Alur: robot diam menunggu trigger, lalu menjalankan fase berurutan
(ARM, DIVE, FORWARD, TURN, BACK, STOP), lalu kembali diam.

Trigger: satu pesan kosong di /rov/mission/trigger (dari rov_rolltrig).
Semua keputusan misi ada di node ini - node trigger hanya memberi tanda.

Setiap fase punya durasi sendiri (open-loop). Tidak ada timer global.
Misi selalu selesai karena fase terakhir pasti habis.

Mode selama misi: ALT_HOLD, supaya kedalaman tetap terjaga saat heave = 0.
Mode saat diam / abort / selesai: MANUAL.

Perintah dikirim terus ke /rov/control/command (20 Hz) supaya watchdog
rov_control tidak pernah aktif. Saat diam, perintah = netral + disarm.

Run:
    ros2 run rovros videosubmission_node
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from rov_msgs.msg import ROVControl

#(nama, durasi detik, surge, heave, yaw)
#surge + = maju, heave - = turun, yaw + = belok kanan (CW)
#heave 0 saat ALT_HOLD = tahan kedalaman
PHASES = [
    ('ARM', 1.0, 0.00, 0.00, 0.00),
    ('DIVE', 2.5, 0.00, -0.40, 0.00),
    ('FORWARD', 7.0, 0.50, 0.00, 0.00),
    ('TURN', 4.5, 0.00, 0.00, 0.50),
    ('BACK', 6.5, 0.50, 0.00, 0.00),
    ('STOP', 0.5, 0.00, 0.00, 0.00),
]

PUBLISH_PERIOD = 0.05   #detik, 20 Hz (watchdog rov_control 0.5 s)


class ROVVideoSubmissionNode(Node):

    def __init__(self):
        super().__init__('rov_video_submission_node')

        self.publisher = self.create_publisher(
            ROVControl, '/rov/control/command', 10
        )

        self.trigger_subscription = self.create_subscription(
            Empty, '/rov/mission/trigger', self.trigger_callback, 10
        )

        #None = tidak ada misi, 0 = fase pertama, 1 = fase kedua, dan seterusnya
        self.phase_index = None

        #Waktu mulai fase yang sekarang
        self.phase_start_time = None

        self.timer = self.create_timer(PUBLISH_PERIOD, self.control_loop)

        self.get_logger().info('Video submission ready, waiting for trigger')

    def trigger_callback(self, msg: Empty):
        if self.phase_index is None:
            self.start_mission()
        else:
            self.abort_mission()

    def start_mission(self):
        self.phase_index = 0
        self.phase_start_time = time.monotonic()

        total_time = sum(phase[1] for phase in PHASES)
        self.get_logger().warn(f'MISSION START ({total_time:.1f}s, ALT_HOLD)')
        self.log_phase()

    def abort_mission(self):
        self.phase_index = None
        self.phase_start_time = None
        self.publish_idle()
        self.get_logger().warn('MISSION ABORT -> neutral + disarm + MANUAL')

    def control_loop(self):
        now = time.monotonic()

        #Tidak ada misi: tahan netral, disarm, mode MANUAL
        if self.phase_index is None:
            self.publish_idle()
            return

        #Fase sekarang sudah habis: pindah ke fase berikutnya
        while now - self.phase_start_time >= PHASES[self.phase_index][1]:
            self.phase_start_time += PHASES[self.phase_index][1]
            self.phase_index += 1

            #Semua fase sudah habis: misi selesai
            if self.phase_index >= len(PHASES):
                self.phase_index = None
                self.phase_start_time = None
                self.publish_idle()
                self.get_logger().warn('MISSION DONE -> neutral + disarm + MANUAL')
                return

            self.log_phase()

        name, duration, surge, heave, yaw = PHASES[self.phase_index]
        self.publish_command(
            arm=True, alt_hold=True, surge=surge, heave=heave, yaw=yaw
        )

    def publish_idle(self):
        self.publish_command(arm=False, alt_hold=False, surge=0.0, heave=0.0, yaw=0.0)

    def publish_command(self, arm, alt_hold, surge, heave, yaw):
        msg = ROVControl()
        msg.arm = arm
        msg.alt_hold = alt_hold
        msg.surge = surge
        msg.heave = heave
        msg.yaw = yaw
        self.publisher.publish(msg)

    def log_phase(self):
        name, duration, surge, heave, yaw = PHASES[self.phase_index]
        self.get_logger().info(
            f'PHASE {name} ({duration:.1f}s) '
            f'surge={surge:+.2f} heave={heave:+.2f} yaw={yaw:+.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ROVVideoSubmissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
