"""Roll trigger node: membaca kemiringan roll dari /rov/sensor/attitude.

Trigger: robot dimiringkan ke KANAN (roll positif) melewati TRIGGER_ANGLE
dan ditahan selama MIN_HOLD_TIME. Setiap trigger mem-publish satu pesan
kosong (std_msgs/Empty) ke /rov/mission/trigger.

Node ini hanya mendeteksi trigger - tidak tahu apa-apa soal misi.
Keputusan "mulai / berhenti / abaikan" ada di rov_mission.

Setelah satu trigger, node tidak bisa trigger lagi sampai robot dimiringkan
kembali di bawah RELEASE_ANGLE. Ini mencegah satu gerakan tangan menghasilkan
beberapa trigger.

Node ini tidak memeriksa apakah robot sedang di air atau di udara.

Run:
    ros2 run rovros rolltrig_node
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty

from rov_msgs.msg import ROVAttitude

TRIGGER_ANGLE = 30.0     #derajat, miring ke kanan (CW) untuk memicu trigger
RELEASE_ANGLE = 20.0     #derajat, harus dimiringkan kembali di bawah ini sebelum bisa trigger lagi
MIN_HOLD_TIME = 0.4      #detik, kemiringan harus bertahan di atas TRIGGER_ANGLE selama ini
COOLDOWN_TIME = 1.5      #detik, jarak waktu minimal antar trigger


class ROVRollTriggerNode(Node):

    def __init__(self):
        super().__init__('rov_roll_trigger_node')

        self.publisher = self.create_publisher(
            Empty, '/rov/mission/trigger', 10
        )

        self.attitude_subscription = self.create_subscription(
            ROVAttitude, '/rov/sensor/attitude', self.attitude_callback, 10
        )

        #True = robot sudah tegak kembali, trigger baru boleh dideteksi
        self.ready_for_trigger = True

        #Waktu saat kemiringan mulai melewati TRIGGER_ANGLE
        self.tilt_start_time = None

        #Waktu trigger terakhir, None berarti belum pernah trigger
        self.last_trigger_time = None

        #Jumlah trigger yang sudah dikirim
        self.trigger_count = 0

        self.get_logger().info(
            f'Roll trigger ready (trigger > {TRIGGER_ANGLE} deg, hold {MIN_HOLD_TIME}s)'
        )

    def attitude_callback(self, msg: ROVAttitude):
        roll = float(msg.roll)
        now = time.monotonic()

        #Robot sudah tegak kembali: izinkan trigger berikutnya
        if roll < RELEASE_ANGLE:
            self.ready_for_trigger = True
            self.tilt_start_time = None
            return

        #Belum melewati TRIGGER_ANGLE: batalkan hitungan tahan
        if roll <= TRIGGER_ANGLE:
            self.tilt_start_time = None
            return

        #Trigger ini sudah dipakai, tunggu robot ditegakkan dulu
        if not self.ready_for_trigger:
            return

        #Kemiringan baru mulai: catat waktunya
        if self.tilt_start_time is None:
            self.tilt_start_time = now
            return

        #Belum cukup lama bertahan
        if now - self.tilt_start_time < MIN_HOLD_TIME:
            return

        #Trigger sebelumnya masih terlalu dekat
        if self.last_trigger_time is not None:
            if now - self.last_trigger_time < COOLDOWN_TIME:
                return

        #Semua syarat terpenuhi
        self.ready_for_trigger = False
        self.last_trigger_time = now
        self.trigger_count += 1

        self.publisher.publish(Empty())

        self.get_logger().warn(f'TRIGGER #{self.trigger_count} (roll={roll:+.1f})')


def main(args=None):
    rclpy.init(args=args)
    node = ROVRollTriggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
