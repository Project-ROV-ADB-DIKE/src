"""Camera node: preview kamera ke jendela OpenCV.

Default ringan: MJPG 1280x720, jendela tampil 960x540, buffer 1 frame.
Device dicoba berurutan karena kamera UVC sering memunculkan node
metadata di /dev/video1.

Kalau MJPG tidak didukung, driver memilih format lain (biasanya YUYV)
dan resolusi hasil negosiasi dicetak di log.

USE_GSTREAMER = True memakai decode hardware Jetson (nvjpegdec).
Kalau pipeline gagal, node otomatis kembali ke V4L2 biasa.

Run:
    ros2 run rovros camera_node
"""

import time

import cv2
import rclpy
from rclpy.node import Node

#Kamera UVC biasanya punya satu node capture dan satu node metadata
CAMERA_DEVICES = ['/dev/video0', '/dev/video1']

WIDTH, HEIGHT = 1280, 720
FPS = 30

#Jendela lebih kecil dari capture supaya biaya render turun
DISPLAY_WIDTH, DISPLAY_HEIGHT = 960, 540
WINDOW_NAME = 'ROV Camera'

#Decode hardware Jetson; matikan kalau pipeline tidak tersedia
USE_GSTREAMER = False
GST_PIPELINE = (
    'v4l2src device={device} io-mode=2 ! '
    'image/jpeg,width=1280,height=720,framerate=30/1 ! '
    'nvjpegdec ! videoconvert ! video/x-raw,format=BGR ! '
    'appsink drop=true max-buffers=1 sync=false'
)

STATUS_INTERVAL = 5.0   #detik, cetak FPS terukur


class ROVCameraNode(Node):

    def __init__(self):
        super().__init__('rov_camera_node')

        self.cap = self.open_camera()

        try:
            cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WINDOW_NAME, DISPLAY_WIDTH, DISPLAY_HEIGHT)
        except cv2.error as error:
            self.get_logger().error(
                'Cannot open window. Run this node from a terminal on the '
                'Jetson desktop (DISPLAY set), not over plain SSH.'
            )
            self.get_logger().error(str(error))
            self.release()
            raise

        self.running = True
        self.frame_count = 0
        self.last_status_time = time.monotonic()

        self.timer = self.create_timer(1.0 / FPS, self.camera_loop)

        self.get_logger().info('Camera running (press q in window to stop)')

    #------------------------------------------------------------ open camera
    def open_camera(self):
        for device in CAMERA_DEVICES:
            cap = self.try_device(device)
            if cap is not None:
                width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                fps = cap.get(cv2.CAP_PROP_FPS)
                self.get_logger().info(
                    f'Camera opened: {device} {width}x{height} @ {fps:.0f} FPS'
                )
                return cap

        self.get_logger().error(f'Cannot open camera on {CAMERA_DEVICES}')
        raise RuntimeError('Camera initialization failed')

    def try_device(self, device):
        #Coba decode hardware dulu kalau diaktifkan
        if USE_GSTREAMER:
            cap = cv2.VideoCapture(
                GST_PIPELINE.format(device=device), cv2.CAP_GSTREAMER
            )
            if self.is_usable(cap):
                return cap
            cap.release()

        #MJPG jauh lebih ringan dari YUYV; kalau ditolak, pakai format bawaan
        for fourcc in ('MJPG', None):
            cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                return None

            if fourcc is not None:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
            cap.set(cv2.CAP_PROP_FPS, FPS)

            #Simpan hanya frame terbaru, jangan menumpuk antrean
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            if self.is_usable(cap):
                return cap

            cap.release()

        return None

    @staticmethod
    def is_usable(cap):
        if not cap.isOpened():
            return False
        ok, _ = cap.read()
        return bool(ok)

    #------------------------------------------------------------------ loop
    def camera_loop(self):
        if not self.running:
            return

        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warning(
                'Failed to capture frame', throttle_duration_sec=1.0
            )
            return

        self.frame_count += 1
        cv2.imshow(WINDOW_NAME, frame)

        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            self.get_logger().info('Stopping camera node...')
            self.running = False
            self.timer.cancel()
            self.release()
            return

        self.log_status()

    def log_status(self):
        now = time.monotonic()
        elapsed = now - self.last_status_time
        if elapsed < STATUS_INTERVAL:
            return

        fps = self.frame_count / elapsed
        self.get_logger().info(f'[CAMERA] {fps:.1f} FPS')
        self.frame_count = 0
        self.last_status_time = now

    #-------------------------------------------------------------- shutdown
    def release(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        cv2.destroyAllWindows()

    def destroy_node(self):
        self.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ROVCameraNode()
    try:
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
