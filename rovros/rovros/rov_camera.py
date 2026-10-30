"""Camera node: shows the ROV camera feed in an OpenCV window.

Note: this only works on a Jetson with a display attached (not headless).
For a headless Jetson, stream the video to the operator PC instead
(e.g. GStreamer/UDP) and remove the imshow part.
"""

import rclpy
from rclpy.node import Node

import cv2

CAMERA_INDEX = 0
WIDTH, HEIGHT, FPS = 1920, 1080, 30
WINDOW_NAME = 'ROV Camera'


class ROVCameraNode(Node):

    def __init__(self):
        super().__init__('rov_camera_node')

        self.cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().error('Cannot open camera')
            raise RuntimeError('Camera initialization failed')

        #MJPG keeps USB bandwidth low at 1080p
        fourcc = cv2.VideoWriter_fourcc(*'MJPG')
        self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        self.cap.set(cv2.CAP_PROP_FPS, FPS)

        self.get_logger().info(
            f'Camera: {self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)}x'
            f'{self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)}'
        )

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW_NAME, 1280, 720)

        self.running = True
        self.timer = self.create_timer(1.0 / FPS, self.camera_loop)  #30 Hz

        self.get_logger().info('Camera node started (press q in window to stop)')

    def camera_loop(self):
        if not self.running:
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warning('Failed to capture frame', throttle_duration_sec=1.0)
            return

        cv2.imshow(WINDOW_NAME, frame)

        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            self.get_logger().info('Stopping camera node...')
            self.running = False
            self.timer.cancel()
            self.release()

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
