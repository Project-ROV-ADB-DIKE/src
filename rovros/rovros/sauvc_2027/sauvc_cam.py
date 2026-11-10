"""sauvc_cam: FPV image -> ROVCamera (detections) + debug image.

Topics
    in   /sauvc/camera/image   sensor_msgs/Image
    out  /sauvc/detection      rov_msgs/ROVCamera
    out  /sauvc/debug          sensor_msgs/Image, rgb8

Detector (parameter model_path)
    ""      classical HSV gate detector, no ML
    "*.pt"  YOLO (phase 2; logs an error and falls back to HSV for now)

Mode
    camera  metadata only, detection_active=false
    auv     run the detector, detection_active=true
"""

import time
from types import SimpleNamespace

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from rov_msgs.msg import ROVCamera, ROVDetection

from .detectors.base import Detection
from .detectors.classical import ClassicalGateDetector

#Parameter defaults; names must match config/sauvc.yaml
DEFAULTS = {
    'image_topic': '/sauvc/camera/image',
    'detection_topic': '/sauvc/detection',
    'debug_topic': '/sauvc/debug',
    'mode': 'auv',              #camera | auv
    'model_path': '',           #'' = HSV, *.pt = YOLO (phase 2)
    'class_names': ['gate'],
    'hsv_min': [8, 120, 120],
    'hsv_max': [25, 255, 255],
    'min_post_height_px': 12,
    'max_gap_px': 2,
    'smooth_alpha': 0.5,        #0 = no smoothing, 1 = raw measurement
    'publish_debug': True,
}


class SauvcCam(Node):

    def __init__(self):
        super().__init__('sauvc_cam')
        self.cfg = self._params()

        self.mode = self.cfg.mode.lower()
        if self.mode not in ('camera', 'auv'):
            self.get_logger().error(
                f"Unknown mode '{self.cfg.mode}', using 'camera' "
                '(valid: camera, auv)'
            )
            self.mode = 'camera'

        self.detector = self._make_detector()
        self.bridge = CvBridge()

        self.detection_pub = self.create_publisher(
            ROVCamera, self.cfg.detection_topic, 10
        )
        self.debug_pub = self.create_publisher(Image, self.cfg.debug_topic, 2)

        #Depth 1: drop stale frames instead of queueing them
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Image, self.cfg.image_topic, self.on_image, qos
        )

        self._ema = None
        self._fps = 0.0
        self._last_frame = None

        self.get_logger().info(
            f'sauvc_cam ready: mode={self.mode}, '
            f'detector={self.detector.name}, '
            f'image={self.cfg.image_topic}, out={self.cfg.detection_topic}'
        )

    def _params(self):
        """Declare every default once, then return a plain attribute object."""
        self.declare_parameters('', list(DEFAULTS.items()))
        return SimpleNamespace(**{
            name: self.get_parameter(name).value for name in DEFAULTS
        })

    #-------------------------------------------------------------- backend
    def _make_detector(self):
        if self.cfg.model_path:
            #Phase 2: replace with YoloDetector(self.cfg.model_path, ...)
            self.get_logger().error(
                f'model_path is set ({self.cfg.model_path}) but the YOLO '
                'backend is not implemented yet; using HSV for now'
            )

        return ClassicalGateDetector(
            hsv_min=self.cfg.hsv_min,
            hsv_max=self.cfg.hsv_max,
            min_post_height_px=self.cfg.min_post_height_px,
            max_gap_px=self.cfg.max_gap_px,
            class_id=self.cfg.class_names[0],
        )

    #------------------------------------------------------------- callback
    def on_image(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001 - keep the node alive
            self.get_logger().error(f'Cannot convert image: {exc}')
            return

        height, width = frame.shape[:2]
        self._update_fps()

        detections = []
        if self.mode == 'auv':
            detections = self._smoothed(self.detector.detect(frame))

        self.detection_pub.publish(
            self._message(msg.header, width, height, detections)
        )

        if self.cfg.publish_debug:
            #rgb8 (not bgr8) so the image can also be bridged into Gazebo:
            #gz.msgs.Image has no usable encoding field in this build, so
            #Gazebo interprets the bytes as RGB. rqt_image_view honours the
            #ROS encoding either way.
            status = (
                f'{self.mode} | {self.detector.name} | {self._fps:.1f} fps | '
                f'{len(detections)} det'
            )
            debug = draw_debug(frame, detections, status)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(
                cv2.cvtColor(debug, cv2.COLOR_BGR2RGB), encoding='rgb8'
            ))

    #--------------------------------------------------------------- message
    def _message(self, header, width, height, detections):
        out = ROVCamera()
        out.header = header
        out.mode = self.mode
        out.detection_active = self.mode == 'auv'
        out.detector = self.detector.name
        out.image_width = int(width)
        out.image_height = int(height)
        out.fps = float(self._fps)
        out.encoding = 'bgr8'

        centre = width / 2.0
        for det in detections:
            item = ROVDetection()
            item.class_id = det.class_id
            item.bbox_w = float(det.width)
            item.bbox_h = float(det.height)
            item.center_x = float(det.center_x)
            item.center_y = float(det.center_y)
            item.error_x = float(det.center_x - centre)
            item.error_x_norm = float(item.error_x / centre)
            item.score = float(det.score)
            out.detections.append(item)

        return out

    #------------------------------------------------------------- smoothing
    def _smoothed(self, detections):
        """EMA on the box geometry so the yaw command does not jitter."""
        if not detections:
            self._ema = None
            return []

        det = detections[0]
        alpha = min(max(self.cfg.smooth_alpha, 0.0), 1.0)
        current = (det.x1, det.y1, det.x2, det.y2)

        if self._ema is None or alpha == 0.0:
            self._ema = list(current)
            return detections

        self._ema = [
            alpha * new + (1.0 - alpha) * old
            for new, old in zip(current, self._ema)
        ]
        smooth = Detection(
            class_id=det.class_id,
            x1=self._ema[0],
            y1=self._ema[1],
            x2=self._ema[2],
            y2=self._ema[3],
            score=det.score,
        )
        return [smooth] + detections[1:]

    #------------------------------------------------------------------- fps
    def _update_fps(self):
        now = time.monotonic()
        if self._last_frame is not None:
            dt = now - self._last_frame
            if dt > 0.0:
                instant = 1.0 / dt
                self._fps = instant if self._fps == 0.0 else (
                    0.9 * self._fps + 0.1 * instant
                )
        self._last_frame = now


#-------------------------------------------------------------- debug image
GREEN = (0, 255, 0)
RED = (0, 0, 255)
YELLOW = (0, 255, 255)
WHITE = (255, 255, 255)


def draw_debug(frame, detections, status):
    """Return a copy of `frame` (BGR) with boxes, error line and status."""
    canvas = frame.copy()
    height, width = canvas.shape[:2]
    centre = width // 2

    cv2.line(canvas, (centre, 0), (centre, height), WHITE, 1)

    for det in detections:
        x1, y1 = int(round(det.x1)), int(round(det.y1))
        x2, y2 = int(round(det.x2)), int(round(det.y2))
        cx, cy = int(round(det.center_x)), int(round(det.center_y))

        cv2.rectangle(canvas, (x1, y1), (x2, y2), GREEN, 2)
        cv2.circle(canvas, (cx, cy), 4, RED, -1)
        cv2.line(canvas, (centre, cy), (cx, cy), YELLOW, 1)

        label = (
            f'{det.class_id} err={det.center_x - centre:+.0f}px '
            f'{det.width:.0f}x{det.height:.0f}px'
        )
        cv2.putText(
            canvas, label, (x1, max(y1 - 8, 14)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, GREEN, 1, cv2.LINE_AA
        )

    cv2.putText(
        canvas, status, (10, height - 12),
        cv2.FONT_HERSHEY_SIMPLEX, 0.5, YELLOW, 1, cv2.LINE_AA
    )
    return canvas


def main(args=None):
    rclpy.init(args=args)
    node = SauvcCam()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
