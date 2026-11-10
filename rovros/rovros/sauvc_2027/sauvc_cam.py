"""sauvc_cam: SAUVC camera node (detection front-end).

Image in  ->  ROVCamera out. The message carries the camera metadata plus one
ROVDetection per object, so the qualification algorithm (sauvc_qual) never
has to change when the detector changes.

Topics
    in   /sauvc/camera/image   sensor_msgs/Image
    out  /sauvc/detection      rov_msgs/ROVCamera
    out  /sauvc/debug          sensor_msgs/Image, rgb8 (bbox + error line)

Backend selection (parameter model_path)
    ""      classical HSV detector, no ML (used in simulation now)
    "*.pt"  YOLO via Ultralytics (phase 2, not implemented yet)

Mode
    camera  no detection: ROVCamera.mode="camera", detection_active=false
    auv     run the detector: mode="auv", detection_active=true

Run:
    ros2 run rovros sauvc_cam --ros-args --params-file <share>/config/sauvc.yaml
"""

import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from rov_msgs.msg import ROVCamera, ROVDetection

from .detectors.base import Detection
from .detectors.classical import ClassicalGateDetector

#Fallback smoothing factor when the parameter is not set
DEFAULT_SMOOTH_ALPHA = 0.5


class SauvcCamNode(Node):

    def __init__(self):
        super().__init__('sauvc_cam')

        #-------------------------------------------------------------- params
        self.declare_parameter('image_topic', '/sauvc/camera/image')
        self.declare_parameter('detection_topic', '/sauvc/detection')
        self.declare_parameter('debug_topic', '/sauvc/debug')

        self.declare_parameter('mode', 'auv')

        #Empty = classical detector; a .pt path selects YOLO (phase 2)
        self.declare_parameter('model_path', '')
        self.declare_parameter('class_names', ['gate'])

        #Classical detector parameters
        self.declare_parameter('hsv_min', [8, 120, 120])
        self.declare_parameter('hsv_max', [25, 255, 255])
        self.declare_parameter('min_post_height_px', 12)
        self.declare_parameter('max_gap_px', 2)

        #0.0 = no smoothing, 1.0 = trust the new measurement only
        self.declare_parameter('smooth_alpha', DEFAULT_SMOOTH_ALPHA)
        self.declare_parameter('publish_debug', True)

        self.image_topic = self.get_parameter('image_topic').value
        self.detection_topic = self.get_parameter('detection_topic').value
        self.debug_topic = self.get_parameter('debug_topic').value

        self.mode = str(self.get_parameter('mode').value).lower()
        if self.mode not in ('camera', 'auv'):
            self.get_logger().error(
                f"Unknown mode '{self.mode}', falling back to 'camera' "
                '(valid: camera, auv)'
            )
            self.mode = 'camera'

        self.smooth_alpha = float(self.get_parameter('smooth_alpha').value)
        self.publish_debug = bool(self.get_parameter('publish_debug').value)

        self.detector = self._make_detector()
        self.detector_name = self.detector.name

        #------------------------------------------------------------ ROS I/O
        self.bridge = CvBridge()
        self.detection_pub = self.create_publisher(
            ROVCamera, self.detection_topic, 10
        )
        self.debug_pub = self.create_publisher(Image, self.debug_topic, 2)

        #Depth 1: drop stale frames instead of queueing them
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_sub = self.create_subscription(
            Image, self.image_topic, self.image_callback, image_qos
        )

        #EMA state (None = nothing detected in the previous frame)
        self._smooth = None
        self._fps = 0.0
        self._last_frame_time = None

        self.get_logger().info(
            f'sauvc_cam ready: mode={self.mode}, detector={self.detector_name}, '
            f'image={self.image_topic}, out={self.detection_topic}'
        )

    #----------------------------------------------------------------- setup
    def _make_detector(self):
        model_path = str(self.get_parameter('model_path').value or '').strip()
        if model_path:
            #Phase 2: replace this branch with YoloDetector(model_path, ...)
            self.get_logger().error(
                f'model_path is set ({model_path}) but the YOLO backend is not '
                'implemented yet; using the classical detector for now'
            )

        return ClassicalGateDetector(
            hsv_min=self.get_parameter('hsv_min').value,
            hsv_max=self.get_parameter('hsv_max').value,
            min_post_height_px=self.get_parameter('min_post_height_px').value,
            max_gap_px=self.get_parameter('max_gap_px').value,
            class_id=self.get_parameter('class_names').value[0],
        )

    #-------------------------------------------------------------- callback
    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001 - keep the node alive
            self.get_logger().error(f'Cannot convert image: {exc}')
            return

        height, width = frame.shape[:2]
        self._update_fps()

        if self.mode == 'auv':
            detections = self._smooth_detections(self.detector.detect(frame))
        else:
            detections = []

        self.detection_pub.publish(
            self._make_message(msg, width, height, detections)
        )

        if self.publish_debug:
            #rgb8 (not bgr8) so the image can also be bridged into Gazebo:
            #gz.msgs.Image has no usable encoding field in this build, so
            #Gazebo interprets the bytes as RGB. rqt_image_view honours the
            #ROS encoding either way.
            debug = cv2.cvtColor(
                self._draw_debug(frame, detections), cv2.COLOR_BGR2RGB
            )
            self.debug_pub.publish(
                self.bridge.cv2_to_imgmsg(debug, encoding='rgb8')
            )

    #---------------------------------------------------------- message build
    def _make_message(self, image_msg, width, height, detections):
        out = ROVCamera()
        out.header = image_msg.header
        out.mode = self.mode
        out.detection_active = (self.mode == 'auv')
        out.detector = self.detector_name
        out.image_width = int(width)
        out.image_height = int(height)
        out.fps = float(self._fps)
        out.encoding = 'bgr8'

        center_u = width / 2.0
        for det in detections:
            item = ROVDetection()
            item.class_id = det.class_id
            item.bbox_w = float(det.width)
            item.bbox_h = float(det.height)
            item.center_x = float(det.center_x)
            item.center_y = float(det.center_y)
            item.error_x = float(det.center_x - center_u)
            item.error_x_norm = float(item.error_x / center_u)
            item.score = float(det.score)
            out.detections.append(item)

        return out

    #------------------------------------------------------------- smoothing
    def _smooth_detections(self, detections):
        """EMA on the box geometry so the yaw command does not jitter."""
        if not detections:
            self._smooth = None
            return []

        det = detections[0]
        alpha = min(max(self.smooth_alpha, 0.0), 1.0)

        if self._smooth is None or alpha == 0.0:
            self._smooth = [det.x1, det.y1, det.x2, det.y2]
            return detections

        prev = self._smooth
        self._smooth = [
            alpha * det.x1 + (1.0 - alpha) * prev[0],
            alpha * det.y1 + (1.0 - alpha) * prev[1],
            alpha * det.x2 + (1.0 - alpha) * prev[2],
            alpha * det.y2 + (1.0 - alpha) * prev[3],
        ]

        smooth = Detection(
            class_id=det.class_id,
            x1=self._smooth[0],
            y1=self._smooth[1],
            x2=self._smooth[2],
            y2=self._smooth[3],
            score=det.score,
        )
        return [smooth] + detections[1:]

    #----------------------------------------------------------- debug image
    def _draw_debug(self, frame, detections):
        canvas = frame.copy()
        height, width = canvas.shape[:2]

        #Camera center reference
        cv2.line(
            canvas, (width // 2, 0), (width // 2, height),
            (255, 255, 255), 1
        )

        for det in detections:
            x1, y1 = int(round(det.x1)), int(round(det.y1))
            x2, y2 = int(round(det.x2)), int(round(det.y2))
            cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)

            cx, cy = int(round(det.center_x)), int(round(det.center_y))
            cv2.circle(canvas, (cx, cy), 4, (0, 0, 255), -1)
            cv2.line(canvas, (width // 2, cy), (cx, cy), (0, 255, 255), 1)

            error_x = det.center_x - width / 2.0
            label = (
                f'{det.class_id} err={error_x:+.0f}px '
                f'{det.width:.0f}x{det.height:.0f}px'
            )
            cv2.putText(
                canvas, label, (x1, max(y1 - 8, 14)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA
            )

        status = (
            f'{self.mode} | {self.detector_name} | {self._fps:.1f} fps | '
            f'{len(detections)} det'
        )
        cv2.putText(
            canvas, status, (10, height - 12),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA
        )

        return canvas

    #-------------------------------------------------------------- helpers
    def _update_fps(self):
        now = time.monotonic()
        if self._last_frame_time is not None:
            dt = now - self._last_frame_time
            if dt > 0.0:
                instant = 1.0 / dt
                self._fps = instant if self._fps == 0.0 else (
                    0.9 * self._fps + 0.1 * instant
                )
        self._last_frame_time = now


def main(args=None):
    rclpy.init(args=args)
    node = SauvcCamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
