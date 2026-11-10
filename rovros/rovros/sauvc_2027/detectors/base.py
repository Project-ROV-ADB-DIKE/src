"""Detector interface shared by every SAUVC detection backend.

Pure Python/OpenCV, no ROS imports: a detector can be exercised on saved
frames without starting ROS (useful for threshold tuning).

A backend only has to return a list of Detection; the camera node takes care
of smoothing, the ROS message and the debug image. That keeps the mission
algorithm independent of how the box was produced.
"""

from dataclasses import dataclass


@dataclass
class Detection:
    """One detected object, in pixel coordinates (origin top-left)."""

    class_id: str
    x1: float
    y1: float
    x2: float
    y2: float
    score: float = 1.0

    @property
    def center_x(self) -> float:
        return (self.x1 + self.x2) / 2.0

    @property
    def center_y(self) -> float:
        return (self.y1 + self.y2) / 2.0

    @property
    def width(self) -> float:
        return self.x2 - self.x1

    @property
    def height(self) -> float:
        return self.y2 - self.y1


class Detector:
    """Base class: image (BGR numpy array) -> list[Detection]."""

    #Filled by each backend, copied into ROVCamera.detector
    name = 'base'

    def detect(self, frame):
        raise NotImplementedError
