"""Detection backends for the SAUVC camera node.

classical.py  HSV colour + contour, no ML (used while the models do not exist)
yolo.py       Ultralytics .pt wrapper (added in phase 2)
"""

from .base import Detection, Detector
from .classical import ClassicalGateDetector

__all__ = ['Detection', 'Detector', 'ClassicalGateDetector']
