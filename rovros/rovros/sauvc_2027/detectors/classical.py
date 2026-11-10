"""Classical gate detector: HSV colour threshold + column runs.

No machine learning. The SAUVC gate is the only orange object in the pool
(posts #FF910F, top bar white), so a mask of the post colour is enough to
find it. The top bar is not needed: the posts span the full gate height, so
the union of the leftmost and rightmost post is the gate bounding box.

Why column runs instead of connected components:
at 10 m a post is only 1-3 px wide, which makes cv2.findContours fragile.
Projecting the mask onto the x axis and grouping columns gives the same
result with a single pass, and it tolerates 1 px gaps from compression noise.

Only one class exists for now ("gate"). The interface already returns a list
so a multi-class backend can replace it later without touching the node.
"""

import cv2
import numpy as np

from .base import Detection, Detector


class ClassicalGateDetector(Detector):

    name = 'classical'

    def __init__(
        self,
        hsv_min=(8, 120, 120),
        hsv_max=(25, 255, 255),
        min_post_height_px=12,
        max_gap_px=2,
        class_id='gate',
    ):
        self.hsv_min = np.array(hsv_min, dtype=np.uint8)
        self.hsv_max = np.array(hsv_max, dtype=np.uint8)
        self.min_post_height_px = int(min_post_height_px)
        self.max_gap_px = int(max_gap_px)
        self.class_id = class_id

        #Fill 1 px holes; keeps the thin posts intact
        self._kernel = np.ones((3, 3), dtype=np.uint8)

    def detect(self, frame):
        if frame is None or frame.size == 0:
            return []

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_min, self.hsv_max)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel)

        posts = self._column_runs(mask)
        if not posts:
            return []

        #Posts are vertical bars: leftmost + rightmost bound the whole gate
        posts.sort(key=lambda post: post[0])
        left, right = posts[0], posts[-1]

        return [Detection(
            class_id=self.class_id,
            x1=float(left[0]),
            y1=float(min(left[1], right[1])),
            x2=float(right[2]),
            y2=float(max(left[3], right[3])),
            score=1.0,
        )]

    def _column_runs(self, mask):
        """Return candidate posts as (x1, y1, x2, y2) pixel-edge boxes."""
        active_columns = np.count_nonzero(mask, axis=0) > 0
        columns = np.flatnonzero(active_columns)
        if columns.size == 0:
            return []

        #Split where the gap between two active columns exceeds max_gap_px
        splits = np.flatnonzero(np.diff(columns) > self.max_gap_px + 1)
        groups = np.split(columns, splits + 1)

        posts = []
        for group in groups:
            x1 = int(group[0])
            x2 = int(group[-1])
            rows = np.flatnonzero(
                np.count_nonzero(mask[:, x1:x2 + 1], axis=1) > 0
            )
            if rows.size == 0:
                continue

            y1 = int(rows[0])
            y2 = int(rows[-1])
            if (y2 - y1 + 1) < self.min_post_height_px:
                continue

            posts.append((x1, y1, x2 + 1, y2 + 1))

        return posts
