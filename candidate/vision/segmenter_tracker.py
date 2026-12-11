"""
High-FPS local segmentation, morphological cleaning, and spatial geometry tracker.
Exposes `process_frame(frame, timestamp_ms, description) -> dict`.
"""

from __future__ import annotations

import math
import time
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np

from grounder import GroundingResult, VisionGrounder


def extract_mask_geometry(mask: np.ndarray) -> Dict[str, Any]:
    """Compute centroid, tight bbox, orientation angle, and area directly from a binary mask."""
    h, w = mask.shape[:2]
    total_px = h * w
    area_px = int(cv2.countNonZero(mask))
    if area_px == 0:
        return {
            "area_px": 0,
            "area_pct": 0.0,
            "centroid_px": None,
            "centroid_norm": None,
            "bbox": None,
            "orientation_deg": None,
        }

    moments = cv2.moments(mask, binaryImage=True)
    m00 = moments["m00"]
    cx = float(moments["m10"] / m00) if m00 > 0 else 0.0
    cy = float(moments["m01"] / m00) if m00 > 0 else 0.0

    # Principal-axis angle from central moments
    mu20 = moments["mu20"]
    mu02 = moments["mu02"]
    mu11 = moments["mu11"]
    angle_rad = 0.5 * math.atan2(2.0 * mu11, mu20 - mu02)
    orientation_deg = math.degrees(angle_rad)

    x, y, bw, bh = cv2.boundingRect(mask)
    return {
        "area_px": area_px,
        "area_pct": round((area_px / total_px) * 100.0, 4),
        "centroid_px": [round(cx, 2), round(cy, 2)],
        "centroid_norm": [round(cx / w, 5), round(cy / h, 5)],
        "bbox": [int(x), int(y), int(bw), int(bh)],
        "orientation_deg": round(orientation_deg, 2),
    }


def clean_binary_mask(
    raw_mask: np.ndarray,
    prev_centroid: Optional[Tuple[float, float]] = None,
    min_area_px: int = 80,
) -> np.ndarray:
    """Apply morphological open/close and select the best connected component."""
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    opened = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, kernel)
    closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, kernel)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(closed, connectivity=8)
    best_label = -1
    best_score = -1e18

    for idx in range(1, num_labels):
        area = int(stats[idx, cv2.CC_STAT_AREA])
        if area < min_area_px:
            continue
        cx, cy = float(centroids[idx][0]), float(centroids[idx][1])
        if prev_centroid is not None:
            dist = math.hypot(cx - prev_centroid[0], cy - prev_centroid[1])
            score = area - 8.0 * dist
        else:
            score = float(area)
        if score > best_score:
            best_score = score
            best_label = idx

    out = np.zeros_like(raw_mask)
    if best_label > 0:
        out[labels == best_label] = 255
    return out


class SegmenterTracker:
    """Combines async VLM grounding with fast local HSV backprojection & mask geometry."""

    def __init__(
        self,
        grounder: Optional[VisionGrounder] = None,
        keyframe_interval_ms: float = 2000.0,
        min_area_px: int = 80,
    ) -> None:
        self.grounder = grounder or VisionGrounder()
        self.keyframe_interval_ms = keyframe_interval_ms
        self.min_area_px = min_area_px

        self._frame_idx = 0
        self._last_vlm_request_ms = -1e9
        self._last_vlm_sync_ms: Optional[float] = None
        self._target_hist: Optional[np.ndarray] = None
        self._prev_centroid: Optional[Tuple[float, float]] = None
        self._prev_timestamp_ms: Optional[float] = None
        self._lost_streak = 0
        self._last_mask: Optional[np.ndarray] = None

    def _update_appearance_from_grounding(
        self, frame: np.ndarray, res: GroundingResult
    ) -> bool:
        self._last_vlm_sync_ms = res.timestamp_ms
        if res.bbox_norm is None:
            return False
        h, w = frame.shape[:2]
        x1 = max(0, min(w - 1, int(res.bbox_norm[0] * w)))
        y1 = max(0, min(h - 1, int(res.bbox_norm[1] * h)))
        x2 = max(x1 + 1, min(w, int(res.bbox_norm[2] * w)))
        y2 = max(y1 + 1, min(h, int(res.bbox_norm[3] * h)))

        roi = frame[y1:y2, x1:x2]
        hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        hist = cv2.calcHist([hsv_roi], [0, 1], None, [16, 16], [0, 180, 0, 256])
        cv2.normalize(hist, hist, 0, 255, cv2.NORM_MINMAX)
        self._target_hist = hist
        self._prev_centroid = ((x1 + x2) / 2.0, (y1 + y2) / 2.0)
        self._lost_streak = 0
        return True

    def process_frame(
        self, frame: np.ndarray, timestamp_ms: float, description: str
    ) -> Dict[str, Any]:
        t0 = time.perf_counter()
        h, w = frame.shape[:2]

        # 1. Poll completed async VLM grounding
        vlm_res = self.grounder.poll_result()
        if vlm_res is not None:
            self._update_appearance_from_grounding(frame, vlm_res)

        # 2. Trigger async VLM grounding on startup, periodic keyframes, or lost track
        need_vlm = (
            self._target_hist is None
            or (timestamp_ms - self._last_vlm_request_ms >= self.keyframe_interval_ms)
            or self._lost_streak >= 3
        )
        if need_vlm and not self.grounder.is_in_flight:
            self.grounder.request_grounding(frame, timestamp_ms, description)
            self._last_vlm_request_ms = timestamp_ms

        # 3. Fast local segmentation
        mask = np.zeros((h, w), dtype=np.uint8)
        if self._target_hist is not None:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            backproj = cv2.calcBackProject([hsv], [0, 1], self._target_hist, [0, 180, 0, 256], 1)
            _, raw_mask = cv2.threshold(backproj, 40, 255, cv2.THRESH_BINARY)
            mask = clean_binary_mask(raw_mask, self._prev_centroid, self.min_area_px)

        geom = extract_mask_geometry(mask)

        # 4. Temporal teleport rejection
        max_jump_px = 0.30 * math.hypot(w, h)
        if geom["centroid_px"] is not None and self._prev_centroid is not None:
            dist = math.hypot(
                geom["centroid_px"][0] - self._prev_centroid[0],
                geom["centroid_px"][1] - self._prev_centroid[1],
            )
            if dist > max_jump_px and vlm_res is None:
                mask[:] = 0
                geom = extract_mask_geometry(mask)

        # 5. Status & velocity
        if geom["area_px"] > 0:
            status = "TRACKING"
            self._lost_streak = 0
            cx, cy = geom["centroid_px"]
            if self._prev_centroid is not None and self._prev_timestamp_ms is not None:
                dt_s = max(1e-3, (timestamp_ms - self._prev_timestamp_ms) / 1000.0)
                vx = (cx - self._prev_centroid[0]) / dt_s
                vy = (cy - self._prev_centroid[1]) / dt_s
                velocity = [round(vx, 2), round(vy, 2)]
            else:
                velocity = [0.0, 0.0]
            self._prev_centroid = (cx, cy)
        else:
            self._lost_streak += 1
            velocity = [0.0, 0.0]
            status = "REACQUIRING" if self.grounder.is_in_flight else "LOST"
            self._prev_centroid = None

        self._prev_timestamp_ms = timestamp_ms
        self._last_mask = mask

        elapsed_s = max(1e-6, time.perf_counter() - t0)
        fps_instant = round(1.0 / elapsed_s, 2)
        vlm_sync_age_ms = (
            round(timestamp_ms - self._last_vlm_sync_ms, 2)
            if self._last_vlm_sync_ms is not None
            else None
        )

        record = {
            "frame_idx": self._frame_idx,
            "timestamp_ms": round(timestamp_ms, 2),
            "status": status,
            "centroid_px": geom["centroid_px"],
            "centroid_norm": geom["centroid_norm"],
            "bbox": geom["bbox"],
            "orientation_deg": geom["orientation_deg"],
            "area_px": geom["area_px"],
            "area_pct": geom["area_pct"],
            "velocity_px_s": velocity,
            "fps_instant": fps_instant,
            "vlm_sync_age_ms": vlm_sync_age_ms,
        }
        self._frame_idx += 1
        return record

    def draw_overlay(self, frame: np.ndarray, record: Dict[str, Any]) -> np.ndarray:
        """Render semi-transparent mask, contour, centroid crosshair, orientation arrow, and HUD."""
        vis = frame.copy()
        mask = self._last_mask
        if mask is not None and record["area_px"] > 0:
            color_mask = np.zeros_like(vis)
            color_mask[:, :, 1] = mask  # green overlay
            vis = cv2.addWeighted(vis, 1.0, color_mask, 0.35, 0)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(vis, contours, -1, (0, 255, 0), 2)

            if record["bbox"] is not None:
                x, y, bw, bh = record["bbox"]
                cv2.rectangle(vis, (x, y), (x + bw, y + bh), (255, 200, 0), 2)

            if record["centroid_px"] is not None:
                cx, cy = int(record["centroid_px"][0]), int(record["centroid_px"][1])
                cv2.drawMarker(vis, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
                if record["orientation_deg"] is not None:
                    rad = math.radians(record["orientation_deg"])
                    ex = int(cx + 40 * math.cos(rad))
                    ey = int(cy + 40 * math.sin(rad))
                    cv2.arrowedLine(vis, (cx, cy), (ex, ey), (0, 255, 255), 2, tipLength=0.25)

        badge_color = (0, 200, 0) if record["status"] == "TRACKING" else (0, 165, 255)
        if record["status"] == "LOST":
            badge_color = (0, 0, 255)
        cv2.putText(
            vis,
            f"{record['status']} | {record['fps_instant']:.1f} FPS",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            badge_color,
            2,
        )
        return vis
