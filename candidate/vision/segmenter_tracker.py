"""
High-FPS Local Segmentation, Mask Cleaning, Spatial Geometry & Tracking (Level 3).

Combines asynchronous VLM/LLM grounding with a fast CPU-only OpenCV/NumPy
segmentation & tracking loop (>= 15 FPS on CPU).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np

from grounder import AsyncVisionGrounder, GroundingResult


@dataclass
class MaskGeometry:
    area_px: int
    area_pct: float
    centroid_px: tuple[float, float]
    centroid_norm: tuple[float, float]
    bbox: tuple[int, int, int, int]
    orientation_deg: float
    oriented_box: list[list[float]]


def clean_binary_mask(raw_mask: np.ndarray, kernel_size: int = 5) -> np.ndarray:
    """Apply morphological open + close to denoise a binary mask (uint8 0/255)."""
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
    opened = cv2.morphologyEx(raw_mask, cv2.MORPH_OPEN, k)
    closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, k)
    return closed


def select_best_component(
    mask: np.ndarray,
    expected_center: Optional[tuple[float, float]] = None,
    expected_area: Optional[float] = None,
    min_area: int = 36,
    max_area: Optional[int] = None,
) -> np.ndarray:
    """Select the single best connected component from a cleaned binary mask."""
    h, w = mask.shape[:2]
    if max_area is None:
        max_area = int(0.65 * h * w)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    best_idx = -1
    best_score = -1.0
    diag = math.hypot(w, h)

    for idx in range(1, num_labels):
        area = int(stats[idx, cv2.CC_STAT_AREA])
        if area < min_area or area > max_area:
            continue

        score = float(area)
        if expected_area is not None and expected_area > 0:
            ratio = min(area, expected_area) / max(area, expected_area)
            score *= (0.25 + 0.75 * ratio)

        if expected_center is not None:
            cx, cy = float(centroids[idx][0]), float(centroids[idx][1])
            dist_norm = math.hypot(cx - expected_center[0], cy - expected_center[1]) / max(diag, 1.0)
            score *= math.exp(-3.5 * dist_norm)

        if score > best_score:
            best_score = score
            best_idx = idx

    out = np.zeros_like(mask, dtype=np.uint8)
    if best_idx != -1:
        out[labels == best_idx] = 255
    return out


def extract_mask_geometry(mask: np.ndarray) -> Optional[MaskGeometry]:
    """
    Compute exact centroid, tight bbox, area, and principal-axis orientation angle
    directly from the binary segmentation mask using image moments.
    """
    h, w = mask.shape[:2]
    m = cv2.moments(mask, binaryImage=True)
    area_px = int(round(m["m00"]))
    if area_px <= 0:
        return None

    cx = float(m["m10"] / m["m00"])
    cy = float(m["m01"] / m["m00"])
    cx_norm = cx / float(w)
    cy_norm = cy / float(h)

    x, y, bw, bh = cv2.boundingRect(mask)

    # Principal axis angle from second-order central moments
    mu20 = float(m["mu20"])
    mu02 = float(m["mu02"])
    mu11 = float(m["mu11"])
    if abs(mu20 - mu02) < 1e-9 and abs(mu11) < 1e-9:
        orientation_deg = 0.0
    else:
        theta_rad = 0.5 * math.atan2(2.0 * mu11, mu20 - mu02)
        orientation_deg = math.degrees(theta_rad)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    oriented_box: list[list[float]] = []
    if contours:
        largest = max(contours, key=cv2.contourArea)
        rect = cv2.minAreaRect(largest)
        box_pts = cv2.boxPoints(rect)
        oriented_box = [[float(pt[0]), float(pt[1])] for pt in box_pts]

    return MaskGeometry(
        area_px=area_px,
        area_pct=(100.0 * area_px) / float(h * w),
        centroid_px=(cx, cy),
        centroid_norm=(cx_norm, cy_norm),
        bbox=(int(x), int(y), int(bw), int(bh)),
        orientation_deg=float(orientation_deg),
        oriented_box=oriented_box,
    )


@dataclass
class AppearanceModel:
    hsv_hist: np.ndarray
    lab_mean: np.ndarray
    lab_std: np.ndarray
    low_sat_mode: bool
    expected_area: float


class SegmenterTracker:
    """
    High-FPS local segmentation & tracking engine driven by asynchronous
    plain-English grounding.
    """

    def __init__(
        self,
        grounder: Optional[AsyncVisionGrounder] = None,
        keyframe_interval: int = 45,
        reacquire_frames: int = 4,
        max_jump_ratio: float = 0.30,
    ) -> None:
        self.grounder = grounder or AsyncVisionGrounder()
        self.keyframe_interval = keyframe_interval
        self.reacquire_frames = reacquire_frames
        self.max_jump_ratio = max_jump_ratio

        self.model: Optional[AppearanceModel] = None
        self.status: str = "REACQUIRING"
        self.last_centroid: Optional[tuple[float, float]] = None
        self.last_bbox: Optional[tuple[int, int, int, int]] = None
        self.velocity_px_s: tuple[float, float] = (0.0, 0.0)
        self.last_timestamp_ms: Optional[float] = None
        self.last_vlm_sync_ms: Optional[float] = None
        self.miss_count: int = 0
        self.frame_count: int = 0

    def _build_model_from_bbox(
        self, frame: np.ndarray, bbox_norm: tuple[float, float, float, float]
    ) -> tuple[Optional[AppearanceModel], Optional[np.ndarray]]:
        h, w = frame.shape[:2]
        x1 = max(0, min(w - 2, int(round(bbox_norm[0] * w))))
        y1 = max(0, min(h - 2, int(round(bbox_norm[1] * h))))
        x2 = max(x1 + 2, min(w, int(round(bbox_norm[2] * w))))
        y2 = max(y1 + 2, min(h, int(round(bbox_norm[3] * h))))

        patch = frame[y1:y2, x1:x2]
        if patch.size == 0:
            return None, None

        ph, pw = patch.shape[:2]
        # Sample inner 65% of grounded bbox to avoid background border contamination
        ix1, iy1 = int(pw * 0.175), int(ph * 0.175)
        ix2, iy2 = max(ix1 + 1, int(pw * 0.825)), max(iy1 + 1, int(ph * 0.825))
        core = patch[iy1:iy2, ix1:ix2]

        core_hsv = cv2.cvtColor(core, cv2.COLOR_BGR2HSV)
        core_lab = cv2.cvtColor(core, cv2.COLOR_BGR2LAB).astype(np.float32)

        mean_sat = float(np.mean(core_hsv[:, :, 1]))
        low_sat_mode = mean_sat < 45.0

        hsv_hist = cv2.calcHist([core_hsv], [0, 1], None, [24, 16], [0, 180, 0, 256])
        cv2.normalize(hsv_hist, hsv_hist, 0, 255, cv2.NORM_MINMAX)

        lab_mean = np.mean(core_lab.reshape(-1, 3), axis=0)
        lab_std = np.maximum(np.std(core_lab.reshape(-1, 3), axis=0), np.array([14.0, 10.0, 10.0], dtype=np.float32))

        model = AppearanceModel(
            hsv_hist=hsv_hist,
            lab_mean=lab_mean,
            lab_std=lab_std,
            low_sat_mode=low_sat_mode,
            expected_area=float(max(36, int(0.65 * pw * ph))),
        )

        # Immediately segment inside expanded bbox to get exact initial mask
        pad_x = max(12, int(0.25 * pw))
        pad_y = max(12, int(0.25 * ph))
        rx1, ry1 = max(0, x1 - pad_x), max(0, y1 - pad_y)
        rx2, ry2 = min(w, x2 + pad_x), min(h, y2 + pad_y)
        init_mask = self._segment_roi(frame, model, (rx1, ry1, rx2, ry2), ((x1 + x2) * 0.5, (y1 + y2) * 0.5))
        geom = extract_mask_geometry(init_mask)
        if geom is not None:
            model.expected_area = float(geom.area_px)
        return model, init_mask

    def _segment_roi(
        self,
        frame: np.ndarray,
        model: AppearanceModel,
        roi: tuple[int, int, int, int],
        expected_center: tuple[float, float],
    ) -> np.ndarray:
        h, w = frame.shape[:2]
        rx1, ry1, rx2, ry2 = roi
        roi_bgr = frame[ry1:ry2, rx1:rx2]
        if roi_bgr.size == 0:
            return np.zeros((h, w), dtype=np.uint8)

        roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        diff = np.abs(roi_lab - model.lab_mean) / (2.6 * model.lab_std + 1e-5)
        dist_sq = np.sum(diff * diff, axis=2)
        lab_mask = (dist_sq <= 1.25).astype(np.uint8) * 255

        if model.low_sat_mode:
            raw_roi_mask = lab_mask
        else:
            roi_hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
            bp = cv2.calcBackProject([roi_hsv], [0, 1], model.hsv_hist, [0, 180, 0, 256], 1)
            _, bp_mask = cv2.threshold(bp, 35, 255, cv2.THRESH_BINARY)
            raw_roi_mask = cv2.bitwise_and(lab_mask, bp_mask)

        cleaned_roi = clean_binary_mask(raw_roi_mask, kernel_size=5)
        full_mask = np.zeros((h, w), dtype=np.uint8)
        full_mask[ry1:ry2, rx1:rx2] = cleaned_roi

        min_area = max(36, int(0.18 * model.expected_area))
        max_area = min(int(0.65 * h * w), int(4.5 * max(model.expected_area, 100.0)))
        return select_best_component(
            full_mask,
            expected_center=expected_center,
            expected_area=model.expected_area,
            min_area=min_area,
            max_area=max_area,
        )

    def _apply_grounding(self, frame: np.ndarray, res: GroundingResult) -> Optional[np.ndarray]:
        self.last_vlm_sync_ms = res.timestamp_ms
        if not res.found:
            if self.miss_count >= self.reacquire_frames or self.model is None:
                self.status = "LOST"
            return None

        model, mask = self._build_model_from_bbox(frame, res.bbox_norm)
        if model is None or mask is None:
            return None
        geom = extract_mask_geometry(mask)
        if geom is None:
            return None

        self.model = model
        self.last_centroid = geom.centroid_px
        self.last_bbox = geom.bbox
        self.miss_count = 0
        self.status = "TRACKING"
        return mask

    def process_frame(
        self,
        frame: np.ndarray,
        timestamp_ms: float,
        description: str,
    ) -> tuple[dict, np.ndarray]:
        """
        Core per-frame API: returns (structured_record, binary_mask_uint8).
        Never blocks waiting on VLM/LLM API calls.
        """
        h, w = frame.shape[:2]
        frame_idx = self.frame_count
        self.frame_count += 1

        # 1. Poll completed async grounding without blocking
        polled = self.grounder.poll_result()
        grounded_mask: Optional[np.ndarray] = None
        if polled is not None:
            grounded_mask = self._apply_grounding(frame, polled)

        # 2. Request initial or periodic/re-acquisition grounding asynchronously
        if self.model is None or self.status != "TRACKING":
            self.grounder.request_grounding(frame, description, frame_idx, timestamp_ms)
        elif self.keyframe_interval > 0 and (frame_idx % self.keyframe_interval == 0):
            self.grounder.request_grounding(frame, description, frame_idx, timestamp_ms)

        # 3. Fast local mask propagation & spatial geometry extraction
        mask = np.zeros((h, w), dtype=np.uint8)
        geom: Optional[MaskGeometry] = None

        if grounded_mask is not None:
            mask = grounded_mask
            geom = extract_mask_geometry(mask)
        elif self.model is not None and self.last_centroid is not None and self.last_bbox is not None:
            dt_s = 0.0
            if self.last_timestamp_ms is not None and timestamp_ms > self.last_timestamp_ms:
                dt_s = min(0.25, (timestamp_ms - self.last_timestamp_ms) / 1000.0)

            pred_cx = max(0.0, min(float(w - 1), self.last_centroid[0] + self.velocity_px_s[0] * dt_s))
            pred_cy = max(0.0, min(float(h - 1), self.last_centroid[1] + self.velocity_px_s[1] * dt_s))

            _, _, bw, bh = self.last_bbox
            # Expand search window when reacquiring
            scale = 2.4 if self.status == "TRACKING" else 3.8
            half_w = max(70, int(0.5 * bw * scale))
            half_h = max(70, int(0.5 * bh * scale))
            rx1 = max(0, int(pred_cx) - half_w)
            ry1 = max(0, int(pred_cy) - half_h)
            rx2 = min(w, int(pred_cx) + half_w)
            ry2 = min(h, int(pred_cy) + half_h)

            candidate_mask = self._segment_roi(frame, self.model, (rx1, ry1, rx2, ry2), (pred_cx, pred_cy))
            candidate_geom = extract_mask_geometry(candidate_mask)

            if candidate_geom is not None:
                diag = math.hypot(w, h)
                jump_dist = math.hypot(
                    candidate_geom.centroid_px[0] - self.last_centroid[0],
                    candidate_geom.centroid_px[1] - self.last_centroid[1],
                )
                max_jump = self.max_jump_ratio * diag if self.status == "TRACKING" else diag
                if jump_dist <= max_jump:
                    mask = candidate_mask
                    geom = candidate_geom

        # 4. Update tracking state & temporal velocity
        if geom is not None:
            if self.last_centroid is not None and self.last_timestamp_ms is not None and timestamp_ms > self.last_timestamp_ms:
                dt_s = (timestamp_ms - self.last_timestamp_ms) / 1000.0
                vx = (geom.centroid_px[0] - self.last_centroid[0]) / dt_s
                vy = (geom.centroid_px[1] - self.last_centroid[1]) / dt_s
                # Exponential smoothing to damp single-frame jitter
                self.velocity_px_s = (0.6 * self.velocity_px_s[0] + 0.4 * vx, 0.6 * self.velocity_px_s[1] + 0.4 * vy)

            self.last_centroid = geom.centroid_px
            self.last_bbox = geom.bbox
            self.miss_count = 0
            self.status = "TRACKING"
        else:
            self.miss_count += 1
            self.velocity_px_s = (0.0, 0.0)
            self.status = "REACQUIRING" if self.miss_count <= self.reacquire_frames else "LOST"

        self.last_timestamp_ms = timestamp_ms
        vlm_age_ms = -1.0 if self.last_vlm_sync_ms is None else max(0.0, timestamp_ms - self.last_vlm_sync_ms)

        if geom is None:
            record = {
                "frame_idx": frame_idx,
                "timestamp_ms": round(float(timestamp_ms), 2),
                "status": self.status,
                "centroid_px": [0.0, 0.0],
                "centroid_norm": [0.0, 0.0],
                "bbox": [0, 0, 0, 0],
                "orientation_deg": 0.0,
                "area_px": 0,
                "area_pct": 0.0,
                "velocity_px_s": [0.0, 0.0],
                "vlm_sync_age_ms": round(vlm_age_ms, 2),
            }
        else:
            record = {
                "frame_idx": frame_idx,
                "timestamp_ms": round(float(timestamp_ms), 2),
                "status": self.status,
                "centroid_px": [round(geom.centroid_px[0], 2), round(geom.centroid_px[1], 2)],
                "centroid_norm": [round(geom.centroid_norm[0], 4), round(geom.centroid_norm[1], 4)],
                "bbox": list(geom.bbox),
                "orientation_deg": round(geom.orientation_deg, 2),
                "area_px": geom.area_px,
                "area_pct": round(geom.area_pct, 3),
                "velocity_px_s": [round(self.velocity_px_s[0], 2), round(self.velocity_px_s[1], 2)],
                "vlm_sync_age_ms": round(vlm_age_ms, 2),
            }

        return record, mask


def annotate_frame(
    frame: np.ndarray,
    mask: np.ndarray,
    record: dict,
    fps_instant: float,
    prompt: str,
) -> np.ndarray:
    """Render semi-transparent mask, contour, centroid crosshair, orientation arrow, and HUD."""
    vis = frame.copy()
    status = record["status"]

    status_color = (40, 210, 80) if status == "TRACKING" else ((0, 190, 255) if status == "REACQUIRING" else (40, 60, 240))

    if record["area_px"] > 0:
        overlay = vis.copy()
        overlay[mask > 0] = (0, 220, 140)
        vis = cv2.addWeighted(overlay, 0.35, vis, 0.65, 0)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vis, contours, -1, (0, 255, 180), 2)

        x, y, bw, bh = record["bbox"]
        cv2.rectangle(vis, (x, y), (x + bw, y + bh), (255, 210, 60), 2)

        cx, cy = int(round(record["centroid_px"][0])), int(round(record["centroid_px"][1]))
        cv2.drawMarker(vis, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)

        angle_rad = math.radians(record["orientation_deg"])
        arrow_len = max(28, int(0.45 * max(bw, bh)))
        ex = int(round(cx + arrow_len * math.cos(angle_rad)))
        ey = int(round(cy + arrow_len * math.sin(angle_rad)))
        cv2.arrowedLine(vis, (cx, cy), (ex, ey), (255, 80, 255), 2, tipLength=0.25)

    # HUD banner
    cv2.rectangle(vis, (0, 0), (vis.shape[1], 44), (15, 20, 28), -1)
    hud = (
        f"[{status}] FPS: {fps_instant:5.1f} | Area: {record['area_px']}px | "
        f"Angle: {record['orientation_deg']:.1f}deg | Prompt: {prompt[:38]}"
    )
    cv2.putText(vis, hud, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, status_color, 2, cv2.LINE_AA)
    return vis
