"""
Mask image processing: morphological cleaning, connected-component selection and
spatial geometry computed ONLY from the binary mask (never copied from a VLM box).
"""

from __future__ import annotations

import math
from typing import Dict, Optional, Sequence, Tuple

import cv2
import numpy as np


def clean_mask(mask: np.ndarray, kernel_px: int = 3) -> np.ndarray:
    """Morphological open (remove speckle) then close (fill pin-holes) on a uint8 0/255 mask."""
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * kernel_px + 1, 2 * kernel_px + 1))
    m = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return m


def select_component(mask: np.ndarray, prior_xy: Optional[Sequence[float]] = None,
                     prior_area: Optional[float] = None, min_area: int = 30
                     ) -> Tuple[np.ndarray, Optional[Dict]]:
    """Keep the single best connected component.

    Score favours large components near the predicted position with an area similar
    to the previous one. Returns (mask_with_one_component, info) or (empty, None).
    """
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best, best_score = -1, -math.inf
    diag = math.hypot(*mask.shape[:2])
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < min_area:
            continue
        score = math.log(area)
        if prior_xy is not None:
            d = math.hypot(cents[i][0] - prior_xy[0], cents[i][1] - prior_xy[1])
            score -= 4.0 * d / diag
        if prior_area:
            score -= 0.8 * abs(math.log(area / prior_area))
        if score > best_score:
            best, best_score = i, score
    if best < 0:
        return np.zeros_like(mask), None
    out = np.where(labels == best, 255, 0).astype(np.uint8)
    return out, {"area": int(stats[best, cv2.CC_STAT_AREA]),
                 "centroid": (float(cents[best][0]), float(cents[best][1])),
                 "score": float(best_score)}


def mask_geometry(mask: np.ndarray) -> Optional[Dict]:
    """Exact geometry from a binary mask via image moments.

    - centroid = (m10/m00, m01/m00)
    - orientation = 0.5 * atan2(2*mu11, mu20 - mu02)  (principal axis, image coords,
      y down; reported in degrees in (-90, 90], positive = clockwise on screen)
    - tight axis-aligned bbox from the mask pixels, oriented box from minAreaRect
    """
    h, w = mask.shape[:2]
    m = cv2.moments(mask, binaryImage=True)
    area = m["m00"]
    if area <= 0:
        return None
    cx, cy = m["m10"] / area, m["m01"] / area
    mu20, mu02, mu11 = m["mu20"] / area, m["mu02"] / area, m["mu11"] / area
    theta = 0.5 * math.atan2(2 * mu11, mu20 - mu02)
    # eigenvalues of the covariance -> elongation (1 = round, orientation ill-defined)
    common = math.sqrt(((mu20 - mu02) / 2) ** 2 + mu11 ** 2)
    l1, l2 = (mu20 + mu02) / 2 + common, (mu20 + mu02) / 2 - common
    elongation = math.sqrt(l1 / l2) if l2 > 1e-9 else float("inf")
    pts = cv2.findNonZero(mask)
    x, y, bw, bh = cv2.boundingRect(pts)
    (rx, ry), (rw, rh), rang = cv2.minAreaRect(pts)
    return {
        "centroid_px": [round(cx, 2), round(cy, 2)],
        "centroid_norm": [round(cx / w, 5), round(cy / h, 5)],
        "bbox": [int(x), int(y), int(bw), int(bh)],
        "obb": {"center": [round(rx, 2), round(ry, 2)], "size": [round(rw, 2), round(rh, 2)],
                "angle_deg": round(rang, 2)},
        "orientation_deg": round(math.degrees(theta), 2),
        "elongation": round(elongation, 3) if math.isfinite(elongation) else None,
        "area_px": int(round(area)),
        "area_pct": round(100.0 * area / (w * h), 4),
    }
