"""
Binary-mask image processing and spatial geometry.

Everything here is computed from the binary segmentation mask itself (never from a VLM box):
  - clean_mask:        morphological open (remove speckle) + close (fill pinholes)
  - select_component:  connected-component selection (best blob near a predicted position)
  - mask_geometry:     centroid, area, tight bbox, oriented bbox, principal-axis angle

Angle convention: image coordinates (x right, y DOWN). `orientation_deg` is the angle of the
mask's principal (major) axis from +x towards +y, in (-90, 90]. Computed from second-order
central moments: theta = 0.5 * atan2(2*mu11, mu20 - mu02).
"""
from __future__ import annotations

import math
from typing import Optional

import cv2
import numpy as np

_K3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
_K5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def clean_mask(mask: np.ndarray, open_k: np.ndarray = _K3, close_k: np.ndarray = _K5) -> np.ndarray:
    """Morphological denoising of a uint8 {0,255} mask: open removes specks, close fills holes."""
    m = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_k)
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, close_k)


def select_component(
    mask: np.ndarray,
    predicted_xy: Optional[tuple[float, float]] = None,
    ref_area: Optional[float] = None,
    max_jump_px: Optional[float] = None,
    area_ratio: tuple[float, float] = (0.33, 3.0),
    min_area: int = 30,
    conf_map: Optional[np.ndarray] = None,
) -> Optional[np.ndarray]:
    """
    Pick the best connected component.
      - Rejects components smaller than `min_area` (noise).
      - If `ref_area` is given, rejects components whose area ratio leaves `area_ratio` (spikes).
      - If `predicted_xy` and `max_jump_px` are given, rejects components farther than
        `max_jump_px` (impossible teleports), and prefers the closest one; otherwise the largest.
    If `conf_map` (uint8 per-pixel colour confidence, e.g. back-projection) is given, candidates
    are ranked by  colour confidence + size similarity to `ref_area` - normalized distance,
    so a nearby object of a slightly different colour loses to the true target.
    Returns a uint8 {0,255} mask of the chosen component, or None if nothing is acceptable.
    """
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    best, best_score = None, -math.inf
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < min_area:
            continue
        if ref_area and not (area_ratio[0] <= area / ref_area <= area_ratio[1]):
            continue
        cx, cy = cents[i]
        if conf_map is not None:
            x, y, w, h = stats[i, :4]
            sub = labels[y:y + h, x:x + w] == i
            colour_conf = float(conf_map[y:y + h, x:x + w][sub].mean()) / 255.0
            size_sim = 1.0 - min(1.0, abs(math.log(area / ref_area))) if ref_area else 0.5
            dist = 0.0
            if predicted_xy is not None:
                d = math.hypot(cx - predicted_xy[0], cy - predicted_xy[1])
                if max_jump_px is not None and d > max_jump_px:
                    continue
                dist = d / (max_jump_px or math.hypot(*mask.shape[:2]))
            score = 1.0 * colour_conf + 0.5 * size_sim - 1.0 * dist
        elif predicted_xy is not None:
            d = math.hypot(cx - predicted_xy[0], cy - predicted_xy[1])
            if max_jump_px is not None and d > max_jump_px:
                continue
            score = -d + 1e-3 * area
        else:
            score = float(area)
        if score > best_score:
            best, best_score = i, score
    if best is None:
        return None
    return np.where(labels == best, 255, 0).astype(np.uint8)


def mask_geometry(mask: np.ndarray) -> Optional[dict]:
    """Spatial metrics of a binary mask. Returns None for an empty mask."""
    m = cv2.moments(mask, binaryImage=True)
    area = m["m00"]
    if area <= 0:
        return None
    cx, cy = m["m10"] / area, m["m01"] / area
    mu20, mu02, mu11 = m["mu20"] / area, m["mu02"] / area, m["mu11"] / area
    theta = 0.5 * math.atan2(2.0 * mu11, mu20 - mu02)  # principal axis, image coords
    deg = math.degrees(theta)
    if deg <= -90.0:
        deg += 180.0
    # elongation: ratio of principal-axis variances (1 = isotropic -> angle is ill-defined)
    common = math.sqrt(((mu20 - mu02) / 2.0) ** 2 + mu11 ** 2)
    lam1, lam2 = (mu20 + mu02) / 2.0 + common, (mu20 + mu02) / 2.0 - common
    elongation = math.sqrt(lam1 / lam2) if lam2 > 1e-9 else float("inf")

    x, y, w, h = cv2.boundingRect(mask)
    pts = cv2.findNonZero(mask)
    (rcx, rcy), (rw, rh), rang = cv2.minAreaRect(pts)
    h_img, w_img = mask.shape[:2]
    return {
        "centroid_px": [round(cx, 2), round(cy, 2)],
        "centroid_norm": [round(cx / w_img, 5), round(cy / h_img, 5)],
        "bbox": [int(x), int(y), int(w), int(h)],
        "obb": {"center": [round(rcx, 2), round(rcy, 2)], "size": [round(rw, 2), round(rh, 2)], "angle_deg": round(rang, 2)},
        "orientation_deg": round(deg, 2),
        "elongation": round(elongation, 3) if math.isfinite(elongation) else None,
        "area_px": int(round(area)),
        "area_pct": round(100.0 * area / (w_img * h_img), 4),
    }
