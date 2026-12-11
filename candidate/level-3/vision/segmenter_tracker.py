"""
Fast local segmentation + mask propagation (the high-FPS half of the system).

  init / refresh  (only when a grounding result arrives - rare):
      GrabCut seeded by the grounded box on the KEYFRAME that was sent to the grounder
      -> object mask -> colour model = ratio histogram  H_obj / H_background  (HSV)
  every frame  (cheap, ~1-3 ms at 640x480):
      HSV back-projection of the ratio histogram inside a motion-predicted search window
      -> threshold -> morphological open/close -> connected-component selection with
      teleport (max jump) and area-spike rejection -> binary mask -> geometry from the mask.

Status machine:
  LOST         no model, or object absent for > max_miss frames (area_px = 0, no mask output)
  REACQUIRING  candidate found after LOST / re-ground, not yet confirmed  OR  coasting through
               a short miss (occlusion) while still searching around the prediction
  TRACKING     >= confirm_frames consecutive accepted masks
"""
from __future__ import annotations

import math
from typing import Optional

import cv2
import numpy as np

from colors import lighting_params, preprocess, target_mask
from geometry import clean_mask, mask_geometry, select_component

TRACKING, REACQUIRING, LOST = "TRACKING", "REACQUIRING", "LOST"

_HIST_CH = [0, 1, 2]
_HIST_BINS = [18, 16, 8]
_HIST_RANGES = [0, 180, 0, 256, 0, 256]


# Per-channel lookup tables -> flat 3-D bin index (H*S*V). Used instead of cv2.calcBackProject,
# which returns all zeros for 3-channel histograms in OpenCV 5.1 (2-channel works; verified).
_LUT_H = ((np.arange(256) * _HIST_BINS[0] // 180).clip(0, _HIST_BINS[0] - 1) * _HIST_BINS[1] * _HIST_BINS[2]).astype(np.uint16)
_LUT_S = ((np.arange(256) * _HIST_BINS[1] // 256) * _HIST_BINS[2]).astype(np.uint16)
_LUT_V = (np.arange(256) * _HIST_BINS[2] // 256).astype(np.uint16)


def back_project(hsv: np.ndarray, hist: np.ndarray) -> np.ndarray:
    """uint8 back-projection of a 3-D HSV histogram (values 0-255) via LUT indexing."""
    idx = _LUT_H[hsv[..., 0]] + _LUT_S[hsv[..., 1]] + _LUT_V[hsv[..., 2]]
    return np.clip(hist, 0, 255).astype(np.uint8).ravel()[idx]


def _clip_box(x, y, w, h, W, H):
    x0, y0 = max(0, int(x)), max(0, int(y))
    x1, y1 = min(W, int(x + w)), min(H, int(y + h))
    return x0, y0, max(0, x1 - x0), max(0, y1 - y0)


_K_PRIOR = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def grabcut_mask(frame: np.ndarray, box: tuple[int, int, int, int], iters: int = 4, max_side: int = 200) -> np.ndarray:
    """GrabCut on a padded ROI around `box` (downscaled for speed). Returns full-frame uint8 {0,255}."""
    H, W = frame.shape[:2]
    x, y, w, h = box
    pad = int(0.35 * max(w, h)) + 8
    rx, ry, rw, rh = _clip_box(x - pad, y - pad, w + 2 * pad, h + 2 * pad, W, H)
    roi = frame[ry:ry + rh, rx:rx + rw]
    s = min(1.0, max_side / max(rw, rh))
    small = cv2.resize(roi, (max(1, int(rw * s)), max(1, int(rh * s)))) if s < 1 else roi
    rect = (max(1, int((x - rx) * s)), max(1, int((y - ry) * s)), max(2, int(w * s)), max(2, int(h * s)))
    rect = (rect[0], rect[1], min(rect[2], small.shape[1] - rect[0] - 1), min(rect[3], small.shape[0] - rect[1] - 1))
    gc = np.zeros(small.shape[:2], np.uint8)
    out = np.zeros((H, W), np.uint8)
    try:
        cv2.grabCut(small, gc, rect, np.zeros((1, 65), np.float64), np.zeros((1, 65), np.float64), iters, cv2.GC_INIT_WITH_RECT)
        fg = np.where((gc == cv2.GC_FGD) | (gc == cv2.GC_PR_FGD), 255, 0).astype(np.uint8)
    except cv2.error:
        fg = np.zeros(small.shape[:2], np.uint8)
    if s < 1:
        fg = cv2.resize(fg, (rw, rh), interpolation=cv2.INTER_NEAREST)
    out[ry:ry + rh, rx:rx + rw] = fg
    comp = select_component(clean_mask(out), predicted_xy=(x + w / 2, y + h / 2), min_area=20)
    if comp is None or cv2.countNonZero(comp) < 0.08 * w * h:
        # GrabCut collapsed (tiny/low-contrast object): fall back to the inscribed ellipse
        comp = np.zeros((H, W), np.uint8)
        cv2.ellipse(comp, (int(x + w / 2), int(y + h / 2)), (max(1, int(w * 0.4)), max(1, int(h * 0.4))), 0, 0, 360, 255, -1)
    return comp


class SegmenterTracker:
    def __init__(self, confirm_frames: int = 2, max_miss: int = 8, bp_threshold: int = 48,
                 window_scale: float = 1.6, area_ratio=(0.33, 3.0), min_conf: float = 70.0,
                 max_area_frac: float = 0.4) -> None:
        self.min_conf = min_conf               # mean back-projection (0-255) required inside the mask
        self.max_area_frac = max_area_frac     # a mask larger than this is background, not the object
        self.confirm_frames = confirm_frames
        self.max_miss = max_miss
        self.bp_threshold = bp_threshold
        self.window_scale = window_scale
        self.area_ratio = area_ratio
        self.reset()

    # ------------------------------------------------------------------ model
    def reset(self) -> None:
        self.hist: Optional[np.ndarray] = None
        self.status = LOST
        self.pos: Optional[tuple[float, float]] = None
        self.vel = (0.0, 0.0)          # px / frame
        self.size = (0.0, 0.0)         # last bbox w, h
        self.ref_area: Optional[float] = None
        self.hits = 0
        self.misses = 0
        self.absent_hint = False       # grounder said "not found"
        # colour prior from the prompt (e.g. "dark blue"): kept across reset() by set_colour_prior
        self.colour_labels = getattr(self, "colour_labels", None)

    def set_colour_prior(self, labels: Optional[list[str]]) -> None:
        """Named-colour labels from the prompt; pixels outside them get down-weighted (x0.4)."""
        self.colour_labels = list(labels) if labels else None

    @staticmethod
    def frame_gain(frame: np.ndarray) -> dict:
        """Frame-level lighting correction (white balance + brightness gain), from a 1/64 subsample."""
        return lighting_params(frame)

    @property
    def has_model(self) -> bool:
        return self.hist is not None

    def _ratio_hist(self, hsv: np.ndarray, mask: np.ndarray, box) -> np.ndarray:
        H, W = mask.shape
        x, y, w, h = box
        pad = int(0.75 * max(w, h)) + 10
        rx, ry, rw, rh = _clip_box(x - pad, y - pad, w + 2 * pad, h + 2 * pad, W, H)
        ring = np.zeros_like(mask)
        ring[ry:ry + rh, rx:rx + rw] = 255
        ring[mask > 0] = 0
        obj = cv2.calcHist([hsv], _HIST_CH, mask, _HIST_BINS, _HIST_RANGES)
        bg_local = cv2.calcHist([hsv], _HIST_CH, ring, _HIST_BINS, _HIST_RANGES)
        bg_global = cv2.calcHist([hsv], _HIST_CH, None, _HIST_BINS, _HIST_RANGES)
        obj /= max(obj.sum(), 1.0)
        bg = bg_local / max(bg_local.sum(), 1.0) + 0.5 * bg_global / max(bg_global.sum(), 1.0)
        ratio = obj / (obj + bg + 1e-6)         # P(object | colour) style, in [0,1)
        ratio[obj < 0.002] = 0                  # ignore colours barely present on the object
        return (ratio * 255.0).astype(np.float32)

    def init_from_box(self, keyframe: np.ndarray, box: tuple[int, int, int, int], current: np.ndarray) -> np.ndarray:
        """Build/refresh the colour model from GrabCut on the grounded keyframe."""
        mask = grabcut_mask(keyframe, box)
        hsv, _ = preprocess(keyframe, self.frame_gain(keyframe), clahe=0.0)   # lighting-normalized model
        new_hist = self._ratio_hist(hsv, mask, box)
        area = float(cv2.countNonZero(mask))
        x, y, w, h = box
        centre = (x + w / 2.0, y + h / 2.0)
        consistent = (self.status == TRACKING and self.pos is not None
                      and abs(self.pos[0] - centre[0]) < 0.75 * w + 40 and abs(self.pos[1] - centre[1]) < 0.75 * h + 40)
        self.absent_hint = False
        if consistent and self.hist is not None:
            self.hist = 0.7 * self.hist + 0.3 * new_hist     # gentle model refresh, keep the track
            return mask
        self.hist = new_hist
        self.ref_area = area
        self.size = (float(w), float(h))
        self.pos = centre
        self.vel = (0.0, 0.0)
        self.hits, self.misses = 0, 0
        self.status = REACQUIRING
        return mask

    def mark_absent(self) -> None:
        """Grounder reported the object is not visible: drop the track (no hallucinated mask)."""
        self.absent_hint = True
        self.status = LOST
        self.pos = None
        self.vel = (0.0, 0.0)
        self.hits = 0

    # ------------------------------------------------------------------ per frame
    def step(self, frame: np.ndarray) -> Optional[np.ndarray]:
        """Propagate the mask to `frame`. Returns full-frame uint8 mask or None (no mask this frame)."""
        H, W = frame.shape[:2]
        if self.hist is None:
            self.status = LOST
            return None

        if self.pos is not None:
            px, py = self.pos[0] + self.vel[0], self.pos[1] + self.vel[1]
            grow = 1.0 + 0.25 * self.misses
            half_w = self.window_scale * grow * max(self.size[0], 24) / 2 + abs(self.vel[0]) * 2 + 12
            half_h = self.window_scale * grow * max(self.size[1], 24) / 2 + abs(self.vel[1]) * 2 + 12
            wx, wy, ww, wh = _clip_box(px - half_w, py - half_h, 2 * half_w, 2 * half_h, W, H)
            predicted = (px - wx, py - wy)
            max_jump = 0.5 * math.hypot(*self.size) * grow + 3 * math.hypot(*self.vel) + 20
        else:  # LOST with a model: global search for re-entry (no jump limit, area check still on)
            wx, wy, ww, wh = 0, 0, W, H
            predicted, max_jump = None, None

        if ww < 4 or wh < 4:
            return self._miss()
        hsv, _ = preprocess(frame[wy:wy + wh, wx:wx + ww], self.frame_gain(frame), clahe=0.0)   # no CLAHE: window-local contrast would not match the keyframe model
        bp = back_project(hsv, self.hist)
        cm = None
        if self.colour_labels:
            # colour prior (near-hard gate): pixels without the prompt's colour family drop to 15 %,
            # i.e. below the threshold, so similar-hued background cannot join the mask
            cm = cv2.dilate(target_mask(hsv, self.colour_labels), _K_PRIOR)   # tolerate edges / highlights
            bp = np.where(cm > 0, bp, (bp.astype(np.uint16) * 3 // 20).astype(np.uint8))
        bp = cv2.GaussianBlur(bp, (5, 5), 0)
        _, raw = cv2.threshold(bp, self.bp_threshold, 255, cv2.THRESH_BINARY)
        # candidate choice: colour confidence (mean back-projection) + size similarity + proximity
        comp = select_component(clean_mask(raw), predicted, self.ref_area, max_jump, self.area_ratio,
                                min_area=max(30, int(0.15 * (self.ref_area or 0))), conf_map=bp)
        if comp is None:
            return self._miss()
        # confidence gates: weak colour match, mostly-off-colour mask, or background-sized blob -> miss
        on = comp > 0
        n_on = int(on.sum())
        if float(bp[on].mean()) < self.min_conf or n_on > self.max_area_frac * H * W \
                or (cm is not None and float((cm[on] > 0).mean()) < 0.6):
            return self._miss()

        full = np.zeros((H, W), np.uint8)
        full[wy:wy + wh, wx:wx + ww] = comp
        m = cv2.moments(comp, binaryImage=True)
        cx, cy = m["m10"] / m["m00"] + wx, m["m01"] / m["m00"] + wy
        if self.pos is not None:
            vx, vy = cx - self.pos[0], cy - self.pos[1]
            self.vel = (0.6 * vx + 0.4 * self.vel[0], 0.6 * vy + 0.4 * self.vel[1])
        self.pos = (cx, cy)
        _, _, bw, bh = cv2.boundingRect(comp)
        self.size = (float(bw), float(bh))
        area = m["m00"]
        self.ref_area = area if self.ref_area is None else 0.8 * self.ref_area + 0.2 * area
        self.hits += 1
        self.misses = 0
        if self.status != TRACKING:
            self.status = TRACKING if self.hits >= self.confirm_frames else REACQUIRING
        return full

    def _miss(self) -> None:
        self.hits = 0
        self.misses += 1
        if self.pos is None or self.misses > self.max_miss:
            self.status = LOST
            self.pos = None
            self.vel = (0.0, 0.0)
        else:
            self.status = REACQUIRING
            self.pos = (self.pos[0] + self.vel[0], self.pos[1] + self.vel[1])   # coast on prediction
            self.vel = (self.vel[0] * 0.8, self.vel[1] * 0.8)
        return None


def geometry_or_none(mask: Optional[np.ndarray]) -> Optional[dict]:
    return None if mask is None else mask_geometry(mask)
