"""
Fast local segmentation + tracking loop, driven by slow asynchronous VLM grounding.

Per frame (a few ms on CPU, at a reduced working resolution):
  1. Colour-appearance back-projection: a 3-D HSV histogram likelihood ratio
     P(object | colour) learned from the grounded mask vs. its surroundings.
  2. Search only a window around the motion-predicted position (whole frame when lost).
  3. Threshold -> morphological open/close -> best connected component.
  4. Gates: teleport (jump >> expected motion) and area spikes are rejected as noise.
  5. Geometry (centroid, bbox, principal-axis angle, OBB, area, velocity) from the mask.

Background thread (AsyncGrounder): VLM box -> GrabCut mask inside the box -> new
appearance model. Runs at start-up, on periodic keyframes (drift correction) and while
the target is lost (re-acquisition). The fast loop never waits for it.

Status machine:
  TRACKING     valid mask this frame
  REACQUIRING  short miss while tracking (no mask reported), or a re-found candidate
               that still needs `confirm_frames` consistent detections
  LOST         nothing valid for `lost_after` frames (area_px = 0, no hallucinated mask)
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, Optional, Tuple

import cv2
import numpy as np

from geometry import clean_mask, mask_geometry, select_component
from grounder import AsyncGrounder, GroundingJob, VisionGrounder

# HSV quantisation: hue 18 bins (10 deg each), saturation 8, value 8 -> 1152 colour bins
H_BINS, S_BINS, V_BINS = 18, 8, 8
N_BINS = H_BINS * S_BINS * V_BINS


def bin_index(hsv: np.ndarray) -> np.ndarray:
    """Per-pixel colour-bin index (uint16). Explicit NumPy quantisation instead of
    cv2.calcBackProject: OpenCV-Python silently reinterprets a 3-D histogram array as a
    2-D multi-channel image, which breaks 3-D back-projection."""
    h = hsv[..., 0].astype(np.uint16) // 10          # 0..17
    s = hsv[..., 1].astype(np.uint16) >> 5           # 0..7
    v = hsv[..., 2].astype(np.uint16) >> 5           # 0..7
    return (h * S_BINS + s) * V_BINS + v


@dataclass
class TrackerConfig:
    work_width: int = 320          # processing resolution (geometry reported in full-res px)
    prob_threshold: int = 140      # back-projection threshold (0-255 = P(object|colour))
    morph_kernel: int = 2          # at working res
    min_area_frac: float = 0.0004  # smallest plausible object (fraction of frame)
    lost_after: int = 8            # misses before LOST
    confirm_frames: int = 3        # consistent detections to go REACQUIRING -> TRACKING
    max_area_ratio: float = 3.0    # reject area spikes larger than x3 / smaller than /3
    keyframe_interval_s: float = 3.0   # periodic VLM re-grounding while tracking
    lost_reground_s: float = 1.0       # VLM retry period while lost
    global_search_min_score: float = 0.45  # mean probability needed to re-acquire without VLM


def _hsv(img: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(img, cv2.COLOR_BGR2HSV)


def resize_for_working(frame: np.ndarray, work_width: int) -> np.ndarray:
    h, w = frame.shape[:2]
    scale = min(1.0, work_width / w)
    if scale == 1.0:
        return frame
    size = (int(w * scale), int(h * scale))
    if scale < 0.5:
        frame = cv2.resize(frame, (size[0] * 2, size[1] * 2), interpolation=cv2.INTER_LINEAR)
    return cv2.resize(frame, size, interpolation=cv2.INTER_AREA)


class AppearanceModel:
    """Likelihood-ratio colour model:  ratio = p_obj / (p_obj + p_bg + prior)  per HSV bin."""

    def __init__(self, hsv: np.ndarray, mask: np.ndarray, box: Tuple[int, int, int, int]) -> None:
        x, y, w, h = box
        H, W = mask.shape
        idx = bin_index(hsv).ravel()
        pad = int(0.75 * max(w, h)) + 8
        ring = np.zeros_like(mask)
        ring[max(0, y - pad):min(H, y + h + pad), max(0, x - pad):min(W, x + w + pad)] = 255
        not_obj = cv2.dilate(mask, np.ones((5, 5), np.uint8)) == 0
        fg = np.bincount(idx, weights=(mask.ravel() > 0), minlength=N_BINS)
        bg_local = np.bincount(idx, weights=((ring > 0) & not_obj).ravel(), minlength=N_BINS)
        bg_global = np.bincount(idx, weights=not_obj.ravel(), minlength=N_BINS)
        fg /= max(fg.sum(), 1.0)
        # background = local surroundings + whole frame (distractors elsewhere in view)
        bg = 0.7 * bg_local / max(bg_local.sum(), 1.0) + 0.3 * bg_global / max(bg_global.sum(), 1.0)
        # Tolerate lighting drift: spread object mass to neighbouring S/V bins only.
        # Hue is NOT blurred, so a red object does not leak into orange/pink bins.
        f3 = fg.reshape(H_BINS, S_BINS, V_BINS)
        sm = f3.copy()
        for axis in (1, 2):
            sm = 0.5 * sm + 0.25 * (np.roll(sm, 1, axis) + np.roll(sm, -1, axis))
        f3 = np.maximum(f3, sm).ravel()
        # Regularised ratio: the prior stops bins with tiny fg AND tiny bg scoring high.
        ratio = f3 / (f3 + bg + 0.5 / N_BINS)
        ratio[f3 < 0.02 * f3.max()] = 0
        self.lut = (ratio * 255).astype(np.float32)
        self.area = float(cv2.countNonZero(mask))

    def prob(self, hsv: np.ndarray) -> np.ndarray:
        """P(object | colour) per pixel, uint8 0..255."""
        return self.lut.astype(np.uint8)[bin_index(hsv)]


def grabcut_mask(frame_small: np.ndarray, box: Tuple[int, int, int, int]) -> np.ndarray:
    """Pixel mask of the object inside a (possibly loose) VLM box. Runs in the worker thread."""
    x, y, w, h = box
    H, W = frame_small.shape[:2]
    x, y = max(0, x), max(0, y)
    w, h = max(4, min(w, W - x - 1)), max(4, min(h, H - y - 1))
    gc = np.zeros((H, W), np.uint8)
    bgd, fgd = np.zeros((1, 65), np.float64), np.zeros((1, 65), np.float64)
    try:
        cv2.grabCut(frame_small, gc, (x, y, w, h), bgd, fgd, 3, cv2.GC_INIT_WITH_RECT)
        m = np.where((gc == cv2.GC_FGD) | (gc == cv2.GC_PR_FGD), 255, 0).astype(np.uint8)
    except cv2.error:
        m = np.zeros((H, W), np.uint8)
    if cv2.countNonZero(m) < 0.15 * w * h:  # GrabCut collapsed -> fall back to inner ellipse
        m = np.zeros((H, W), np.uint8)
        cv2.ellipse(m, (x + w // 2, y + h // 2), (max(2, int(w * 0.4)), max(2, int(h * 0.4))), 0, 0, 360, 255, -1)
    m = refine_with_background(frame_small, m, (x, y, w, h))
    m = clean_mask(m, 1)
    m, _ = select_component(m, prior_xy=(x + w / 2, y + h / 2))
    return m


def refine_with_background(frame_small: np.ndarray, m: np.ndarray, box) -> np.ndarray:
    """Drop mask pixels whose colour is better explained by the background around the box.
    GrabCut often keeps background seen THROUGH an object (a ring's hole, the gap in a mug
    handle) or in concave corners; those pixels match the outside colours and are removed."""
    if cv2.countNonZero(m) == 0:
        return m
    x, y, w, h = box
    H, W = m.shape
    pad = max(6, int(0.5 * max(w, h)))
    outside = np.zeros_like(m)
    outside[max(0, y - pad):min(H, y + h + pad), max(0, x - pad):min(W, x + w + pad)] = 255
    outside[y:y + h, x:x + w] = 0
    idx = bin_index(_hsv(frame_small))
    fg = np.bincount(idx[m > 0], minlength=N_BINS).astype(np.float64)
    bg = np.bincount(idx[outside > 0], minlength=N_BINS).astype(np.float64)
    fg /= max(fg.sum(), 1.0)
    bg /= max(bg.sum(), 1.0)
    keep_bin = fg > 1.5 * bg            # colour is clearly more typical of the object
    refined = np.where((m > 0) & keep_bin[idx], 255, 0).astype(np.uint8)
    # only accept the refinement if it leaves a substantial object
    return refined if cv2.countNonZero(refined) >= 0.25 * cv2.countNonZero(m) else m


class Pipeline:
    """Single entry point for video files and live streams:
         result = pipeline.process_frame(frame_bgr, timestamp_ms, description)"""

    def __init__(self, grounder: Optional[VisionGrounder] = None, config: Optional[TrackerConfig] = None) -> None:
        self.cfg = config or TrackerConfig()
        self.grounder = grounder or VisionGrounder()
        self.async_g = AsyncGrounder(self.grounder, postprocess=self._ground_to_model)
        self.description: Optional[str] = None
        self.model: Optional[AppearanceModel] = None
        self.status = "LOST"
        self.frame_idx = -1
        self.misses = 0
        self.confirm = 0
        self.last_geo: Optional[Dict] = None          # full-res geometry of last valid mask
        self.last_small: Optional[Dict] = None        # working-res centroid/bbox/area
        self.velocity = (0.0, 0.0)                    # working-res px per ms
        self.last_valid_ts: Optional[float] = None
        self.last_sync_ts: Optional[float] = None     # timestamp of the frame the VLM last grounded
        self.last_submit_wall = -1e9
        self.vlm_not_found_streak = 0
        self._warned = False
        self.need_confirm = True                      # True after LOST: re-found blobs must be confirmed
        self.bbox_history: Deque[Tuple[int, Optional[Tuple]]] = deque(maxlen=300)
        self._prev_t = None
        self.scale = 1.0
        self.mask_small = np.zeros((1, 1), np.uint8)
        self.full_shape = (1, 1)

    # ----------------------------------------------------------- background helper
    def _ground_to_model(self, job: GroundingJob, resp: Dict) -> Dict:
        """Worker thread: VLM box -> GrabCut mask -> appearance model (on the keyframe)."""
        small = self._resize(job.frame)
        H, W = small.shape[:2]
        x0, y0, x1, y1 = resp["bbox_norm"]
        box = (int(x0 * W), int(y0 * H), max(2, int((x1 - x0) * W)), max(2, int((y1 - y0) * H)))
        m = grabcut_mask(small, box)
        if cv2.countNonZero(m) == 0:
            return {}
        model = AppearanceModel(_hsv(small), m, box)
        info = select_component(m)[1]
        return {"model": model, "mask_small": m, "centroid": info["centroid"], "area": info["area"],
                "box_small": box}

    # -------------------------------------------------------------------- helpers
    def _resize(self, frame: np.ndarray) -> np.ndarray:
        return resize_for_working(frame, self.cfg.work_width)

    def _request_grounding(self, frame, ts, reason) -> None:
        if self.async_g.submit(GroundingJob(frame.copy(), self.description, self.frame_idx, ts, reason)):
            self.last_submit_wall = time.time()

    def _maybe_schedule_grounding(self, frame, ts) -> None:
        now = time.time()
        if self.async_g.busy:
            return
        if self.model is None:
            if now - self.last_submit_wall > self.cfg.lost_reground_s or self.last_submit_wall < 0:
                self._request_grounding(frame, ts, "startup" if self.frame_idx < 2 else "acquire")
        elif self.status == "LOST":
            if now - self.last_submit_wall > self.cfg.lost_reground_s:
                self._request_grounding(frame, ts, "reacquire")
        elif now - self.last_submit_wall > self.cfg.keyframe_interval_s:
            self._request_grounding(frame, ts, "keyframe")

    def _apply_grounding(self, res, small_shape) -> Optional[Tuple[float, float]]:
        """Merge a finished VLM result. Returns a working-res prior position if the VLM found it."""
        resp, extra = res.response, res.extra
        if resp.get("skip"):
            return None  # grounder had no new information (e.g. one-shot pasted answer)
        if resp.get("error") and not self._warned:
            print(f"[grounder] {resp.get('backend')}: {resp['error']}", flush=True)
            self._warned = True
        if not resp.get("found") or "model" not in extra:
            self.vlm_not_found_streak += 1
            # Two consecutive "not visible" answers from the VLM override the local tracker
            if self.vlm_not_found_streak >= 2 and self.status != "LOST" and res.job.reason == "keyframe":
                self.status, self.misses, self.confirm = "LOST", self.cfg.lost_after, 0
                self.need_confirm = True
            return None
        self.vlm_not_found_streak = 0
        self.last_sync_ts = res.job.timestamp_ms
        tracked = dict(self.bbox_history).get(res.job.frame_idx)
        vlm_c = extra["centroid"]
        agree = tracked is not None and math.hypot(tracked[0] - vlm_c[0], tracked[1] - vlm_c[1]) < 0.5 * math.sqrt(extra["area"]) + 6
        if self.model is None or self.status != "TRACKING" or not agree:
            # first lock, re-acquisition, or drift detected -> VLM is the authority
            self.model = extra["model"]
            age_ms = max(0.0, (self._now_ts or 0) - res.job.timestamp_ms)
            if self.status != "TRACKING" or not agree:
                self.last_small = {"centroid": vlm_c, "area": extra["area"], "box": extra["box_small"]}
                self.velocity = (0.0, 0.0)
                self._vlm_prior_age = age_ms
                return vlm_c
        else:
            # Track agrees: refresh appearance slowly (blend) to follow lighting changes
            self.model.lut = 0.7 * self.model.lut + 0.3 * extra["model"].lut
        return None

    # ------------------------------------------------------------------ main loop
    def process_frame(self, frame: np.ndarray, timestamp_ms: float, description: str) -> Dict:
        t_start = time.perf_counter()
        self.frame_idx += 1
        self._now_ts = timestamp_ms
        if description != self.description:  # new prompt -> forget everything
            self.description, self.model, self.status = description, None, "LOST"
            self.last_small = self.last_geo = None
            self.last_submit_wall = -1e9
            self.need_confirm, self.confirm, self.misses = True, 0, 0
        H0, W0 = frame.shape[:2]
        small = self._resize(frame)
        self.scale = W0 / small.shape[1]
        Hs, Ws = small.shape[:2]

        vlm_prior = None
        self._vlm_prior_age = 0.0
        res = self.async_g.poll()
        if res is not None:
            vlm_prior = self._apply_grounding(res, small.shape)
        self._maybe_schedule_grounding(frame, timestamp_ms)

        mask_small = np.zeros((Hs, Ws), np.uint8)
        found = None
        if self.model is not None:
            hsv = _hsv(small)
            dt = (timestamp_ms - self.last_valid_ts) if self.last_valid_ts is not None else 0.0
            if self.last_small is not None and self.status != "LOST" or vlm_prior is not None:
                cx, cy = self.last_small["centroid"]
                px, py = cx + self.velocity[0] * dt, cy + self.velocity[1] * dt
                size = math.sqrt(max(self.last_small["area"], 16))
                speed = math.hypot(*self.velocity) * max(dt, 1.0)
                age_pad = 0.004 * self._vlm_prior_age * size if vlm_prior is not None else 0
                r = int(1.6 * size + speed + 12 + age_pad + 3 * self.misses * size / 4)
                x0, y0 = max(0, int(px - r)), max(0, int(py - r))
                x1, y1 = min(Ws, int(px + r)), min(Hs, int(py + r))
                prior, prior_area, local = (px, py), self.last_small["area"], True
            else:  # lost: global search, re-acquire only on a strong, plausible blob
                x0, y0, x1, y1 = 0, 0, Ws, Hs
                prior = None
                prior_area = self.last_small["area"] if self.last_small else self.model.area
                local = False
            if x1 - x0 > 4 and y1 - y0 > 4:
                prob = cv2.GaussianBlur(self.model.prob(hsv[y0:y1, x0:x1]), (5, 5), 0)
                raw = np.zeros((Hs, Ws), np.uint8)
                raw[y0:y1, x0:x1] = cv2.threshold(prob, self.cfg.prob_threshold, 255, cv2.THRESH_BINARY)[1]
                raw = clean_mask(raw, self.cfg.morph_kernel)
                comp, info = select_component(raw, prior, prior_area, int(self.cfg.min_area_frac * Hs * Ws))
                if info is not None:
                    fullprob = np.zeros((Hs, Ws), np.uint8)
                    fullprob[y0:y1, x0:x1] = prob
                    mean_p = float(cv2.mean(fullprob, mask=comp)[0]) / 255.0
                    ok = self._gate(info, prior, prior_area, dt, local, mean_p, vlm_prior is not None)
                    if ok:
                        mask_small, found = comp, info

        self._update_state(found, timestamp_ms)
        report_mask = found is not None and self.status in ("TRACKING", "REACQUIRING")
        geo = None
        self.mask_small, self.full_shape = (mask_small if report_mask else np.zeros_like(mask_small)), (H0, W0)
        if report_mask:
            geo = scale_geometry(mask_geometry(mask_small), self.scale, W0, H0)

        disp, vel = None, None
        if geo is not None and self.last_geo is not None and self.last_geo.get("_ts") is not None:
            dx = geo["centroid_px"][0] - self.last_geo["centroid_px"][0]
            dy = geo["centroid_px"][1] - self.last_geo["centroid_px"][1]
            dts = max(1e-3, (timestamp_ms - self.last_geo["_ts"]) / 1000.0)
            disp, vel = [round(dx, 2), round(dy, 2)], [round(dx / dts, 1), round(dy / dts, 1)]
        if geo is not None:
            geo["_ts"] = timestamp_ms
            self.last_geo = geo
        self.bbox_history.append((self.frame_idx, found["centroid"] if found else None))

        latency_ms = (time.perf_counter() - t_start) * 1000
        if self._prev_t is not None:
            fps_inst = 1000.0 / max(1e-3, (t_start - self._prev_t) * 1000)
        else:
            fps_inst = 1000.0 / max(1e-3, latency_ms)
        self._prev_t = t_start
        return {
            "frame_idx": self.frame_idx,
            "timestamp_ms": round(timestamp_ms, 2),
            "status": self.status,
            "centroid_px": geo["centroid_px"] if geo else None,
            "centroid_norm": geo["centroid_norm"] if geo else None,
            "bbox": geo["bbox"] if geo else None,
            "obb": geo["obb"] if geo else None,
            "orientation_deg": geo["orientation_deg"] if geo else None,
            "area_px": geo["area_px"] if geo else 0,
            "area_pct": geo["area_pct"] if geo else 0.0,
            "displacement_px": disp,
            "velocity_px_s": vel,
            "fps_instant": round(fps_inst, 1),
            "latency_ms": round(latency_ms, 2),
            "vlm_sync_age_ms": None if self.last_sync_ts is None else round(timestamp_ms - self.last_sync_ts, 1),
            "vlm_busy": self.async_g.busy,
        }

    # -------------------------------------------------------------- gating/state
    def _gate(self, info, prior, prior_area, dt, local, mean_p, from_vlm) -> bool:
        area = info["area"]
        if from_vlm:
            return True
        if prior_area and not (1 / self.cfg.max_area_ratio <= area / prior_area <= self.cfg.max_area_ratio):
            return False  # area spike / collapse -> noise
        if local and prior is not None:
            size = math.sqrt(max(prior_area or area, 16))
            jump = math.hypot(info["centroid"][0] - prior[0], info["centroid"][1] - prior[1])
            if jump > 1.2 * size + 10 + 2 * self.misses * size / 4:
                return False  # teleport
            return mean_p > 0.35
        return mean_p > self.cfg.global_search_min_score  # global re-acquire must be confident

    def _update_state(self, found, ts) -> None:
        if found is not None:
            c = found["centroid"]
            if self.last_small is not None and self.last_valid_ts is not None and self.status == "TRACKING":
                dt = max(1.0, ts - self.last_valid_ts)
                vx = (c[0] - self.last_small["centroid"][0]) / dt
                vy = (c[1] - self.last_small["centroid"][1]) / dt
                self.velocity = (0.6 * self.velocity[0] + 0.4 * vx, 0.6 * self.velocity[1] + 0.4 * vy)
            else:
                self.velocity = (0.0, 0.0)
            self.last_small = {"centroid": c, "area": 0.8 * self.last_small["area"] + 0.2 * found["area"]
                               if self.last_small and self.status == "TRACKING" else found["area"]}
            self.last_valid_ts = ts
            self.misses = 0
            if self.status == "TRACKING":
                pass
            elif not self.need_confirm:
                self.status = "TRACKING"        # brief occlusion ended near the predicted spot
            else:
                self.confirm += 1
                if self.confirm >= self.cfg.confirm_frames:
                    self.status, self.need_confirm = "TRACKING", False
                else:
                    self.status = "REACQUIRING"
        else:
            self.confirm = 0
            if self.model is None:
                self.status = "LOST"
                return
            self.misses += 1
            if self.status == "LOST" or self.misses >= self.cfg.lost_after or self.need_confirm:
                self.status = "LOST"
                self.need_confirm = True
            else:
                self.status = "REACQUIRING"

    @property
    def mask_full(self) -> np.ndarray:
        """Binary mask at the input frame's resolution (built on demand, e.g. for overlays)."""
        return self.mask_at(self.full_shape)

    def mask_at(self, shape) -> np.ndarray:
        H, W = shape[:2]
        return cv2.resize(self.mask_small, (W, H), interpolation=cv2.INTER_NEAREST)

    def close(self) -> None:
        self.async_g.close()


def scale_geometry(g: Optional[Dict], s: float, W0: int, H0: int) -> Optional[Dict]:
    """Map geometry measured on the working-resolution mask back to input-frame pixels.
    Normalised values, percentages and angles are resolution independent."""
    if g is None or s == 1.0:
        return g
    cx, cy = g["centroid_px"][0] * s + (s - 1) / 2, g["centroid_px"][1] * s + (s - 1) / 2
    x, y, w, h = g["bbox"]
    out = dict(g)
    out["centroid_px"] = [round(cx, 2), round(cy, 2)]
    out["centroid_norm"] = [round(cx / W0, 5), round(cy / H0, 5)]
    out["bbox"] = [int(round(x * s)), int(round(y * s)), int(round(w * s)), int(round(h * s))]
    out["obb"] = {"center": [round(g["obb"]["center"][0] * s + (s - 1) / 2, 2), round(g["obb"]["center"][1] * s + (s - 1) / 2, 2)],
                  "size": [round(v * s, 2) for v in g["obb"]["size"]], "angle_deg": g["obb"]["angle_deg"]}
    out["area_px"] = int(round(g["area_px"] * s * s))
    return out
