"""
Core frame API shared by every input mode:

    pipe = VisionPipeline(make_backend("auto"))
    result = pipe.process_frame(frame_bgr, timestamp_ms, "the red coffee mug")

process_frame never waits on the grounder: it polls for a finished grounding result, runs the
fast local tracker, and (re)submits a grounding request in the background when needed:
  - startup (no colour model yet),
  - LOST  -> re-ground every `lost_reground_ms` (re-acquisition / absence confirmation),
  - TRACKING -> periodic keyframe re-ground every `reground_period_ms` (drift correction).
"""
from __future__ import annotations

import math
import time
from typing import Optional

import cv2
import numpy as np

from colors import SHADE_SIBLINGS, parse_colour
from grounder import AsyncGrounder, GroundingResult
from segmenter_tracker import LOST, TRACKING, SegmenterTracker, geometry_or_none


class VisionPipeline:
    def __init__(self, backend, work_width: int = 640, reground_period_ms: float = 4000.0,
                 lost_reground_ms: float = 1000.0, tracker: Optional[SegmenterTracker] = None) -> None:
        self.grounder = AsyncGrounder(backend)
        self.work_width = work_width
        self.reground_period_ms = reground_period_ms
        self.lost_reground_ms = lost_reground_ms
        self.tracker = tracker or SegmenterTracker()
        self.description: Optional[str] = None
        self.frame_idx = -1
        self._pending: dict[float, tuple[np.ndarray, float]] = {}   # frame_ts -> (work frame, scale)
        self._last_submit_wall = -math.inf
        self._last_ground_wall = -math.inf
        self._last_ground_frame_ts: Optional[float] = None
        self._last_call_wall: Optional[float] = None
        self._prev_centroid: Optional[tuple[float, float, float]] = None   # (x, y, ts)
        self.last_mask: Optional[np.ndarray] = None    # full-resolution mask of the last frame
        self.last_grounding: Optional[GroundingResult] = None

    def _set_description(self, description: str) -> None:
        if description != self.description:
            self.description = description
            self.tracker.reset()
            parsed = parse_colour(description)            # e.g. "dark blue bottle" -> colour prior
            prior = None
            if parsed:                              # prompt shade + its shadow/highlight siblings
                prior = sorted(set(parsed[1]) | {x for n in parsed[1] for x in SHADE_SIBLINGS.get(n, [])})
            self.tracker.set_colour_prior(prior)
            self._pending.clear()
            self._last_submit_wall = -math.inf
            self._last_ground_frame_ts = None
            self._prev_centroid = None

    def _handle_grounding(self, res: GroundingResult, work: np.ndarray) -> None:
        self.last_grounding = res
        self._last_ground_wall = time.perf_counter()
        key = self._pending.pop(res.frame_ts_ms, None)
        self._pending.clear()
        if res.raw.startswith(("error", "invalid")):
            return                              # API failure / invalid reply: keep current state, retry later
        self._last_ground_frame_ts = res.frame_ts_ms
        if not res.found:
            self.tracker.mark_absent()
            return
        if key is None:
            return
        keyframe, kscale = key
        if getattr(self.grounder.backend, "coords", "work") == "original":
            kscale = self._scale                # manual box given in original-frame pixels
        x, y, w, h = res.bbox_px                # in the coordinates of the frame that was sent
        box = (int(x * kscale), int(y * kscale), max(2, int(w * kscale)), max(2, int(h * kscale)))
        self.tracker.init_from_box(keyframe, box, work)

    def _maybe_submit(self, work: np.ndarray, timestamp_ms: float) -> None:
        if self.grounder.busy:
            return
        if getattr(self.grounder.backend, "one_shot", False) and self.tracker.has_model:
            return                              # manual box: ground once, then track locally
        now = time.perf_counter()
        since_submit = (now - self._last_submit_wall) * 1000
        st = self.tracker.status
        need = (not self.tracker.has_model and since_submit > self.lost_reground_ms) \
            or (st == LOST and since_submit > self.lost_reground_ms) \
            or (st == TRACKING and since_submit > self.reground_period_ms)
        if need and self.grounder.submit(work, timestamp_ms, self.description):
            self._pending[timestamp_ms] = (work, 1.0)
            self._last_submit_wall = now

    def process_frame(self, frame: np.ndarray, timestamp_ms: float, description: str) -> dict:
        t0 = time.perf_counter()
        self._set_description(description)
        self.frame_idx += 1
        H, W = frame.shape[:2]
        scale = min(1.0, self.work_width / W)
        self._scale = scale
        work = cv2.resize(frame, (int(W * scale), int(H * scale)), interpolation=cv2.INTER_AREA) if scale < 1 else frame

        res = self.grounder.poll()
        if res is not None:
            self._handle_grounding(res, work)

        mask = self.tracker.step(work)
        self._maybe_submit(work, timestamp_ms)

        geo = geometry_or_none(mask)
        inv = 1.0 / scale
        rec = {
            "frame_idx": self.frame_idx,
            "timestamp_ms": round(float(timestamp_ms), 2),
            "status": self.tracker.status,
            "centroid_px": None, "centroid_norm": None, "bbox": None, "obb": None,
            "orientation_deg": None, "elongation": None, "area_px": 0, "area_pct": 0.0,
            "displacement_px": None, "velocity_px_s": None,
        }
        if geo:
            cx, cy = geo["centroid_px"][0] * inv, geo["centroid_px"][1] * inv
            bx, by, bw, bh = geo["bbox"]
            rec.update({
                "centroid_px": [round(cx, 2), round(cy, 2)],
                "centroid_norm": geo["centroid_norm"],
                "bbox": [int(round(bx * inv)), int(round(by * inv)), int(round(bw * inv)), int(round(bh * inv))],
                "obb": {"center": [round(v * inv, 2) for v in geo["obb"]["center"]],
                        "size": [round(v * inv, 2) for v in geo["obb"]["size"]], "angle_deg": geo["obb"]["angle_deg"]},
                "orientation_deg": geo["orientation_deg"],
                "elongation": geo["elongation"],
                "area_px": int(round(geo["area_px"] * inv * inv)),
                "area_pct": geo["area_pct"],
            })
            if self._prev_centroid is not None:
                px, py, pts = self._prev_centroid
                d = math.hypot(cx - px, cy - py)
                dt = (timestamp_ms - pts) / 1000.0
                rec["displacement_px"] = round(d, 2)
                rec["velocity_px_s"] = [round((cx - px) / dt, 1), round((cy - py) / dt, 1)] if dt > 0 else None
            self._prev_centroid = (cx, cy, timestamp_ms)
        else:
            self._prev_centroid = None

        if mask is not None and scale < 1:
            mask = cv2.resize(mask, (W, H), interpolation=cv2.INTER_NEAREST)
        self.last_mask = mask

        now = time.perf_counter()
        latency_ms = (now - t0) * 1000
        interval = (now - self._last_call_wall) if self._last_call_wall is not None else None
        self._last_call_wall = now
        rec["latency_ms"] = round(latency_ms, 3)
        rec["fps_instant"] = round(1.0 / interval, 2) if interval else round(1000.0 / max(latency_ms, 1e-3), 2)
        rec["vlm_sync_age_ms"] = None if self._last_ground_frame_ts is None else round(timestamp_ms - self._last_ground_frame_ts, 1)
        rec["vlm_busy"] = self.grounder.busy
        g = self.last_grounding
        rec["vlm_latency_ms"] = None if g is None else round(g.latency_ms, 1)   # API latency, separate from local
        rec["vlm_found"] = None if g is None else g.found
        return rec

    def close(self) -> None:
        self.grounder.shutdown()
