"""
Async plain-English VLM/LLM grounding adapter for Level 3.
Supports OpenAI-compatible and Gemini REST endpoints via environment variables,
plus an offline/mock mode for zero-key development and benchmarking.
"""

from __future__ import annotations

import base64
import json
import os
import re
import threading
import time
import urllib.request
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

import cv2
import numpy as np


@dataclass
class GroundingResult:
    bbox_norm: Optional[Tuple[float, float, float, float]]  # (x1, y1, x2, y2) in [0, 1]
    label: str
    confidence: float
    color_hint: Optional[str]
    timestamp_ms: float
    source: str  # "api" | "offline"


class VisionGrounder:
    """Non-blocking VLM/LLM grounder that runs slow API calls on a background thread."""

    def __init__(self, offline: Optional[bool] = None) -> None:
        self.api_url = os.getenv("VISION_API_URL", "").strip()
        self.api_key = os.getenv("VISION_API_KEY", "").strip()
        self.model = os.getenv("VISION_MODEL", "gpt-4o-mini").strip()
        if offline is None:
            self.offline = not (self.api_url and self.api_key)
        else:
            self.offline = offline

        self._lock = threading.Lock()
        self._in_flight = False
        self._latest_result: Optional[GroundingResult] = None

    @property
    def is_in_flight(self) -> bool:
        with self._lock:
            return self._in_flight

    def poll_result(self) -> Optional[GroundingResult]:
        with self._lock:
            res = self._latest_result
            self._latest_result = None
            return res

    def request_grounding(self, frame: np.ndarray, timestamp_ms: float, description: str) -> bool:
        """Launch an async grounding request if one is not already running."""
        with self._lock:
            if self._in_flight:
                return False
            self._in_flight = True

        frame_copy = frame.copy()
        t = threading.Thread(
            target=self._worker,
            args=(frame_copy, timestamp_ms, description),
            daemon=True,
        )
        t.start()
        return True

    def _worker(self, frame: np.ndarray, timestamp_ms: float, description: str) -> None:
        try:
            if self.offline:
                res = self._offline_ground(frame, timestamp_ms, description)
            else:
                res = self._api_ground(frame, timestamp_ms, description)
        except Exception:
            res = GroundingResult(
                bbox_norm=None,
                label=description,
                confidence=0.0,
                color_hint=None,
                timestamp_ms=timestamp_ms,
                source="error",
            )
        finally:
            with self._lock:
                self._latest_result = res
                self._in_flight = False

    def _extract_color_hint(self, description: str) -> Optional[str]:
        desc = description.lower()
        for c in ("red", "green", "blue", "yellow", "orange", "cyan", "purple", "white", "silver"):
            if c in desc:
                return c
        return None

    def _offline_ground(
        self, frame: np.ndarray, timestamp_ms: float, description: str
    ) -> GroundingResult:
        """Fast deterministic offline grounder using HSV color/salience cues from prompt."""
        color_hint = self._extract_color_hint(description)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        h, w = frame.shape[:2]

        mask = None
        if color_hint == "red":
            m1 = cv2.inRange(hsv, np.array([0, 90, 60]), np.array([12, 255, 255]))
            m2 = cv2.inRange(hsv, np.array([165, 90, 60]), np.array([180, 255, 255]))
            mask = cv2.bitwise_or(m1, m2)
        elif color_hint == "green":
            mask = cv2.inRange(hsv, np.array([35, 70, 50]), np.array([85, 255, 255]))
        elif color_hint == "blue":
            mask = cv2.inRange(hsv, np.array([95, 80, 50]), np.array([135, 255, 255]))
        elif color_hint == "yellow":
            mask = cv2.inRange(hsv, np.array([20, 90, 80]), np.array([35, 255, 255]))
        else:
            # Fallback: most saturated foreground region
            s_chan = hsv[:, :, 1]
            _, mask = cv2.threshold(s_chan, 80, 255, cv2.THRESH_BINARY)

        num_labels, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        best_area = 0
        best_box = None
        for idx in range(1, num_labels):
            area = int(stats[idx, cv2.CC_STAT_AREA])
            if area > best_area and area >= 40:
                best_area = area
                x = int(stats[idx, cv2.CC_STAT_LEFT])
                y = int(stats[idx, cv2.CC_STAT_TOP])
                bw = int(stats[idx, cv2.CC_STAT_WIDTH])
                bh = int(stats[idx, cv2.CC_STAT_HEIGHT])
                best_box = (x / w, y / h, (x + bw) / w, (y + bh) / h)

        return GroundingResult(
            bbox_norm=best_box,
            label=description,
            confidence=0.9 if best_box else 0.0,
            color_hint=color_hint,
            timestamp_ms=timestamp_ms,
            source="offline",
        )

    def _api_ground(
        self, frame: np.ndarray, timestamp_ms: float, description: str
    ) -> GroundingResult:
        """Call OpenAI-compatible chat/completions VLM endpoint with base64 JPEG."""
        _, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        b64 = base64.b64encode(buf.tobytes()).decode("ascii")
        prompt = (
            f'Locate "{description}" in this image. '
            'Return ONLY JSON: {"found": true/false, "bbox_norm": [x1, y1, x2, y2]} '
            "with coordinates normalized to [0, 1]."
        )
        payload: Dict[str, Any] = {
            "model": self.model,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": prompt},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                    ],
                }
            ],
            "max_tokens": 120,
            "temperature": 0.0,
        }
        req = urllib.request.Request(
            self.api_url,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.api_key}",
            },
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=10.0) as resp:
            body = json.loads(resp.read().decode("utf-8"))

        text = body["choices"][0]["message"]["content"]
        match = re.search(r"\{.*\}", text, re.DOTALL)
        parsed = json.loads(match.group(0)) if match else {}
        bbox = parsed.get("bbox_norm") if parsed.get("found", True) else None
        if isinstance(bbox, list) and len(bbox) == 4:
            bbox_tuple: Optional[Tuple[float, float, float, float]] = (
                float(bbox[0]),
                float(bbox[1]),
                float(bbox[2]),
                float(bbox[3]),
            )
        else:
            bbox_tuple = None

        return GroundingResult(
            bbox_norm=bbox_tuple,
            label=description,
            confidence=0.9 if bbox_tuple else 0.0,
            color_hint=self._extract_color_hint(description),
            timestamp_ms=timestamp_ms,
            source="api",
        )
