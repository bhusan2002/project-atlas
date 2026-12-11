"""
Plain-English grounding: "where is <description> in this frame?" -> normalized box or "not found".

Backends (chosen from environment, zero code edits):
  - ApiGrounder (VISION_API_URL / VISION_API_KEY / VISION_MODEL [/ VISION_API_FORMAT]):
      * OpenAI-compatible  POST {url}/chat/completions   (image as base64 data URL)
      * Gemini REST        POST {url}/models/{model}:generateContent (inline_data image)
  - MockGrounder: OFFLINE stand-in for development/testing. Parses a colour word from the
      prompt and finds the largest matching HSV blob. It is a heuristic, NOT a VLM; it exists so
      the pipeline can be built and benchmarked without credentials, with simulated latency.
  - ManualGrounder: fixed box (e.g. pasted from a web chat) via --init-bbox.

AsyncGrounder wraps any backend in a single background worker thread: `submit()` returns
immediately and `poll()` returns a finished result if one is ready, so the frame loop NEVER waits.
"""
from __future__ import annotations

import base64
import json
import os
import re
import threading
import time
import urllib.request
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

GROUNDING_PROMPT = (
    "You are a precise visual grounding system. Find the single object that best matches this "
    "description: \"{description}\".\n"
    "Respond with ONLY a JSON object, no prose:\n"
    "{{\"found\": true|false, \"box_2d\": [ymin, xmin, ymax, xmax], \"confidence\": 0.0-1.0, \"label\": \"short name\"}}\n"
    "box_2d uses integers normalized to 0-1000 relative to image height (y) and width (x). "
    "If the described object is NOT clearly visible, return {{\"found\": false}}. Never guess."
)


@dataclass
class GroundingResult:
    found: bool
    bbox_px: Optional[tuple[int, int, int, int]]  # x, y, w, h in the frame that was grounded
    confidence: float
    frame_ts_ms: float        # media timestamp of the frame that was sent
    latency_ms: float
    source: str
    raw: str = ""


def load_dotenv(path: Path) -> None:
    """Minimal .env loader (KEY=VALUE lines); never overrides variables already set."""
    if not path.exists():
        return
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        os.environ.setdefault(k.strip(), v.strip().strip('"').strip("'"))


def parse_box_response(text: str, w: int, h: int) -> tuple[bool, Optional[tuple[int, int, int, int]], float]:
    """Extract {found, box_2d} JSON from model text; convert 0-1000 [ymin,xmin,ymax,xmax] to pixels."""
    m = re.search(r"\{.*\}", text, re.S)
    if not m:
        return False, None, 0.0
    try:
        data = json.loads(m.group(0))
    except json.JSONDecodeError:
        return False, None, 0.0
    if not data.get("found"):
        return False, None, float(data.get("confidence", 0.0) or 0.0)
    box = data.get("box_2d") or data.get("bbox")
    if not box or len(box) != 4:
        return False, None, 0.0
    ymin, xmin, ymax, xmax = [float(v) for v in box]
    scale = 1000.0 if max(ymin, xmin, ymax, xmax) > 1.5 else 1.0  # accept 0-1 too
    x0, x1 = sorted((xmin / scale * w, xmax / scale * w))
    y0, y1 = sorted((ymin / scale * h, ymax / scale * h))
    x0, y0 = max(0, int(x0)), max(0, int(y0))
    x1, y1 = min(w, int(x1)), min(h, int(y1))
    if x1 - x0 < 4 or y1 - y0 < 4:
        return False, None, 0.0
    return True, (x0, y0, x1 - x0, y1 - y0), float(data.get("confidence", 0.8) or 0.8)


class ApiGrounder:
    """OpenAI-compatible or Gemini REST grounding, configured only from environment variables."""

    def __init__(self) -> None:
        self.url = os.environ["VISION_API_URL"].rstrip("/")
        self.key = os.environ["VISION_API_KEY"]
        self.model = os.environ.get("VISION_MODEL", "")
        fmt = os.environ.get("VISION_API_FORMAT", "").lower()
        self.format = fmt or ("gemini" if "generativelanguage" in self.url else "openai")
        self.timeout = float(os.environ.get("VISION_API_TIMEOUT", "20"))
        self.name = f"api:{self.format}:{self.model or 'default'}"

    def ground(self, frame: np.ndarray, description: str) -> tuple[bool, Optional[tuple], float, str]:
        h, w = frame.shape[:2]
        scale = 768.0 / max(h, w)
        small = cv2.resize(frame, (int(w * scale), int(h * scale))) if scale < 1 else frame
        ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])
        b64 = base64.b64encode(jpg.tobytes()).decode()
        prompt = GROUNDING_PROMPT.format(description=description)
        if self.format == "gemini":
            url = f"{self.url}/models/{self.model}:generateContent"
            body = {"contents": [{"parts": [{"text": prompt}, {"inline_data": {"mime_type": "image/jpeg", "data": b64}}]}],
                    "generationConfig": {"temperature": 0}}
            headers = {"Content-Type": "application/json", "x-goog-api-key": self.key}
        else:
            url = self.url if self.url.endswith("/chat/completions") else f"{self.url}/chat/completions"
            body = {"model": self.model, "temperature": 0, "messages": [{"role": "user", "content": [
                {"type": "text", "text": prompt},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}}]}]}
            headers = {"Content-Type": "application/json", "Authorization": f"Bearer {self.key}"}
        req = urllib.request.Request(url, data=json.dumps(body).encode(), headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            payload = json.loads(resp.read().decode())
        if self.format == "gemini":
            text = "".join(p.get("text", "") for p in payload["candidates"][0]["content"]["parts"])
        else:
            text = payload["choices"][0]["message"]["content"]
            if isinstance(text, list):
                text = "".join(part.get("text", "") for part in text)
        found, box, conf = parse_box_response(text, w, h)
        return found, box, conf, text


# HSV ranges for the offline mock (OpenCV hue 0-179).
_COLOURS = {
    "red": [((0, 120, 80), (10, 255, 255)), ((170, 120, 80), (179, 255, 255))],
    "orange": [((10, 120, 80), (22, 255, 255))],
    "yellow": [((22, 100, 100), (35, 255, 255))],
    "green": [((36, 80, 60), (85, 255, 255))],
    "blue": [((95, 120, 60), (130, 255, 255))],
    "purple": [((130, 80, 60), (165, 255, 255))],
}


class MockGrounder:
    """Offline heuristic grounder (colour word -> largest HSV blob), with simulated VLM latency."""

    def __init__(self, latency_s: float = 0.8, min_area_frac: float = 0.0015) -> None:
        self.latency_s = latency_s
        self.min_area_frac = min_area_frac
        self.name = f"mock(latency={latency_s:.2f}s)"

    def ground(self, frame: np.ndarray, description: str) -> tuple[bool, Optional[tuple], float, str]:
        time.sleep(self.latency_s)  # runs on the worker thread: simulates a slow VLM call
        words = description.lower()
        ranges = next((r for c, r in _COLOURS.items() if c in words), None)
        if ranges is None:
            return False, None, 0.0, "mock: no colour word in prompt"
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(frame.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo), np.array(hi))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        if n <= 1:
            return False, None, 0.0, "mock: not found"
        i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        x, y, w, h, area = stats[i]
        if area < self.min_area_frac * frame.shape[0] * frame.shape[1]:
            return False, None, 0.0, "mock: not found (too small)"
        return True, (int(x), int(y), int(w), int(h)), 0.9, "mock: found"


class ManualGrounder:
    """Fixed box from --init-bbox (e.g. pasted from a web-chat VLM answer)."""

    def __init__(self, bbox: tuple[int, int, int, int]) -> None:
        self.bbox = bbox
        self.name = "manual"
        self.one_shot = True
        self.coords = "original"   # box is in original (full-resolution) frame pixels

    def ground(self, frame: np.ndarray, description: str):
        return True, self.bbox, 1.0, "manual"


class AsyncGrounder:
    """Runs a grounding backend on ONE background thread; the caller never blocks."""

    def __init__(self, backend) -> None:
        self.backend = backend
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="grounder")
        self._future: Optional[Future] = None
        self._lock = threading.Lock()
        self.requests = 0
        self.errors = 0

    @property
    def busy(self) -> bool:
        return self._future is not None and not self._future.done()

    def submit(self, frame: np.ndarray, frame_ts_ms: float, description: str) -> bool:
        """Start grounding a COPY of `frame` unless a request is already in flight."""
        with self._lock:
            if self.busy:
                return False
            snapshot = frame.copy()
            self.requests += 1
            self._future = self._pool.submit(self._run, snapshot, frame_ts_ms, description)
            return True

    def _run(self, frame, frame_ts_ms, description) -> GroundingResult:
        t0 = time.perf_counter()
        try:
            found, box, conf, raw = self.backend.ground(frame, description)
        except Exception as exc:  # network/API errors must never crash the frame loop
            self.errors += 1
            found, box, conf, raw = False, None, 0.0, f"error: {exc}"
        return GroundingResult(found, box, conf, frame_ts_ms, (time.perf_counter() - t0) * 1000, self.backend.name, raw)

    def poll(self) -> Optional[GroundingResult]:
        """Return a finished result (once) or None, without waiting."""
        with self._lock:
            if self._future is not None and self._future.done():
                res, self._future = self._future.result(), None
                return res
            return None

    def shutdown(self) -> None:
        self._pool.shutdown(wait=False, cancel_futures=True)


def make_backend(mode: str = "auto", latency_s: float = 0.8, init_bbox=None):
    """'api' | 'mock' | 'manual' | 'auto' (api if VISION_API_URL and VISION_API_KEY are set, else mock)."""
    load_dotenv(Path(__file__).with_name(".env"))
    if init_bbox is not None or mode == "manual":
        return ManualGrounder(tuple(init_bbox))
    if mode == "api" or (mode == "auto" and os.environ.get("VISION_API_URL") and os.environ.get("VISION_API_KEY")):
        return ApiGrounder()
    return MockGrounder(latency_s=latency_s)
