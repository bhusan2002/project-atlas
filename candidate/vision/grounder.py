"""
Pluggable, Non-Blocking Plain-English VisionGrounder Adapter (Level 3).

Supports:
  1. OpenAI-compatible Vision Chat Completions API (VISION_API_URL, VISION_API_KEY, VISION_MODEL)
  2. Google Gemini REST generateContent API
  3. Offline / Mock mode (when VISION_API_KEY is unset or VISION_API_PROVIDER=mock),
     including VISION_MOCK_RESPONSE override or prompt-aware HSV saliency grounding.

All network calls run asynchronously in a 1-worker ThreadPoolExecutor so the
high-FPS segmentation/tracking loop is never blocked.
"""

from __future__ import annotations

import base64
import json
import os
import re
import ssl
import time
import urllib.error
import urllib.request
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import cv2
import numpy as np


GROUNDING_SYSTEM_PROMPT = (
    "You are a precise visual grounding engine. Given an image and a plain-English "
    "object description, locate the single best matching object. Respond ONLY with valid JSON:\n"
    '{"found": true|false, "bbox_norm": [x1, y1, x2, y2], "color_hint": "<dominant color or null>", '
    '"confidence": 0.0-1.0, "notes": "<brief reason>"}\n'
    "Coordinates must be normalized to [0.0, 1.0] (top-left [x1,y1], bottom-right [x2,y2]). "
    "If the object is NOT present in the image, set found=false and bbox_norm=[0,0,0,0]."
)


@dataclass
class GroundingResult:
    found: bool
    bbox_norm: tuple[float, float, float, float]
    color_hint: Optional[str]
    confidence: float
    notes: str
    provider: str
    frame_idx: int
    timestamp_ms: float
    latency_ms: float


def load_env_files() -> None:
    """Load key=value pairs from candidate/vision/.env or repo .env if not already set."""
    here = Path(__file__).resolve().parent
    candidates = [here / ".env", here.parents[1] / ".env"]
    for env_path in candidates:
        if not env_path.is_file():
            continue
        for raw_line in env_path.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, val = line.split("=", 1)
            key = key.strip()
            val = val.strip().strip('"').strip("'")
            if key and key not in os.environ:
                os.environ[key] = val


def _extract_json_object(text: str) -> dict[str, Any]:
    """Parse JSON even if wrapped in markdown code fences or <think> tags."""
    cleaned = re.sub(r"<think>.*?</think>", "", text, flags=re.DOTALL).strip()
    fence_match = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", cleaned, flags=re.DOTALL)
    if fence_match:
        cleaned = fence_match.group(1)
    else:
        brace_match = re.search(r"\{.*\}", cleaned, flags=re.DOTALL)
        if brace_match:
            cleaned = brace_match.group(0)
    return json.loads(cleaned)


def _clamp_bbox(bbox: Any) -> tuple[float, float, float, float]:
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
        return (0.0, 0.0, 0.0, 0.0)
    x1, y1, x2, y2 = [float(v) for v in bbox]
    # Handle [0..1000] coordinate convention if a VLM returns milli-normalized boxes
    if max(abs(x1), abs(y1), abs(x2), abs(y2)) > 1.5:
        x1, y1, x2, y2 = x1 / 1000.0, y1 / 1000.0, x2 / 1000.0, y2 / 1000.0
    x1 = max(0.0, min(1.0, x1))
    y1 = max(0.0, min(1.0, y1))
    x2 = max(0.0, min(1.0, x2))
    y2 = max(0.0, min(1.0, y2))
    if x2 <= x1 or y2 <= y1:
        return (0.0, 0.0, 0.0, 0.0)
    return (x1, y1, x2, y2)


# Prompt-aware HSV color ranges for offline/mock grounding
_COLOR_HSV_RANGES: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int]]]] = {
    "red": [((0, 135, 70), (7, 255, 255)), ((170, 130, 65), (180, 255, 255))],
    "orange": [((8, 130, 80), (22, 255, 255))],
    "yellow": [((22, 110, 80), (36, 255, 255))],
    "green": [((38, 80, 50), (85, 255, 255))],
    "cyan": [((85, 80, 60), (102, 255, 255))],
    "blue": [((102, 90, 50), (130, 255, 255))],
    "purple": [((130, 70, 50), (165, 255, 255))],
    "white": [((0, 0, 155), (180, 70, 255))],
    "silver": [((0, 0, 90), (180, 65, 230))],
    "gray": [((0, 0, 65), (180, 60, 200))],
    "black": [((0, 0, 0), (180, 80, 55))],
}


def _mock_ground_frame(frame: np.ndarray, prompt: str) -> dict[str, Any]:
    """
    Offline/mock grounding fallback:
      1. Uses VISION_MOCK_RESPONSE if provided.
      2. Otherwise locates the best matching color/salient foreground region matching prompt hints.
    """
    mock_override = os.environ.get("VISION_MOCK_RESPONSE", "").strip()
    if mock_override:
        return _extract_json_object(mock_override)

    h, w = frame.shape[:2]
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    lower_prompt = prompt.lower()

    matched_color: Optional[str] = None
    mask = np.zeros((h, w), dtype=np.uint8)
    for cname, ranges in _COLOR_HSV_RANGES.items():
        if re.search(rf"\b{re.escape(cname)}\b", lower_prompt):
            matched_color = cname
            for lo, hi in ranges:
                mask = cv2.bitwise_or(mask, cv2.inRange(hsv, np.array(lo), np.array(hi)))
            break

    if matched_color is None:
        # Generic foreground saliency fallback (non-background saturation + edge energy)
        sat = hsv[:, :, 1]
        _, mask = cv2.threshold(sat, 60, 255, cv2.THRESH_BINARY)

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    min_area = max(36, int(0.0008 * h * w))
    max_area = int(0.32 * h * w)
    best_idx = -1
    best_score = -1.0

    prefer_left = "left" in lower_prompt
    prefer_right = "right" in lower_prompt

    sat_chan = hsv[:, :, 1]
    for idx in range(1, num_labels):
        area = int(stats[idx, cv2.CC_STAT_AREA])
        if area < min_area or area > max_area:
            continue
        cx = float(centroids[idx][0]) / w
        bw_c = max(1, int(stats[idx, cv2.CC_STAT_WIDTH]))
        bh_c = max(1, int(stats[idx, cv2.CC_STAT_HEIGHT]))
        fill_ratio = area / float(bw_c * bh_c)
        mean_sat = float(np.mean(sat_chan[labels == idx])) / 255.0
        score = float(area) * (0.3 + mean_sat) * (0.4 + 0.6 * fill_ratio)
        if prefer_left:
            score *= max(0.2, 1.5 - cx)
        elif prefer_right:
            score *= max(0.2, 0.5 + cx)
        if score > best_score:
            best_score = score
            best_idx = idx

    if best_idx == -1:
        return {
            "found": False,
            "bbox_norm": [0.0, 0.0, 0.0, 0.0],
            "color_hint": matched_color,
            "confidence": 0.0,
            "notes": "mock-grounder: no matching region above min_area",
        }

    x = int(stats[best_idx, cv2.CC_STAT_LEFT])
    y = int(stats[best_idx, cv2.CC_STAT_TOP])
    bw = int(stats[best_idx, cv2.CC_STAT_WIDTH])
    bh = int(stats[best_idx, cv2.CC_STAT_HEIGHT])
    return {
        "found": True,
        "bbox_norm": [x / w, y / h, (x + bw) / w, (y + bh) / h],
        "color_hint": matched_color,
        "confidence": 0.90,
        "notes": f"mock-grounder ({matched_color or 'salient'})",
    }


class VisionGrounder:
    """Synchronous grounding client supporting OpenAI, Gemini, and Offline Mock modes."""

    def __init__(self) -> None:
        load_env_files()
        self.api_url = os.environ.get("VISION_API_URL", "https://api.openai.com/v1/chat/completions").strip()
        self.api_key = os.environ.get("VISION_API_KEY", "").strip()
        self.model = os.environ.get("VISION_MODEL", "gpt-4o-mini").strip()
        ssl_verify = os.environ.get("VISION_SSL_VERIFY", "true").strip().lower()
        self._ssl_ctx = ssl._create_unverified_context() if ssl_verify in {"0", "false", "no"} else None
        provider = os.environ.get("VISION_API_PROVIDER", "auto").strip().lower()

        if provider == "auto":
            if not self.api_key:
                self.provider = "mock"
            elif "generativelanguage.googleapis.com" in self.api_url or self.model.startswith("gemini"):
                self.provider = "gemini"
            else:
                self.provider = "openai"
        else:
            self.provider = provider

    def _encode_jpeg_b64(self, frame: np.ndarray, max_width: int = 512) -> str:
        h, w = frame.shape[:2]
        if w > max_width:
            scale = max_width / float(w)
            frame = cv2.resize(frame, (max_width, max(1, int(h * scale))), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
        if not ok:
            raise RuntimeError("Failed to JPEG-encode frame for VisionGrounder.")
        return base64.b64encode(buf.tobytes()).decode("ascii")

    def _call_openai(self, b64_img: str, prompt: str, timeout_s: float = 12.0) -> dict[str, Any]:
        payload = {
            "model": self.model,
            "temperature": 0.0,
            "max_tokens": 800,
            "messages": [
                {"role": "system", "content": GROUNDING_SYSTEM_PROMPT},
                {
                    "role": "user",
                    "content": [
                        {"type": "text", "text": f"Locate: {prompt}"},
                        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64_img}"}},
                    ],
                },
            ],
        }
        req = urllib.request.Request(
            self.api_url,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Authorization": f"Bearer {self.api_key}",
                "User-Agent": "atlas-vision/1.0",
            },
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=timeout_s, context=self._ssl_ctx) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        content = data["choices"][0]["message"]["content"]
        return _extract_json_object(content)

    def _call_gemini(self, b64_img: str, prompt: str, timeout_s: float = 12.0) -> dict[str, Any]:
        url = self.api_url
        if "generativelanguage.googleapis.com" not in url or f"models/{self.model}" not in url:
            url = f"https://generativelanguage.googleapis.com/v1beta/models/{self.model}:generateContent"

        payload = {
            "contents": [
                {
                    "parts": [
                        {"text": f"{GROUNDING_SYSTEM_PROMPT}\n\nTarget description: {prompt}"},
                        {"inline_data": {"mime_type": "image/jpeg", "data": b64_img}},
                    ]
                }
            ],
            "generationConfig": {
                "temperature": 0.0,
                "maxOutputTokens": 1024,
                "responseMimeType": "application/json",
                "thinkingConfig": {"thinkingBudget": 0},
            },
        }
        req = urllib.request.Request(
            url,
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "X-goog-api-key": self.api_key,
            },
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=timeout_s, context=self._ssl_ctx) as resp:
            data = json.loads(resp.read().decode("utf-8"))
        content = data["candidates"][0]["content"]["parts"][0]["text"]
        return _extract_json_object(content)

    def ground(self, frame: np.ndarray, prompt: str, frame_idx: int, timestamp_ms: float) -> GroundingResult:
        t0 = time.perf_counter()
        try:
            if self.provider == "mock":
                raw = _mock_ground_frame(frame, prompt)
            elif self.provider == "gemini":
                b64 = self._encode_jpeg_b64(frame)
                raw = self._call_gemini(b64, prompt)
            else:
                b64 = self._encode_jpeg_b64(frame)
                raw = self._call_openai(b64, prompt)
        except urllib.error.HTTPError as exc:
            latency_ms = (time.perf_counter() - t0) * 1000.0
            body = ""
            try:
                body = exc.read().decode("utf-8", errors="replace")[:300]
            except Exception:
                pass
            msg = f"grounder-http-{exc.code}: {exc.reason} | {body}"
            if self.provider != "mock":
                print(f"[VisionGrounder:{self.provider}] {msg}", flush=True)
            return GroundingResult(
                found=False,
                bbox_norm=(0.0, 0.0, 0.0, 0.0),
                color_hint=None,
                confidence=0.0,
                notes=msg,
                provider=self.provider,
                frame_idx=frame_idx,
                timestamp_ms=timestamp_ms,
                latency_ms=latency_ms,
            )
        except (urllib.error.URLError, TimeoutError, ValueError, KeyError, json.JSONDecodeError) as exc:
            latency_ms = (time.perf_counter() - t0) * 1000.0
            msg = f"grounder-error: {exc}"
            if self.provider != "mock":
                print(f"[VisionGrounder:{self.provider}] {msg}", flush=True)
            return GroundingResult(
                found=False,
                bbox_norm=(0.0, 0.0, 0.0, 0.0),
                color_hint=None,
                confidence=0.0,
                notes=msg,
                provider=self.provider,
                frame_idx=frame_idx,
                timestamp_ms=timestamp_ms,
                latency_ms=latency_ms,
            )

        latency_ms = (time.perf_counter() - t0) * 1000.0
        found = bool(raw.get("found", False))
        bbox_norm = _clamp_bbox(raw.get("bbox_norm")) if found else (0.0, 0.0, 0.0, 0.0)
        if bbox_norm == (0.0, 0.0, 0.0, 0.0):
            found = False

        if self.provider != "mock":
            print(
                f"[VisionGrounder:{self.provider}] frame={frame_idx} found={found} "
                f"bbox={[round(v, 3) for v in bbox_norm]} latency={latency_ms:.0f}ms",
                flush=True,
            )

        return GroundingResult(
            found=found,
            bbox_norm=bbox_norm,
            color_hint=raw.get("color_hint"),
            confidence=float(raw.get("confidence", 0.0)),
            notes=str(raw.get("notes", "")),
            provider=self.provider,
            frame_idx=frame_idx,
            timestamp_ms=timestamp_ms,
            latency_ms=latency_ms,
        )


class AsyncVisionGrounder:
    """Non-blocking background wrapper around VisionGrounder."""

    def __init__(self, grounder: Optional[VisionGrounder] = None, min_interval_s: float = 4.5) -> None:
        self.grounder = grounder or VisionGrounder()
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="vision-grounder")
        self._pending: Optional[Future[GroundingResult]] = None
        self._min_interval_s = 0.0 if self.grounder.provider == "mock" else min_interval_s
        self._last_submit_t: float = 0.0
        self._backoff_until_t: float = 0.0
        self._consecutive_rate_errors: int = 0

    @property
    def in_flight(self) -> bool:
        return self._pending is not None and not self._pending.done()

    def request_grounding(self, frame: np.ndarray, prompt: str, frame_idx: int, timestamp_ms: float) -> bool:
        """Submit a background grounding job if none is currently running."""
        if self.in_flight:
            return False
        now = time.perf_counter()
        if self._min_interval_s > 0 and (now < self._backoff_until_t or (now - self._last_submit_t) < self._min_interval_s):
            return False
        self._last_submit_t = now
        frame_copy = frame.copy()
        self._pending = self._executor.submit(
            self.grounder.ground, frame_copy, prompt, frame_idx, timestamp_ms
        )
        return True

    def poll_result(self) -> Optional[GroundingResult]:
        """Return completed GroundingResult immediately without blocking, else None."""
        if self._pending is None or not self._pending.done():
            return None
        fut = self._pending
        self._pending = None
        try:
            res = fut.result()
            if res.notes.startswith(("grounder-http-429", "grounder-http-503")):
                self._consecutive_rate_errors += 1
                wait_s = min(30.0, 5.0 * (2 ** (self._consecutive_rate_errors - 1)))
                self._backoff_until_t = time.perf_counter() + wait_s
            else:
                self._consecutive_rate_errors = 0
                self._backoff_until_t = 0.0
            return res
        except Exception as exc:  # pragma: no cover
            return GroundingResult(
                found=False,
                bbox_norm=(0.0, 0.0, 0.0, 0.0),
                color_hint=None,
                confidence=0.0,
                notes=f"async-grounder-error: {exc}",
                provider=self.grounder.provider,
                frame_idx=-1,
                timestamp_ms=0.0,
                latency_ms=0.0,
            )

    def close(self) -> None:
        self._executor.shutdown(wait=False)

