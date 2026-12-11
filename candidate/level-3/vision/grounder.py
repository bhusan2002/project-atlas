"""
Plain-English grounding: "where is <description> in this frame?" -> validated box or "not found".

Backends (chosen from environment, zero code edits):
  - ApiGrounder (VISION_API_URL / VISION_API_KEY / VISION_MODEL [/ VISION_API_FORMAT]):
      * OpenAI-compatible  POST {url}/chat/completions   (image as base64 data URL, JSON mode)
      * Gemini REST        POST {url}/models/{model}:generateContent (inline image, JSON mime type)
    Structured JSON reply (description, box_2d, box_norm, confidence, attributes) is VALIDATED;
    timeouts / HTTP errors are retried once and then reported as a failed grounding (never a crash).
    The API key is sent only in a request header and is redacted from every error message.
  - MockGrounder: OFFLINE stand-in for development/testing. Uses the HSV named-colour engine in
      colors.py (14 colours incl. dark/light shades, black/white/grey). It is NOT a VLM: prompts
      without a colour word (e.g. "a person's face") return "not found" and need the real API.
  - ManualGrounder: fixed box (e.g. pasted from a web chat) via --init-bbox.

AsyncGrounder wraps any backend in a single background worker thread: `submit()` returns
immediately and `poll()` returns a finished result if one is ready, so the frame loop NEVER waits.
"""
from __future__ import annotations

import base64
import json
import os
import re
import socket
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from colors import find_colour_object, parse_colour

GROUNDING_PROMPT = (
    "You are a precise visual grounding system. Find the single object that best matches this "
    "description: \"{description}\".\n"
    "Respond with ONLY a JSON object, no prose, using exactly this schema:\n"
    "{{\"found\": true|false, \"description\": \"what you found, short\", "
    "\"box_2d\": [ymin, xmin, ymax, xmax], "
    "\"box_norm\": {{\"x\": 0-1, \"y\": 0-1, \"w\": 0-1, \"h\": 0-1}}, "
    "\"confidence\": 0.0-1.0, "
    "\"attributes\": {{\"colour\": \"...\", \"shape\": \"...\", \"category\": \"...\"}}}}\n"
    "box_2d: integers 0-1000 normalized to image height (y) and width (x). box_norm: the same box as "
    "top-left x,y and width,height in 0-1. The box must tightly enclose only the described object. "
    "If the described object is NOT clearly visible, return {{\"found\": false, \"confidence\": 0}}. Never guess."
)

MIN_CONFIDENCE = float(os.environ.get("VISION_MIN_CONFIDENCE", "0.35"))


@dataclass
class GroundingResult:
    found: bool
    bbox_px: Optional[tuple[int, int, int, int]]  # x, y, w, h in the frame that was grounded
    confidence: float
    frame_ts_ms: float        # media timestamp of the frame that was sent
    latency_ms: float
    source: str
    raw: str = ""
    description: str = ""
    attributes: dict = field(default_factory=dict)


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


# --------------------------------------------------------------------------- response validation
def validate_response(text: str, w: int, h: int, min_conf: float = MIN_CONFIDENCE) -> dict:
    """
    Parse and validate a model reply. Returns
      {"found": bool, "bbox": (x,y,w,h) px | None, "confidence": float, "description": str,
       "attributes": dict, "error": str | None}
    Rules: JSON object required (prose / ``` fences tolerated); found must be true; box from box_2d
    (0-1000, or 0-1) or box_norm; coordinates in range, min<max, box >= 4 px and < 98% of the
    frame; confidence numeric and >= min_conf. Any violation -> found=False with an error reason.
    """
    out = {"found": False, "bbox": None, "confidence": 0.0, "description": "", "attributes": {}, "error": None}
    m = re.search(r"\{.*\}", text or "", re.S)
    if not m:
        out["error"] = "no JSON object in reply"
        return out
    try:
        data = json.loads(m.group(0))
    except json.JSONDecodeError as exc:
        out["error"] = f"invalid JSON: {exc.msg}"
        return out
    if not isinstance(data, dict):
        out["error"] = "reply is not a JSON object"
        return out
    try:
        conf = float(data.get("confidence", 0.8 if data.get("found") else 0.0) or 0.0)
    except (TypeError, ValueError):
        conf = 0.0
    out["confidence"] = max(0.0, min(1.0, conf))
    out["description"] = str(data.get("description") or data.get("label") or "")[:200]
    attrs = data.get("attributes")
    out["attributes"] = attrs if isinstance(attrs, dict) else {}
    if data.get("found") is not True and str(data.get("found")).lower() != "true":
        return out                                    # explicit "not found" (not an error)

    box = None
    b2 = data.get("box_2d") or data.get("bbox")
    if isinstance(b2, (list, tuple)) and len(b2) == 4:
        try:
            ymin, xmin, ymax, xmax = [float(v) for v in b2]
            scale = 1000.0 if max(ymin, xmin, ymax, xmax) > 1.5 else 1.0
            if min(ymin, xmin, ymax, xmax) < -0.01 * scale or max(ymin, xmin, ymax, xmax) > 1.01 * scale:
                out["error"] = "box_2d out of range"
                return out
            x0, x1 = sorted((xmin / scale * w, xmax / scale * w))
            y0, y1 = sorted((ymin / scale * h, ymax / scale * h))
            box = (x0, y0, x1, y1)
        except (TypeError, ValueError):
            box = None
    bn = data.get("box_norm")
    if box is None and isinstance(bn, dict):
        try:
            nx, ny, nw, nh = (float(bn[k]) for k in ("x", "y", "w", "h"))
            if not (0 <= nx <= 1 and 0 <= ny <= 1 and 0 < nw <= 1 and 0 < nh <= 1):
                out["error"] = "box_norm out of range"
                return out
            box = (nx * w, ny * h, (nx + nw) * w, (ny + nh) * h)
        except (KeyError, TypeError, ValueError):
            box = None
    if box is None:
        out["error"] = "found=true but no valid box"
        return out
    x0, y0 = max(0, int(round(box[0]))), max(0, int(round(box[1])))
    x1, y1 = min(w, int(round(box[2]))), min(h, int(round(box[3])))
    if x1 - x0 < 4 or y1 - y0 < 4:
        out["error"] = "box too small"
        return out
    if (x1 - x0) * (y1 - y0) > 0.98 * w * h:
        out["error"] = "box covers the whole frame"
        return out
    if out["confidence"] < min_conf:
        out["error"] = f"confidence {out['confidence']:.2f} below {min_conf}"
        return out
    out.update(found=True, bbox=(x0, y0, x1 - x0, y1 - y0))
    return out


def parse_box_response(text: str, w: int, h: int) -> tuple[bool, Optional[tuple[int, int, int, int]], float]:
    """Backward-compatible wrapper: (found, (x,y,w,h) px, confidence)."""
    v = validate_response(text, w, h, min_conf=0.0)
    return v["found"], v["bbox"], v["confidence"]


def redact(msg: str, secret: str) -> str:
    return msg.replace(secret, "***") if secret else msg


# --------------------------------------------------------------------------- backends
class ApiGrounder:
    """OpenAI-compatible or Gemini REST grounding, configured only from environment variables."""

    RETRYABLE = {408, 409, 429, 500, 502, 503, 504}

    def __init__(self) -> None:
        url, key = os.environ.get("VISION_API_URL", ""), os.environ.get("VISION_API_KEY", "")
        if not url or not key:
            raise RuntimeError("VISION_API_URL and VISION_API_KEY must be set (environment or candidate/vision/.env)")
        self.url = url.rstrip("/")
        self._key = key
        self.model = os.environ.get("VISION_MODEL", "")
        fmt = os.environ.get("VISION_API_FORMAT", "").lower()
        self.format = fmt or ("gemini" if "generativelanguage" in self.url else "openai")
        self.timeout = float(os.environ.get("VISION_API_TIMEOUT", "20"))
        self.retries = int(os.environ.get("VISION_API_RETRIES", "1"))
        self.json_mode = os.environ.get("VISION_JSON_MODE", "1") != "0"
        self.name = f"api:{self.format}:{self.model or 'default'}"
        self.last_meta: dict = {}

    def __repr__(self) -> str:          # never print the key
        return f"ApiGrounder(url={self.url!r}, model={self.model!r}, format={self.format!r}, key=***)"

    def _request(self, prompt: str, b64: str, json_mode: bool) -> str:
        if self.format == "gemini":
            url = f"{self.url}/models/{self.model}:generateContent"
            gen = {"temperature": 0}
            if json_mode:
                gen["responseMimeType"] = "application/json"
            body = {"contents": [{"parts": [{"text": prompt}, {"inline_data": {"mime_type": "image/jpeg", "data": b64}}]}],
                    "generationConfig": gen}
            headers = {"Content-Type": "application/json", "x-goog-api-key": self._key}
        else:
            url = self.url if self.url.endswith("/chat/completions") else f"{self.url}/chat/completions"
            body = {"model": self.model, "temperature": 0, "max_tokens": 400, "messages": [{"role": "user", "content": [
                {"type": "text", "text": prompt},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}}]}]}
            if json_mode:
                body["response_format"] = {"type": "json_object"}
            headers = {"Content-Type": "application/json", "Authorization": f"Bearer {self._key}"}
        req = urllib.request.Request(url, data=json.dumps(body).encode(), headers=headers, method="POST")
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            payload = json.loads(resp.read().decode())
        if self.format == "gemini":
            cands = payload.get("candidates") or []
            if not cands:
                raise ValueError(f"no candidates in reply (promptFeedback={payload.get('promptFeedback')})")
            return "".join(p.get("text", "") for p in cands[0].get("content", {}).get("parts", []))
        text = payload["choices"][0]["message"]["content"]
        if isinstance(text, list):
            text = "".join(part.get("text", "") for part in text)
        return text or ""

    def ground(self, frame: np.ndarray, description: str) -> tuple[bool, Optional[tuple], float, str]:
        h, w = frame.shape[:2]
        scale = 768.0 / max(h, w)
        small = cv2.resize(frame, (int(w * scale), int(h * scale))) if scale < 1 else frame
        _, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 85])
        b64 = base64.b64encode(jpg.tobytes()).decode()
        prompt = GROUNDING_PROMPT.format(description=description.replace('"', "'"))
        json_mode, attempt, last_err = self.json_mode, 0, None
        while attempt <= self.retries:
            try:
                text = self._request(prompt, b64, json_mode)
                v = validate_response(text, w, h)
                self.last_meta = {"description": v["description"], "attributes": v["attributes"], "error": v["error"]}
                return v["found"], v["bbox"], v["confidence"], text if not v["error"] else f"invalid: {v['error']} | {text[:200]}"
            except urllib.error.HTTPError as exc:
                detail = ""
                try:
                    detail = exc.read().decode(errors="replace")[:300]
                except Exception:
                    pass
                last_err = f"HTTP {exc.code}: {detail}"
                if exc.code == 400 and json_mode:     # endpoint may not support JSON mode: retry without
                    json_mode = False
                    continue
                if exc.code not in self.RETRYABLE:
                    break
            except (urllib.error.URLError, socket.timeout, TimeoutError, ConnectionError) as exc:
                last_err = f"{type(exc).__name__}: {exc}"
            except (ValueError, KeyError, IndexError, TypeError) as exc:
                last_err = f"bad reply: {type(exc).__name__}: {exc}"
            attempt += 1
            if attempt <= self.retries:
                time.sleep(0.5 * attempt)
        raise RuntimeError(redact(last_err or "unknown API error", self._key))


class MockGrounder:
    """Offline colour grounder (HSV named-colour engine) with simulated VLM latency. Not a VLM."""

    def __init__(self, latency_s: float = 0.8, min_area_frac: float = 0.0015) -> None:
        self.latency_s = latency_s
        self.min_area_frac = min_area_frac
        self.name = f"mock(latency={latency_s:.2f}s)"
        self.last_meta: dict = {}

    def ground(self, frame: np.ndarray, description: str) -> tuple[bool, Optional[tuple], float, str]:
        time.sleep(self.latency_s)  # runs on the worker thread: simulates a slow VLM call
        if parse_colour(description) is None:
            self.last_meta = {"description": "", "attributes": {}}
            return False, None, 0.0, "mock: no colour word in prompt (semantic prompts need the real API)"
        hit = find_colour_object(frame, description, self.min_area_frac)
        if hit is None:
            self.last_meta = {"description": "", "attributes": {}}
            return False, None, 0.0, "mock: not found"
        self.last_meta = {"description": f"{hit['colour']} object",
                          "attributes": {"colour": hit["colour"], "match": hit["tier"], "brightness_gain": hit["gain"]}}
        return True, hit["bbox"], hit["confidence"], f"mock: found ({hit['tier']} {hit['labels']})"


class ManualGrounder:
    """Fixed box from --init-bbox (e.g. pasted from a web-chat VLM answer)."""

    def __init__(self, bbox: tuple[int, int, int, int]) -> None:
        self.bbox = bbox
        self.name = "manual"
        self.one_shot = True
        self.coords = "original"   # box is in original (full-resolution) frame pixels
        self.last_meta: dict = {}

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
        self.latencies_ms: list[float] = []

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
        meta = {}
        try:
            found, box, conf, raw = self.backend.ground(frame, description)
            meta = getattr(self.backend, "last_meta", {}) or {}
        except Exception as exc:  # network/API errors must never crash the frame loop
            self.errors += 1
            found, box, conf, raw = False, None, 0.0, f"error: {exc}"
        lat = (time.perf_counter() - t0) * 1000
        self.latencies_ms.append(lat)
        return GroundingResult(found, box, conf, frame_ts_ms, lat, self.backend.name, raw,
                               meta.get("description", ""), meta.get("attributes", {}))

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
