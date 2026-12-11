"""
Plain-English grounding: "the red mug near the left edge" -> bounding box on a frame.

VisionGrounder  - pluggable backends, configured ONLY from environment / .env:
                    VISION_API_URL, VISION_API_KEY, VISION_MODEL  (+ optional VISION_API_FORMAT)
                  * "openai": any OpenAI-compatible /chat/completions endpoint with image input
                  * "gemini": Google Generative Language generateContent REST API
                  * "mock"  : offline - colour-word heuristic or a pasted JSON answer file
AsyncGrounder   - runs grounding + initial mask extraction in a background thread so the
                  fast frame loop never waits on the network.
"""

from __future__ import annotations

import base64
import json
import os
import re
import threading
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

import cv2
import numpy as np

GROUNDING_PROMPT = """You are a precise visual grounding system.
Find the single object that best matches this description: "{description}"
Return ONLY a JSON object, no prose, no markdown:
{{"found": true|false, "bbox_norm": [x_min, y_min, x_max, y_max], "confidence": 0.0-1.0, "label": "short name"}}
Rules: bbox_norm uses normalized image coordinates in [0,1] with (0,0) = top-left.
The box must tightly enclose only the described object. If the object is not clearly
visible in this image, return {{"found": false, "bbox_norm": null, "confidence": 0.0, "label": ""}}.
Do not guess."""


# ----------------------------------------------------------------------------- utils
def load_dotenv(path: Optional[Path] = None) -> None:
    """Minimal .env loader (no dependency). Existing environment variables win."""
    for p in [path] if path else [Path.cwd() / ".env", Path(__file__).resolve().parent / ".env"]:
        if p and p.is_file():
            for line in p.read_text(encoding="utf-8").splitlines():
                line = line.strip()
                if not line or line.startswith("#") or "=" not in line:
                    continue
                k, v = line.split("=", 1)
                os.environ.setdefault(k.strip(), v.strip().strip('"').strip("'"))


def parse_grounding_json(text: str) -> Dict:
    """Extract the grounding JSON from a model reply (tolerates code fences / extra prose,
    and Gemini-style box_2d [ymin, xmin, ymax, xmax] on a 0-1000 scale)."""
    m = re.search(r"\{.*\}", text or "", re.S)
    if not m:
        return {"found": False, "bbox_norm": None, "confidence": 0.0, "error": "no JSON in reply"}
    try:
        d = json.loads(m.group(0))
    except json.JSONDecodeError as exc:
        return {"found": False, "bbox_norm": None, "confidence": 0.0, "error": f"bad JSON: {exc}"}
    box = d.get("bbox_norm") or d.get("bbox")
    if box is None and d.get("box_2d"):
        y0, x0, y1, x1 = [float(v) / 1000.0 for v in d["box_2d"]]
        box = [x0, y0, x1, y1]
    if box is not None:
        box = [float(v) for v in box]
        if max(box) > 1.5:  # model answered in 0-1000 or pixels; caller rescales pixels
            box = [v / 1000.0 for v in box] if max(box) <= 1000 else box
        x0, y0, x1, y1 = box
        box = [max(0.0, min(x0, x1)), max(0.0, min(y0, y1)), min(1.0, max(x0, x1)), min(1.0, max(y0, y1))]
        if box[2] - box[0] < 1e-3 or box[3] - box[1] < 1e-3:
            box = None
    found = bool(d.get("found", box is not None)) and box is not None
    return {"found": found, "bbox_norm": box if found else None,
            "confidence": float(d.get("confidence", 0.5 if found else 0.0) or 0.0),
            "label": d.get("label", "")}


def encode_jpeg_b64(frame: np.ndarray, max_side: int = 768) -> str:
    h, w = frame.shape[:2]
    s = min(1.0, max_side / max(h, w))
    if s < 1.0:
        frame = cv2.resize(frame, (int(w * s), int(h * s)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return base64.b64encode(buf.tobytes()).decode("ascii")


# ------------------------------------------------------------------------ backends
COLOR_HUES = {  # OpenCV hue ranges (0-179) for the offline mock
    "red": [(0, 10), (170, 179)], "orange": [(10, 22)], "yellow": [(22, 35)],
    "green": [(35, 85)], "cyan": [(85, 100)], "blue": [(100, 130)],
    "purple": [(130, 150)], "violet": [(130, 150)], "pink": [(150, 170)], "magenta": [(145, 170)],
}


class VisionGrounder:
    """Synchronous grounding call. Backend chosen from env unless overridden."""

    def __init__(self, backend: Optional[str] = None, mock_json: Optional[str] = None,
                 mock_latency_s: float = 0.6, timeout_s: float = 30.0) -> None:
        load_dotenv()
        self.url = os.environ.get("VISION_API_URL", "").strip()
        self.key = os.environ.get("VISION_API_KEY", "").strip()
        self.model = os.environ.get("VISION_MODEL", "").strip()
        fmt = os.environ.get("VISION_API_FORMAT", "").strip().lower()
        if backend:
            self.backend = backend
        elif mock_json:
            self.backend = "mock"
        elif self.url and self.key:
            self.backend = fmt or ("gemini" if "generativelanguage" in self.url else "openai")
        else:
            self.backend = "mock"
        self.mock_json = mock_json
        self.mock_box_used = False
        self.mock_latency_s = mock_latency_s
        self.timeout_s = timeout_s

    def describe(self) -> str:
        if self.backend == "mock":
            return f"mock ({'pasted JSON ' + self.mock_json if self.mock_json else 'offline colour heuristic'})"
        return f"{self.backend} model={self.model or '?'} url={self.url}"

    def ground(self, frame: np.ndarray, description: str) -> Dict:
        t0 = time.time()
        try:
            if self.backend == "mock":
                res = self._mock(frame, description)
            elif self.backend == "gemini":
                res = self._gemini(frame, description)
            else:
                res = self._openai(frame, description)
        except Exception as exc:  # network / quota errors must never kill the loop
            res = {"found": False, "bbox_norm": None, "confidence": 0.0, "error": f"{type(exc).__name__}: {exc}"}
        res["latency_ms"] = round((time.time() - t0) * 1000, 1)
        res["backend"] = self.backend
        return res

    # -- real APIs -----------------------------------------------------------------
    def _post(self, url: str, payload: Dict, headers: Dict) -> Dict:
        req = urllib.request.Request(url, data=json.dumps(payload).encode("utf-8"),
                                     headers={"Content-Type": "application/json", **headers}, method="POST")
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def _openai(self, frame, description) -> Dict:
        url = self.url.rstrip("/")
        if not url.endswith("/chat/completions"):
            url += "/chat/completions"
        payload = {
            "model": self.model or "gpt-4o-mini",
            "temperature": 0,
            "max_tokens": 200,
            "messages": [{"role": "user", "content": [
                {"type": "text", "text": GROUNDING_PROMPT.format(description=description)},
                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{encode_jpeg_b64(frame)}"}},
            ]}],
        }
        data = self._post(url, payload, {"Authorization": f"Bearer {self.key}"})
        return parse_grounding_json(data["choices"][0]["message"]["content"])

    def _gemini(self, frame, description) -> Dict:
        url = self.url.rstrip("/")
        if ":generateContent" not in url:
            url = f"{url}/models/{self.model or 'gemini-2.0-flash'}:generateContent"
        payload = {
            "contents": [{"parts": [
                {"text": GROUNDING_PROMPT.format(description=description)},
                {"inline_data": {"mime_type": "image/jpeg", "data": encode_jpeg_b64(frame)}},
            ]}],
            "generationConfig": {"temperature": 0, "responseMimeType": "application/json"},
        }
        data = self._post(url, payload, {"x-goog-api-key": self.key})
        text = "".join(p.get("text", "") for p in data["candidates"][0]["content"]["parts"])
        return parse_grounding_json(text)

    # -- offline mock ----------------------------------------------------------------
    def _mock(self, frame, description) -> Dict:
        time.sleep(self.mock_latency_s)  # simulate a slow VLM so non-blocking design is exercised
        if self.mock_json:
            # A pasted/picked answer describes ONE frame (the first). Re-using it on later
            # keyframes would drag the tracker back to a stale position, so after the first
            # call the mock answers "skip" (no new information) and the local tracker leads.
            if self.mock_box_used:
                return {"found": False, "skip": True, "bbox_norm": None, "confidence": 0.0}
            self.mock_box_used = True
            return parse_grounding_json(Path(self.mock_json).read_text(encoding="utf-8"))
        words = re.findall(r"[a-z]+", description.lower())
        ranges = [r for w in words if w in COLOR_HUES for r in COLOR_HUES[w]]
        if not ranges:
            return {"found": False, "bbox_norm": None, "confidence": 0.0,
                    "error": "mock mode needs a colour word (or --mock-json); use a real API for other prompts"}
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = np.zeros(frame.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, (lo, 90, 60), (hi, 255, 255))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        n, _, stats, _ = cv2.connectedComponentsWithStats(mask)
        if n <= 1:
            return {"found": False, "bbox_norm": None, "confidence": 0.0, "label": ""}
        i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        x, y, w, h, area = stats[i]
        H, W = mask.shape
        if area < 0.0005 * H * W:
            return {"found": False, "bbox_norm": None, "confidence": 0.0, "label": ""}
        return {"found": True, "bbox_norm": [x / W, y / H, (x + w) / W, (y + h) / H],
                "confidence": 0.9, "label": " ".join(words[-2:])}


# ------------------------------------------------------------------------ async
@dataclass
class GroundingJob:
    frame: np.ndarray
    description: str
    frame_idx: int
    timestamp_ms: float
    reason: str


@dataclass
class GroundingResult:
    job: GroundingJob
    response: Dict
    extra: Dict = field(default_factory=dict)  # e.g. initial mask/appearance model from postprocess


class AsyncGrounder:
    """One background worker, at most one request in flight. submit() never blocks;
    poll() returns the newest finished result (or None)."""

    def __init__(self, grounder: VisionGrounder,
                 postprocess: Optional[Callable[[GroundingJob, Dict], Dict]] = None) -> None:
        self.g = grounder
        self.postprocess = postprocess
        self._lock = threading.Lock()
        self._pending: Optional[GroundingJob] = None
        self._result: Optional[GroundingResult] = None
        self._busy = False
        self._wake = threading.Event()
        self._stop = False
        self.history: List[Dict] = []
        self._t = threading.Thread(target=self._run, name="vlm-grounder", daemon=True)
        self._t.start()

    @property
    def busy(self) -> bool:
        with self._lock:
            return self._busy or self._pending is not None

    def submit(self, job: GroundingJob) -> bool:
        with self._lock:
            if self._busy or self._pending is not None:
                return False
            self._pending = job
        self._wake.set()
        return True

    def poll(self) -> Optional[GroundingResult]:
        with self._lock:
            r, self._result = self._result, None
            return r

    def close(self) -> None:
        self._stop = True
        self._wake.set()

    def _run(self) -> None:
        while not self._stop:
            self._wake.wait(0.1)
            self._wake.clear()
            with self._lock:
                job, self._pending = self._pending, None
                if job is None:
                    continue
                self._busy = True
            resp = self.g.ground(job.frame, job.description)
            extra = {}
            if self.postprocess and resp.get("found"):
                try:
                    extra = self.postprocess(job, resp) or {}
                except Exception as exc:
                    extra = {"error": f"postprocess: {exc}"}
            self.history.append({"frame_idx": job.frame_idx, "reason": job.reason,
                                 **{k: v for k, v in resp.items() if k != "raw"}})
            with self._lock:
                self._result = GroundingResult(job, resp, extra)
                self._busy = False
