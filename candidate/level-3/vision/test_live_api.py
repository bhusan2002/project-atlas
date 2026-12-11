#!/usr/bin/env python3
"""
REAL vision-API grounding test. Runs only when VISION_API_URL and VISION_API_KEY are set
(environment or candidate/vision/.env); otherwise prints SKIPPED and exits 0.
Nothing here is mocked: every request goes to the configured model.

  python test_live_api.py                          # synthetic scene (face drawing, bottle, boxes)
  python test_live_api.py --image photo.jpg --prompt "a person's face" [--prompt "..."]

On the synthetic scene each prompt has a known ground-truth box (IoU >= 0.3 = correct), plus a
negative prompt ("a giraffe") that must come back found=false. Results -> out/live_api_report.json
(the API key is never printed or saved).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from grounder import ApiGrounder, load_dotenv  # noqa: E402


def iou(a, b):
    ix = max(0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    inter = ix * iy
    return inter / float(a[2] * a[3] + b[2] * b[3] - inter + 1e-9)


def synthetic_scene():
    img = np.full((480, 640, 3), (200, 205, 210), np.uint8)
    gt = {}
    # face (cartoon): skin ellipse, eyes, nose, mouth, hair
    cv2.ellipse(img, (140, 200), (70, 90), 0, 0, 360, (150, 190, 235), -1)
    cv2.ellipse(img, (140, 130), (72, 35), 0, 180, 360, (30, 40, 60), -1)
    for ex in (115, 165):
        cv2.circle(img, (ex, 185), 10, (255, 255, 255), -1)
        cv2.circle(img, (ex, 185), 5, (60, 40, 20), -1)
    cv2.line(img, (140, 195), (133, 225), (110, 140, 190), 3)
    cv2.ellipse(img, (140, 245), (25, 10), 0, 0, 180, (60, 60, 170), 3)
    gt["Find a person's face."] = (70, 95, 140, 195)
    # dark blue bottle
    cv2.rectangle(img, (300, 200), (350, 380), (100, 30, 10), -1)
    cv2.rectangle(img, (313, 160), (337, 200), (100, 30, 10), -1)
    cv2.rectangle(img, (310, 150), (340, 162), (40, 40, 40), -1)
    gt["Find the dark blue bottle."] = (300, 150, 51, 231)
    # orange rectangle
    cv2.rectangle(img, (430, 80), (590, 160), (0, 140, 255), -1)
    gt["Find the orange rectangular object."] = (430, 80, 161, 81)
    # red circle
    cv2.circle(img, (520, 330), 55, (30, 30, 220), -1)
    gt["Find the red object."] = (465, 275, 111, 111)
    gt["Find a giraffe."] = None
    return img, gt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image")
    ap.add_argument("--prompt", action="append")
    args = ap.parse_args()
    load_dotenv(HERE / ".env")
    if not (os.environ.get("VISION_API_URL") and os.environ.get("VISION_API_KEY")):
        print("SKIPPED: VISION_API_URL / VISION_API_KEY not set - no real API call was made.")
        return 0
    g = ApiGrounder()
    print(f"[live] backend={g.name} url={g.url} (key hidden)")
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f"cannot read {args.image}")
        cases = {p: "n/a" for p in (args.prompt or ["Find a person's face."])}
    else:
        img, cases = synthetic_scene()
    rows, ok_all = [], True
    for prompt, truth in cases.items():
        t0 = time.perf_counter()
        try:
            found, box, conf, raw = g.ground(img, prompt)
            err = None
        except Exception as exc:          # message is already key-redacted
            found, box, conf, raw, err = False, None, 0.0, "", str(exc)
        lat = (time.perf_counter() - t0) * 1000
        if truth == "n/a":
            verdict = "n/a (no ground truth)"
        elif truth is None:
            verdict = "PASS" if (not found and err is None) else "FAIL"
        else:
            verdict = "PASS" if found and iou(box, truth) >= 0.3 else "FAIL"
        ok_all &= verdict != "FAIL"
        row = {"prompt": prompt, "found": found, "bbox": box, "confidence": conf, "latency_ms": round(lat, 1),
               "iou": round(iou(box, truth), 3) if (found and truth not in (None, "n/a")) else None,
               "verdict": verdict, "error": err, "meta": g.last_meta, "raw": raw[:300]}
        rows.append(row)
        print(f"  [{verdict}] {prompt!r}: found={found} box={box} conf={conf:.2f} iou={row['iou']} {lat:.0f} ms {err or ''}")
    (HERE / "out").mkdir(exist_ok=True)
    (HERE / "out" / "live_api_report.json").write_text(json.dumps({"backend": g.name, "results": rows}, indent=2))
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
