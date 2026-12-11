#!/usr/bin/env python3
"""
Live webcam colour tools (Mac camera = index 0).

  python colour_live.py detect --colour "dark blue"      # live detection: mask, bbox, centroid, confidence
  python colour_live.py detect --colour blue --track     # full pipeline (tracker + status) with the colour prompt
  python colour_live.py labels                           # per-pixel colour-label view (what the classifier sees)
  python colour_live.py calibrate --name "my mug"        # drag a box on the object, ENTER -> profile saved
  python colour_live.py sample --colour orange           # drag a box on an orange object -> samples/ (for tests)

Keys: q / ESC quit, c = (detect) calibrate current colour from a box, s = save sample (sample mode).
Calibrated profiles are saved to colour_profiles.json and reloaded automatically; use the profile
name in prompts, e.g. --colour "my mug" or runner.py --prompt "my mug".
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import colors  # noqa: E402

PALETTE = {"red": (40, 40, 230), "dark red": (20, 20, 120), "orange": (0, 140, 255), "yellow": (0, 230, 255),
           "green": (40, 180, 40), "light blue": (240, 200, 120), "blue": (255, 80, 0), "dark blue": (120, 20, 0),
           "purple": (150, 30, 130), "pink": (190, 120, 255), "white": (255, 255, 255), "black": (0, 0, 0),
           "grey": (128, 128, 128), "brown": (30, 75, 140)}


def open_camera(index: int, width: int, height: int):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        raise SystemExit(f"cannot open camera {index} (macOS: allow camera access for your terminal app)")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    return cap


def select_box(win: str, frame) -> tuple[int, int, int, int] | None:
    r = cv2.selectROI(win, frame, showCrosshair=True, fromCenter=False)
    return tuple(int(v) for v in r) if r[2] > 4 and r[3] > 4 else None


def calibrate_from(frame, box, name: str) -> dict:
    x, y, w, h = box
    hsv, _ = colors.preprocess(frame)
    inner = hsv[y + h // 6:y + h - h // 6, x + w // 6:x + w - w // 6]      # central region only
    prof = colors.make_profile(inner, name)
    path = colors.save_profile(prof)
    print(f"[calibrate] saved '{name}' -> {path}: median HSV {prof['median_hsv']}, H {prof['h']}, S {prof['s']}, V {prof['v']}"
          f"  (built-in label: {colors.describe_region(inner)['top3']})")
    return prof


def run_detect(args):
    cap = open_camera(args.camera, args.width, args.height)
    pipe = None
    if args.track:
        from grounder import MockGrounder
        from pipeline import VisionPipeline
        pipe = VisionPipeline(MockGrounder(latency_s=0.0))
    prompt = f"the {args.colour} object"
    if colors.parse_colour(prompt) is None:
        raise SystemExit(f"unknown colour '{args.colour}'. Built-in: {colors.COLOUR_NAMES}; profiles: {list(colors.PROFILES)}")
    win, last, t0 = "colour detect", None, time.perf_counter()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = time.perf_counter()
        if pipe:
            rec = pipe.process_frame(frame, (t - t0) * 1000, prompt)
            mask, status = pipe.last_mask, rec["status"]
            info = (f"{status} conf-gated tracker  area {rec['area_pct']:.2f}%  angle {rec['orientation_deg']}"
                    if rec["area_px"] else status)
            bbox, cen = rec["bbox"], rec["centroid_px"]
        else:
            hit = colors.find_colour_object(frame, prompt, predicted_xy=last)
            mask = hit["mask"] if hit else None
            bbox, cen = (hit["bbox"], hit["centroid"]) if hit else (None, None)
            last = cen
            info = (f"FOUND conf {hit['confidence']:.2f} colour-frac {hit['colour_fraction']:.2f} "
                    f"WB {hit['wb']} gain {hit['gain']}") if hit else "NOT FOUND / uncertain"
        dt = (time.perf_counter() - t) * 1000
        vis = frame.copy()
        if mask is not None and bbox:
            ov = vis.copy()
            ov[mask > 0] = (255, 0, 255)
            vis = cv2.addWeighted(ov, 0.45, vis, 0.55, 0)
            x, y, w, h = bbox
            cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.drawMarker(vis, (int(cen[0]), int(cen[1])), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)
        cv2.putText(vis, f"'{args.colour}'  {info}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.putText(vis, f"{dt:.1f} ms  ({1000 / max(dt, 1e-3):.0f} FPS)   q=quit  c=calibrate", (10, 54),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
        cv2.imshow(win, vis)
        k = cv2.waitKey(1) & 0xFF
        if k in (27, ord("q")):
            break
        if k == ord("c"):
            box = select_box(win, frame)
            if box:
                calibrate_from(frame, box, args.colour)
    cap.release()
    cv2.destroyAllWindows()
    if pipe:
        pipe.close()


def run_labels(args):
    cap = open_camera(args.camera, args.width, args.height)
    lut = np.zeros((256, 3), np.uint8)
    lut[0] = (60, 60, 60)
    for name, i in colors.LABEL_ID.items():
        lut[i] = PALETTE[name]
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        hsv, p = colors.preprocess(frame)
        lab = lut[colors.classify(hsv)]
        y = 20
        for name in colors.COLOUR_NAMES:
            cv2.rectangle(lab, (5, y - 12), (20, y + 2), PALETTE[name], -1)
            cv2.putText(lab, name, (25, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
            y += 18
        cv2.imshow("colour labels (left: camera, right: classification)", np.hstack([frame, lab]))
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            break
    cap.release()
    cv2.destroyAllWindows()


def run_select(args, mode: str):
    cap = open_camera(args.camera, args.width, args.height)
    win = f"{mode}: press SPACE to freeze, then drag a box and press ENTER (q quits)"
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        cv2.imshow(win, frame)
        k = cv2.waitKey(1) & 0xFF
        if k in (27, ord("q")):
            break
        if k in (ord(" "), ord("s")):
            box = select_box(win, frame)
            if not box:
                continue
            if mode == "calibrate":
                calibrate_from(frame, box, args.name)
            else:
                sdir = HERE / "samples"
                sdir.mkdir(exist_ok=True)
                stem = f"{args.colour.replace(' ', '_')}__{time.strftime('%Y%m%d_%H%M%S')}"
                cv2.imwrite(str(sdir / f"{stem}.png"), frame)
                (sdir / f"{stem}.json").write_text(json.dumps({"colour": args.colour, "roi": list(box)}))
                hsv, _ = colors.preprocess(frame)
                x, y, w, h = box
                print(f"[sample] saved samples/{stem}.png  true={args.colour}  classified={colors.describe_region(hsv[y:y + h, x:x + w])['top3']}")
    cap.release()
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["detect", "labels", "calibrate", "sample"])
    ap.add_argument("--colour", default="red")
    ap.add_argument("--name", help="profile name for calibrate")
    ap.add_argument("--track", action="store_true", help="detect via the full tracking pipeline")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    args = ap.parse_args()
    if args.mode == "detect":
        run_detect(args)
    elif args.mode == "labels":
        run_labels(args)
    elif args.mode == "calibrate":
        if not args.name:
            raise SystemExit("--name is required for calibrate")
        run_select(args, "calibrate")
    else:
        if args.colour not in colors.COLOUR_NAMES:
            raise SystemExit(f"--colour must be one of {colors.COLOUR_NAMES}")
        run_select(args, "sample")


if __name__ == "__main__":
    main()
