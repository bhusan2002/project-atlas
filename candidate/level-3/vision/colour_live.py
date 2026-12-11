#!/usr/bin/env python3
"""
Live webcam colour tools (Mac camera = index 0).

  python colour_live.py all                              # label EVERY colour region in view (contour + name)
  python colour_live.py all --only "red,dark blue"       # only those colours
  python colour_live.py detect --colour "dark blue"      # live detection: mask, bbox, centroid, confidence
  python colour_live.py detect --colour blue --track     # full pipeline (tracker + status) with the colour prompt
  python colour_live.py labels                           # per-pixel colour-label view (what the classifier sees)
  python colour_live.py calibrate --name "my mug"        # drag a box on the object with the mouse -> profile saved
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


def detect_all(frame, min_area_frac: float = 0.004, work_w: int = 640) -> list[dict]:
    """Every colour region in the frame: classify once, then connected components per colour."""
    H, W = frame.shape[:2]
    sc = min(1.0, work_w / W)
    small = cv2.resize(frame, (int(W * sc), int(H * sc)), interpolation=cv2.INTER_AREA) if sc < 1 else frame
    hsv, _ = colors.preprocess(small)
    labels = colors.classify(hsv)
    h, w = labels.shape
    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    out = []
    for name, lid in colors.LABEL_ID.items():
        m = np.where(labels == lid, 255, 0).astype(np.uint8)
        m = cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, k_open), cv2.MORPH_CLOSE, k_close)
        n, lab, stats, cents = cv2.connectedComponentsWithStats(m, connectivity=8)
        for i in range(1, n):
            x, y, bw, bh, area = stats[i]
            if area < min_area_frac * h * w:
                continue
            cnts, _ = cv2.findContours(np.where(lab == i, 255, 0).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            c = (max(cnts, key=cv2.contourArea).astype(np.float32) / sc).astype(np.int32)
            out.append({"colour": name, "bbox": (int(x / sc), int(y / sc), int(bw / sc), int(bh / sc)),
                        "centroid": (float(cents[i][0] / sc), float(cents[i][1] / sc)),
                        "area_pct": round(100.0 * area / (h * w), 2), "contour": c})
    return sorted(out, key=lambda r: -r["area_pct"])


def draw_all(frame, regions, only=None):
    vis = frame.copy()
    for r in regions:
        if only and r["colour"] not in only:
            continue
        col = PALETTE[r["colour"]]
        edge = (255, 255, 255) if sum(col) < 200 else (0, 0, 0)
        cv2.drawContours(vis, [r["contour"]], -1, edge, 3)
        cv2.drawContours(vis, [r["contour"]], -1, col, 2)
        cx, cy = int(r["centroid"][0]), int(r["centroid"][1])
        txt = f"{r['colour']} {r['area_pct']:.1f}%"
        (tw, th), _ = cv2.getTextSize(txt, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        cv2.rectangle(vis, (cx - 4, cy - th - 8), (cx + tw + 4, cy + 4), (0, 0, 0), -1)
        cv2.putText(vis, txt, (cx, cy - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    return vis


def run_all(args):
    cap = open_camera(args.camera, args.width, args.height)
    only = [c.strip() for c in args.only.split(",")] if args.only else None
    print("[all] showing every colour region (q quits). Filter with --only \"red,blue\"")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t = time.perf_counter()
        regions = detect_all(frame, args.min_area / 100.0)
        dt = (time.perf_counter() - t) * 1000
        vis = draw_all(frame, regions, only)
        cv2.putText(vis, f"{len(regions)} colour regions  {dt:.1f} ms ({1000 / max(dt, 1e-3):.0f} FPS)  q=quit",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow("all colours", vis)
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            break
    cap.release()
    cv2.destroyAllWindows()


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
    """Live video; DRAG A BOX WITH THE MOUSE on the object -> saved on mouse release (no keys needed)."""
    cap = open_camera(args.camera, args.width, args.height)
    win = f"{mode}: drag a box on the object with the mouse (q = quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    st = {"p0": None, "p1": None, "frame": None, "done": None}

    def on_mouse(event, x, y, flags, _):
        if event == cv2.EVENT_LBUTTONDOWN:
            st["p0"], st["p1"], st["frame"] = (x, y), (x, y), st["live"].copy()   # freeze this frame
        elif event == cv2.EVENT_MOUSEMOVE and st["p0"] is not None:
            st["p1"] = (x, y)
        elif event == cv2.EVENT_LBUTTONUP and st["p0"] is not None:
            (x0, y0), (x1, y1) = st["p0"], (x, y)
            st["done"] = (min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0))
            st["p0"] = None

    cv2.setMouseCallback(win, on_mouse)
    print(f"[{mode}] camera open. In the video window: press the mouse on the object, drag a box, release. q quits.")
    saved = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            print("[error] camera returned no frame")
            break
        st["live"] = frame
        vis = (st["frame"] if st["p0"] is not None else frame).copy()
        if st["p0"] is not None:
            cv2.rectangle(vis, st["p0"], st["p1"], (0, 255, 0), 2)
        cv2.putText(vis, f"drag a box on the object  (saved: {saved})  q = quit", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(win, vis)
        if st["done"] is not None:
            box, snap, st["done"] = st["done"], st["frame"], None
            if box[2] < 8 or box[3] < 8:
                print(f"[{mode}] box too small {box} - drag a bigger box")
            elif mode == "calibrate":
                calibrate_from(snap, box, args.name)
                saved += 1
            else:
                sdir = HERE / "samples"
                sdir.mkdir(exist_ok=True)
                stem = f"{args.colour.replace(' ', '_')}__{time.strftime('%Y%m%d_%H%M%S')}_{saved}"
                cv2.imwrite(str(sdir / f"{stem}.png"), snap)
                (sdir / f"{stem}.json").write_text(json.dumps({"colour": args.colour, "roi": list(box)}))
                hsv, _ = colors.preprocess(snap)
                x, y, w, h = box
                print(f"[sample] saved {sdir / stem}.png  roi={box}  true={args.colour}  "
                      f"classified as {colors.describe_region(hsv[y:y + h, x:x + w])['top3']}")
                saved += 1
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            break
    print(f"[{mode}] done, {saved} saved")
    cap.release()
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["all", "detect", "labels", "calibrate", "sample"])
    ap.add_argument("--only", help='all mode: comma-separated colours to show, e.g. "red,dark blue"')
    ap.add_argument("--min-area", type=float, default=0.4, help="all mode: minimum region size, %% of frame")
    ap.add_argument("--colour", default="red")
    ap.add_argument("--name", help="profile name for calibrate")
    ap.add_argument("--track", action="store_true", help="detect via the full tracking pipeline")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    args = ap.parse_args()
    if args.mode == "all":
        run_all(args)
    elif args.mode == "detect":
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
