#!/usr/bin/env python3
"""
Single CLI entry point.

  python runner.py --prompt "the red coffee mug" --video clip.mp4
  python runner.py --prompt "the person holding a backpack" --live 0            # webcam index
  python runner.py --prompt "the silver wrench" --live ./frames/                # frame directory
  python runner.py --prompt "..." --live http://host:8080/video                 # HTTP/RTSP stream

Grounding backend: real API if VISION_API_URL + VISION_API_KEY are set (env or .env), else the
offline mock. Force with --grounder {auto,api,mock}; or skip grounding with --init-bbox x y w h.

Outputs: out/tracks.jsonl (one JSON object per frame) and out/annotated.mp4 (overlay).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from grounder import make_backend  # noqa: E402
from pipeline import VisionPipeline  # noqa: E402

STATUS_COLOURS = {"TRACKING": (60, 200, 60), "REACQUIRING": (0, 190, 255), "LOST": (60, 60, 230)}
IMG_EXT = {".png", ".jpg", ".jpeg", ".bmp", ".webp"}


# ----------------------------------------------------------------------------- sources
def video_source(path: str):
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise SystemExit(f"cannot open video: {path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    i = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        pos = cap.get(cv2.CAP_PROP_POS_MSEC)
        yield frame, (pos if pos and pos > 0 else i * 1000.0 / fps), fps
        i += 1
    cap.release()


def live_source(spec: str, dir_fps: float):
    """Camera index, directory of frames (sorted, streamed one by one), or stream URL."""
    p = Path(spec)
    if p.is_dir():
        files = sorted(f for f in p.iterdir() if f.suffix.lower() in IMG_EXT)
        for i, f in enumerate(files):
            frame = cv2.imread(str(f))
            if frame is not None:
                yield frame, i * 1000.0 / dir_fps, dir_fps
        return
    cap = cv2.VideoCapture(int(spec) if spec.isdigit() else spec)
    if not cap.isOpened():
        raise SystemExit(f"cannot open live source: {spec}")
    t0 = time.perf_counter()
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield frame, (time.perf_counter() - t0) * 1000.0, None   # wall-clock timestamps
    finally:
        cap.release()


# ----------------------------------------------------------------------------- overlay
def annotate(frame: np.ndarray, mask, rec: dict, prompt: str) -> np.ndarray:
    out = frame.copy()
    colour = STATUS_COLOURS.get(rec["status"], (200, 200, 200))
    if mask is not None and rec["area_px"] > 0:
        overlay = out.copy()
        overlay[mask > 0] = (255, 80, 220)
        out = cv2.addWeighted(overlay, 0.45, out, 0.55, 0)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, contours, -1, (255, 255, 255), 2)
        x, y, w, h = rec["bbox"]
        cv2.rectangle(out, (x, y), (x + w, y + h), colour, 1)
        cx, cy = int(rec["centroid_px"][0]), int(rec["centroid_px"][1])
        cv2.drawMarker(out, (cx, cy), (0, 255, 255), cv2.MARKER_CROSS, 22, 2)
        th = math.radians(rec["orientation_deg"])
        L = 0.6 * max(w, h)
        tip = (int(cx + L * math.cos(th)), int(cy + L * math.sin(th)))
        cv2.arrowedLine(out, (cx, cy), tip, (0, 255, 255), 2, tipLength=0.2)
    badge = f"{rec['status']}"
    cv2.rectangle(out, (8, 8), (8 + 14 * len(badge) + 16, 40), colour, -1)
    cv2.putText(out, badge, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)
    fps_txt = f"FPS {rec['fps_instant']:.1f}  proc {rec['latency_ms']:.1f} ms"
    age = rec.get("vlm_sync_age_ms")
    vlm_txt = f"VLM age {age:.0f} ms" if age is not None else "VLM: waiting"
    if rec.get("vlm_busy"):
        vlm_txt += " (grounding...)"
    cv2.putText(out, fps_txt, (8, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    cv2.putText(out, vlm_txt, (8, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    if rec["area_px"] > 0:
        info = f"c=({rec['centroid_px'][0]:.0f},{rec['centroid_px'][1]:.0f}) theta={rec['orientation_deg']:.1f} area={rec['area_pct']:.2f}%"
        cv2.putText(out, info, (8, 106), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(out, f'"{prompt[:60]}"', (8, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return out


# ----------------------------------------------------------------------------- main
def run(args) -> dict:
    backend = make_backend(args.grounder, latency_s=args.mock_latency, init_bbox=args.init_bbox)
    pipe = VisionPipeline(backend, work_width=args.work_width, reground_period_ms=args.reground_ms)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    tracks = open(out_dir / "tracks.jsonl", "w")
    writer = None
    source = video_source(args.video) if args.video else live_source(args.live, args.dir_fps)
    print(f"[runner] grounder={backend.name} prompt={args.prompt!r}", file=sys.stderr)
    stats = {"frames": 0, "latency_ms": [], "status": {}}
    wall0 = time.perf_counter()
    first_ts = None
    last_g = None
    try:
        for frame, ts, src_fps in source:
            if args.realtime and src_fps:            # pace file/dir input like a live camera
                first_ts = ts if first_ts is None else first_ts
                lag = (ts - first_ts) / 1000.0 - (time.perf_counter() - wall0)
                if lag > 0:
                    time.sleep(lag)
            rec = pipe.process_frame(frame, ts, args.prompt)
            g = pipe.last_grounding
            if g is not None and g is not last_g:        # log every grounding answer (key is never in raw)
                last_g = g
                box = g.bbox_px if g.found else None
                print(f"[grounding] found={g.found} conf={g.confidence:.2f} box={box} {g.latency_ms:.0f} ms "
                      f"desc={g.description!r} reply={g.raw[:160]!r}", file=sys.stderr)
            tracks.write(json.dumps(rec) + "\n")
            stats["frames"] += 1
            stats["latency_ms"].append(rec["latency_ms"])
            stats["status"][rec["status"]] = stats["status"].get(rec["status"], 0) + 1
            if args.save_video or args.display:
                vis = annotate(frame, pipe.last_mask, rec, args.prompt)
                if args.save_video:
                    if writer is None:
                        h, w = vis.shape[:2]
                        writer = cv2.VideoWriter(str(out_dir / "annotated.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), src_fps or 30.0, (w, h))
                    writer.write(vis)
                if args.display:
                    cv2.imshow("vision", vis)
                    if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                        break
            if args.max_frames and stats["frames"] >= args.max_frames:
                break
    finally:
        tracks.close()
        if writer is not None:
            writer.release()
        pipe.close()
        if args.display:
            cv2.destroyAllWindows()
    lat = np.array(stats["latency_ms"] or [0.0])
    summary = {
        "frames": stats["frames"],
        "avg_latency_ms": round(float(lat.mean()), 3),
        "p95_latency_ms": round(float(np.percentile(lat, 95)), 3),
        "pipeline_fps_from_avg_latency": round(1000.0 / max(float(lat.mean()), 1e-6), 1),
        "status_counts": stats["status"],
        "grounding_requests": pipe.grounder.requests,
        "grounder": backend.name,
    }
    print(json.dumps(summary), file=sys.stderr)
    return summary


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Prompt-driven object segmentation & localization")
    ap.add_argument("--prompt", required=True, help="plain-English description of the target")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--video", help="video file path")
    src.add_argument("--live", help="camera index, frame directory, or stream URL")
    ap.add_argument("--grounder", default="auto", choices=["auto", "api", "mock"])
    ap.add_argument("--mock", dest="grounder", action="store_const", const="mock", help="shortcut for --grounder mock")
    ap.add_argument("--init-bbox", type=int, nargs=4, metavar=("X", "Y", "W", "H"), help="manual initial box (skips VLM)")
    ap.add_argument("--mock-latency", type=float, default=0.8, help="simulated grounding latency (s) for the mock")
    ap.add_argument("--work-width", type=int, default=640, help="processing width (frames are downscaled to this)")
    ap.add_argument("--reground-ms", type=float, default=4000.0, help="periodic re-grounding interval while tracking")
    ap.add_argument("--dir-fps", type=float, default=30.0, help="timestamp rate for frame directories")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parent / "out"))
    ap.add_argument("--no-video", dest="save_video", action="store_false", help="do not write annotated.mp4")
    ap.add_argument("--display", action="store_true", help="show a live preview window")
    ap.add_argument("--no-realtime", dest="realtime", action="store_false",
                    help="process file/dir input as fast as possible (default: pace at native frame rate, like a live feed)")
    ap.add_argument("--max-frames", type=int, default=0)
    return ap


if __name__ == "__main__":
    run(build_parser().parse_args())
