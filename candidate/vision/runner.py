"""
CLI runner for Level 3 Live Prompt-Driven Object Segmentation & Localization.
Supports both `--video <path.mp4>` and `--live <camera_idx|frame_dir>`.
"""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path
from typing import Iterator, Tuple

import cv2
import numpy as np

from grounder import VisionGrounder
from segmenter_tracker import SegmenterTracker


def iter_video_frames(video_path: str) -> Iterator[Tuple[np.ndarray, float]]:
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open video: {video_path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    idx = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        yield frame, (idx * 1000.0 / fps)
        idx += 1
    cap.release()


def iter_live_frames(source: str) -> Iterator[Tuple[np.ndarray, float]]:
    if os.path.isdir(source):
        files = sorted(
            f for f in os.listdir(source) if f.lower().endswith((".png", ".jpg", ".jpeg"))
        )
        t0 = time.perf_counter()
        for f in files:
            frame = cv2.imread(os.path.join(source, f))
            if frame is not None:
                yield frame, (time.perf_counter() - t0) * 1000.0
    else:
        cam_idx = int(source) if source.isdigit() else source
        cap = cv2.VideoCapture(cam_idx)
        if not cap.isOpened():
            raise RuntimeError(f"Failed to open live source: {source}")
        t0 = time.perf_counter()
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield frame, (time.perf_counter() - t0) * 1000.0
        cap.release()


def run_pipeline(
    prompt: str,
    video_path: str | None = None,
    live_source: str | None = None,
    out_dir: str = "candidate/vision/out",
    offline: bool | None = None,
) -> dict:
    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    tracks_path = out_path / "tracks.jsonl"
    annotated_path = out_path / "annotated.mp4"

    grounder = VisionGrounder(offline=offline)
    tracker = SegmenterTracker(grounder=grounder)

    frames = (
        iter_video_frames(video_path)
        if video_path
        else iter_live_frames(live_source or "0")
    )

    writer = None
    count = 0
    with open(tracks_path, "w", encoding="utf-8") as f_out:
        for frame, ts_ms in frames:
            rec = tracker.process_frame(frame, ts_ms, prompt)
            f_out.write(json.dumps(rec) + "\n")
            vis = tracker.draw_overlay(frame, rec)
            if writer is None:
                h, w = vis.shape[:2]
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                writer = cv2.VideoWriter(str(annotated_path), fourcc, 30.0, (w, h))
            writer.write(vis)
            count += 1

    if writer is not None:
        writer.release()

    return {
        "frames": count,
        "tracks_jsonl": str(tracks_path),
        "annotated_mp4": str(annotated_path),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Level 3 Prompt-Driven Vision Pipeline")
    parser.add_argument("--prompt", required=True, help="Plain-English object description")
    parser.add_argument("--video", help="Path to input video file")
    parser.add_argument("--live", help="Camera index (e.g. 0) or frame directory")
    parser.add_argument("--out-dir", default="candidate/vision/out", help="Output directory")
    parser.add_argument("--offline", action="store_true", help="Force offline mock grounder")
    args = parser.parse_args()

    if not args.video and not args.live:
        parser.error("Provide either --video or --live")

    summary = run_pipeline(
        prompt=args.prompt,
        video_path=args.video,
        live_source=args.live,
        out_dir=args.out_dir,
        offline=True if args.offline else None,
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
