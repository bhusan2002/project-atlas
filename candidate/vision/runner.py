"""
Dual-Mode Runner & Core API for Level 3 Vision Pipeline.

Supports:
  - Video file mode: `--video path/to/video.mp4`
  - Live stream mode: `--live 0` (webcam), `--live path/to/frame_dir`, or `--live http://...`
  - Programmatic API: `process_frame(frame, timestamp_ms, description)`
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Iterator, Optional

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from grounder import AsyncVisionGrounder, VisionGrounder  # noqa: E402
from segmenter_tracker import SegmenterTracker, annotate_frame  # noqa: E402


class VisionPipeline:
    """Stateful pipeline exposing `process_frame(frame, timestamp, description)`."""

    def __init__(self, keyframe_interval: Optional[int] = None) -> None:
        vg = VisionGrounder()
        if keyframe_interval is None:
            keyframe_interval = 45 if vg.provider == "mock" else 300
        self.grounder = AsyncVisionGrounder(vg)
        self.tracker = SegmenterTracker(grounder=self.grounder, keyframe_interval=keyframe_interval)

    def process_frame(self, frame: np.ndarray, timestamp_ms: float, description: str) -> dict:
        t0 = time.perf_counter()
        record, mask = self.tracker.process_frame(frame, timestamp_ms, description)
        dt_ms = max(1e-3, (time.perf_counter() - t0) * 1000.0)
        record["fps_instant"] = round(1000.0 / dt_ms, 2)
        record["latency_ms"] = round(dt_ms, 3)
        return {"record": record, "mask": mask}

    def close(self) -> None:
        self.grounder.close()


_DEFAULT_PIPELINE: Optional[VisionPipeline] = None


def process_frame(frame: np.ndarray, timestamp_ms: float, description: str) -> dict:
    """Top-level functional API matching the Level 3 specification."""
    global _DEFAULT_PIPELINE
    if _DEFAULT_PIPELINE is None:
        _DEFAULT_PIPELINE = VisionPipeline()
    return _DEFAULT_PIPELINE.process_frame(frame, timestamp_ms, description)


def _iter_video_frames(video_path: Path) -> Iterator[tuple[np.ndarray, float, float]]:
    cap = cv2.VideoCapture(str(video_path))
    if not cap.isOpened():
        raise FileNotFoundError(f"Cannot open video file: {video_path}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    idx = 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            ts_ms = (idx * 1000.0) / fps
            yield frame, ts_ms, fps
            idx += 1
    finally:
        cap.release()


def _iter_live_frames(source: str, max_frames: int = 0) -> Iterator[tuple[np.ndarray, float, float]]:
    path = Path(source)
    if path.is_dir():
        exts = {".png", ".jpg", ".jpeg", ".bmp", ".webp"}
        files = sorted([p for p in path.iterdir() if p.suffix.lower() in exts])
        if not files:
            raise FileNotFoundError(f"No image frames found in directory: {path}")
        fps = 30.0
        for idx, fpath in enumerate(files):
            if max_frames > 0 and idx >= max_frames:
                break
            frame = cv2.imread(str(fpath))
            if frame is None:
                continue
            yield frame, (idx * 1000.0) / fps, fps
        return

    cap_source: int | str = int(source) if source.isdigit() else source
    cap = cv2.VideoCapture(cap_source)
    if (not cap.isOpened()) and isinstance(cap_source, int) and sys.platform.startswith("win"):
        cap.release()
        cap = cv2.VideoCapture(cap_source, cv2.CAP_DSHOW)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open live source: {source}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    t_start = time.perf_counter()
    idx = 0
    try:
        while True:
            if max_frames > 0 and idx >= max_frames:
                break
            ok, frame = cap.read()
            if not ok:
                break
            ts_ms = (time.perf_counter() - t_start) * 1000.0
            yield frame, ts_ms, fps
            idx += 1
    finally:
        cap.release()


def run_pipeline(
    prompt: str,
    video: Optional[str] = None,
    live: Optional[str] = None,
    out_dir: Path = THIS_DIR / "out",
    show: bool = False,
    max_frames: int = 0,
    max_dim: int = 960,
) -> dict:
    if not video and not live:
        raise ValueError("Specify either --video <file> or --live <camera|frame_dir|stream>.")

    out_dir.mkdir(parents=True, exist_ok=True)
    tracks_path = out_dir / "tracks.jsonl"
    annotated_path = out_dir / "annotated.mp4"

    pipeline = VisionPipeline()
    writer: Optional[cv2.VideoWriter] = None
    frame_iter = _iter_video_frames(Path(video)) if video else _iter_live_frames(str(live), max_frames=max_frames)

    latencies_ms: list[float] = []
    status_counts: dict[str, int] = {}

    try:
        win_initialized = False
        if show:
            cv2.namedWindow("ATLAS Level 3 Vision", cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)

        with tracks_path.open("w", encoding="utf-8") as f_out:
            for idx, (frame, ts_ms, source_fps) in enumerate(frame_iter):
                if max_frames > 0 and idx >= max_frames:
                    break
                if max_dim > 0:
                    fh, fw = frame.shape[:2]
                    if max(fh, fw) > max_dim:
                        scale = max_dim / float(max(fh, fw))
                        frame = cv2.resize(
                            frame,
                            (max(1, int(round(fw * scale))), max(1, int(round(fh * scale)))),
                            interpolation=cv2.INTER_AREA,
                        )
                res = pipeline.process_frame(frame, ts_ms, prompt)
                rec = res["record"]
                mask = res["mask"]

                latencies_ms.append(rec["latency_ms"])
                st = rec["status"]
                status_counts[st] = status_counts.get(st, 0) + 1

                # Write JSONL without internal latency_ms clutter if not needed, keeping required fields
                f_out.write(json.dumps(rec) + "\n")

                if writer is None:
                    h, w = frame.shape[:2]
                    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                    writer = cv2.VideoWriter(str(annotated_path), fourcc, max(1.0, float(source_fps)), (w, h))

                vis = annotate_frame(frame, mask, rec, rec["fps_instant"], prompt)
                writer.write(vis)

                if show:
                    if not win_initialized:
                        disp_h, disp_w = vis.shape[:2]
                        disp_scale = min(1.0, 720.0 / float(max(disp_h, disp_w)))
                        cv2.resizeWindow(
                            "ATLAS Level 3 Vision",
                            max(1, int(round(disp_w * disp_scale))),
                            max(1, int(round(disp_h * disp_scale))),
                        )
                        win_initialized = True
                    cv2.imshow("ATLAS Level 3 Vision", vis)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
    finally:
        if writer is not None:
            writer.release()
        if show:
            cv2.destroyAllWindows()
        pipeline.close()

    avg_ms = float(np.mean(latencies_ms)) if latencies_ms else 0.0
    p95_ms = float(np.percentile(latencies_ms, 95)) if latencies_ms else 0.0
    avg_fps = (1000.0 / avg_ms) if avg_ms > 0 else 0.0

    return {
        "frames": len(latencies_ms),
        "avg_ms": round(avg_ms, 3),
        "p95_ms": round(p95_ms, 3),
        "avg_fps": round(avg_fps, 2),
        "status_counts": status_counts,
        "tracks_path": str(tracks_path),
        "annotated_path": str(annotated_path),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="ATLAS Level 3 — Prompt-Driven Segmentation & Localization")
    parser.add_argument("--prompt", required=True, help="Plain-English target object description")
    parser.add_argument("--video", default=None, help="Path to input video file (.mp4)")
    parser.add_argument("--live", default=None, help="Live source: camera index (0), frame dir, or stream URL")
    parser.add_argument("--out-dir", default=str(THIS_DIR / "out"), help="Output directory")
    parser.add_argument("--show", action="store_true", help="Display live annotated preview window")
    parser.add_argument("--max-frames", type=int, default=0, help="Optional frame limit (0 = unlimited)")
    parser.add_argument("--max-dim", type=int, default=960, help="Downscale frames whose max(W,H) exceeds this (0 = off)")
    args = parser.parse_args()

    summary = run_pipeline(
        prompt=args.prompt,
        video=args.video,
        live=args.live,
        out_dir=Path(args.out_dir),
        show=args.show,
        max_frames=args.max_frames,
        max_dim=args.max_dim,
    )
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()

