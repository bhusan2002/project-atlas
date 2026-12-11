"""
Verification & FPS Benchmark Suite for Level 3:
1. Mask-geometry unit test on a synthetic rotated rectangle.
2. End-to-end video test with motion + absence segment (TRACKING -> LOST -> REACQUIRING -> TRACKING).
3. Sustained CPU FPS benchmark at 640x480 (>= 15 FPS required).
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from grounder import VisionGrounder
from runner import run_pipeline
from segmenter_tracker import SegmenterTracker, extract_mask_geometry


def test_mask_geometry() -> None:
    mask = np.zeros((480, 640), dtype=np.uint8)
    center = (320, 240)
    size = (120, 40)
    angle_gt = 30.0
    box = cv2.boxPoints((center, size, angle_gt))
    cv2.fillPoly(mask, [np.int32(box)], 255)

    geom = extract_mask_geometry(mask)
    cx, cy = geom["centroid_px"]
    assert abs(cx - center[0]) < 1.5, f"Centroid X mismatch: {cx}"
    assert abs(cy - center[1]) < 1.5, f"Centroid Y mismatch: {cy}"
    assert abs(geom["area_px"] - (size[0] * size[1])) < 150, f"Area mismatch: {geom['area_px']}"
    assert abs(geom["orientation_deg"] - angle_gt) < 2.0, (
        f"Angle mismatch: {geom['orientation_deg']} vs {angle_gt}"
    )
    print(
        f"[PASS] Geometry unit test: centroid=({cx}, {cy}), "
        f"area={geom['area_px']}px, angle={geom['orientation_deg']} deg (gt={angle_gt})"
    )


def generate_test_video(path: str, num_frames: int = 45) -> None:
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(path, fourcc, 30.0, (640, 480))
    for i in range(num_frames):
        frame = np.full((480, 640, 3), 40, dtype=np.uint8)
        # Frames 18..29: object absent (occlusion / out of frame)
        if not (18 <= i <= 29):
            cx = 120 + i * 10
            cy = 240
            cv2.rectangle(frame, (cx - 35, cy - 25), (cx + 35, cy + 25), (0, 0, 220), -1)
        writer.write(frame)
    writer.release()


def test_end_to_end_and_benchmark() -> None:
    sample_video = "candidate/vision/out/sample_input.mp4"
    generate_test_video(sample_video, num_frames=45)

    summary = run_pipeline(
        prompt="the red box moving across the table",
        video_path=sample_video,
        out_dir="candidate/vision/out",
        offline=True,
    )
    statuses = []
    with open(summary["tracks_jsonl"], "r", encoding="utf-8") as f:
        for line in f:
            statuses.append(json.loads(line)["status"])

    assert "TRACKING" in statuses, "Never entered TRACKING"
    assert any(s in ("LOST", "REACQUIRING") for s in statuses), "Never detected absence"
    assert statuses[-1] == "TRACKING", f"Did not re-acquire by end: {statuses[-1]}"
    print(f"[PASS] End-to-end video test: {len(statuses)} frames, states={set(statuses)}")

    # Sustained FPS benchmark at 640x480
    tracker = SegmenterTracker(grounder=VisionGrounder(offline=True))
    frame = np.full((480, 640, 3), 40, dtype=np.uint8)
    cv2.rectangle(frame, (260, 200), (360, 280), (0, 0, 220), -1)

    latencies_ms = []
    for i in range(60):
        t0 = time.perf_counter()
        tracker.process_frame(frame, i * 33.3, "the red box")
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)

    avg_ms = float(np.mean(latencies_ms))
    p95_ms = float(np.percentile(latencies_ms, 95))
    fps = 1000.0 / avg_ms
    assert fps >= 15.0, f"FPS too low: {fps:.2f}"
    print(f"[PASS] FPS Benchmark (640x480 CPU): avg={avg_ms:.2f}ms ({fps:.1f} FPS), p95={p95_ms:.2f}ms")


if __name__ == "__main__":
    test_mask_geometry()
    test_end_to_end_and_benchmark()
