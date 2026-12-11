"""
Automated Verification & CPU FPS Benchmark for Level 3 Vision Pipeline.

Verifies:
  1. Synthetic rotated-shape mask-geometry unit test (centroid, area, orientation_deg)
  2. End-to-end video + live frame-dir test with object absence/re-entry
     (TRACKING -> REACQUIRING -> LOST -> TRACKING)
  3. Sustained CPU sampling-rate benchmark (>= 15 FPS at 640x480)
"""

from __future__ import annotations

import json
import math
import os
import shutil
import sys
import tempfile
import time
from pathlib import Path

os.environ["VISION_API_PROVIDER"] = "mock"

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from runner import VisionPipeline, run_pipeline  # noqa: E402
from segmenter_tracker import extract_mask_geometry  # noqa: E402


def test_synthetic_rotated_shape_geometry() -> None:
    """Verify extract_mask_geometry against exact ground truth on a rotated rectangle."""
    w, h = 640, 480
    true_cx, true_cy = 342.0, 218.0
    rect_w, rect_h = 140.0, 50.0
    true_angle_deg = 32.0

    mask = np.zeros((h, w), dtype=np.uint8)
    box = cv2.boxPoints(((true_cx, true_cy), (rect_w, rect_h), true_angle_deg))
    cv2.fillPoly(mask, [np.int32(np.round(box))], 255)

    geom = extract_mask_geometry(mask)
    assert geom is not None, "Expected valid MaskGeometry"

    err_cx = abs(geom.centroid_px[0] - true_cx)
    err_cy = abs(geom.centroid_px[1] - true_cy)
    expected_area = rect_w * rect_h
    area_rel_err = abs(geom.area_px - expected_area) / expected_area

    # Handle 180-deg periodicity of principal axis
    ang_diff = abs(((geom.orientation_deg - true_angle_deg + 90.0) % 180.0) - 90.0)

    assert err_cx < 1.5 and err_cy < 1.5, f"Centroid error too high: ({err_cx:.2f}, {err_cy:.2f})"
    assert area_rel_err < 0.03, f"Area error too high: {area_rel_err:.4f}"
    assert ang_diff < 2.0, f"Orientation error too high: {ang_diff:.2f} deg"

    print(
        f"[PASS] Synthetic geometry test: centroid_err=({err_cx:.2f}, {err_cy:.2f})px, "
        f"area_err={area_rel_err * 100:.2f}%, angle={geom.orientation_deg:.2f}deg (true {true_angle_deg:.1f}deg)"
    )


def _generate_synthetic_frame(w: int, h: int, idx: int, include_target: bool) -> np.ndarray:
    rng = np.random.default_rng(1000 + idx)
    # Textured neutral background + distractor blue block
    bg = rng.integers(38, 62, size=(h, w, 3), dtype=np.uint8)
    cv2.rectangle(bg, (70, 320), (145, 395), (195, 70, 40), -1)  # blue distractor

    if include_target:
        t = idx / 120.0
        cx = 160.0 + 300.0 * t
        cy = 220.0 + 55.0 * math.sin(2.0 * math.pi * t)
        angle = 25.0 + 35.0 * math.sin(math.pi * t)
        box = cv2.boxPoints(((cx, cy), (92.0, 46.0), angle))
        cv2.fillPoly(bg, [np.int32(np.round(box))], (30, 35, 220))  # bright red target (BGR)
    return bg


def test_e2e_video_and_live_modes() -> None:
    """Verify full --video and --live pipelines including LOST -> REACQUIRING -> TRACKING."""
    out_dir = THIS_DIR / "out"
    out_dir.mkdir(parents=True, exist_ok=True)
    sample_video = out_dir / "sample_test.mp4"

    w, h, fps = 640, 480, 30.0
    writer = cv2.VideoWriter(str(sample_video), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
    live_dir = Path(tempfile.mkdtemp(prefix="atlas_live_frames_"))

    try:
        for idx in range(120):
            # Target absent during frames 45..79 to test LOST & re-acquisition
            present = not (45 <= idx <= 79)
            frame = _generate_synthetic_frame(w, h, idx, include_target=present)
            writer.write(frame)
            if idx < 15:
                cv2.imwrite(str(live_dir / f"frame_{idx:04d}.png"), frame)
    finally:
        writer.release()

    summary = run_pipeline(
        prompt="the red rectangular module",
        video=str(sample_video),
        out_dir=out_dir,
    )

    tracks = [json.loads(line) for line in Path(summary["tracks_path"]).read_text(encoding="utf-8").splitlines() if line.strip()]
    assert len(tracks) == 120, f"Expected 120 track records, got {len(tracks)}"

    early_tracking = sum(1 for r in tracks[5:44] if r["status"] == "TRACKING" and r["area_px"] > 0)
    absent_lost = sum(1 for r in tracks[52:78] if r["status"] == "LOST" and r["area_px"] == 0)
    reacquired = sum(1 for r in tracks[86:119] if r["status"] == "TRACKING" and r["area_px"] > 0)

    assert early_tracking >= 30, f"Expected steady tracking before absence, got {early_tracking}"
    assert absent_lost >= 20, f"Expected LOST with area_px=0 during absence, got {absent_lost}"
    assert reacquired >= 25, f"Expected clean re-acquisition after re-entry, got {reacquired}"
    assert Path(summary["annotated_path"]).stat().st_size > 1000, "annotated.mp4 was not generated"

    # Also verify --live frame_dir mode
    live_summary = run_pipeline(
        prompt="the red rectangular module",
        live=str(live_dir),
        out_dir=Path(tempfile.mkdtemp(prefix="atlas_live_out_")),
    )
    assert live_summary["frames"] == 15, f"Expected 15 live frames, got {live_summary['frames']}"
    shutil.rmtree(live_dir, ignore_errors=True)

    print(
        f"[PASS] E2E absence/re-entry test: early_tracking={early_tracking}/39, "
        f"absent_lost={absent_lost}/26, reacquired={reacquired}/33, "
        f"avg_fps={summary['avg_fps']} (p95={summary['p95_ms']}ms)"
    )


def benchmark_cpu_fps(num_frames: int = 150) -> None:
    """Measure sustained CPU per-frame latency and FPS at 640x480."""
    frames = [_generate_synthetic_frame(640, 480, i, include_target=True) for i in range(num_frames)]
    pipe = VisionPipeline(keyframe_interval=45)
    latencies_ms: list[float] = []

    try:
        # Warm-up 2 frames so initial mock grounder completes
        pipe.process_frame(frames[0], 0.0, "the red rectangular module")
        time.sleep(0.02)
        pipe.process_frame(frames[1], 33.3, "the red rectangular module")

        for i, frame in enumerate(frames):
            t0 = time.perf_counter()
            res = pipe.process_frame(frame, (i + 2) * 33.33, "the red rectangular module")
            dt_ms = (time.perf_counter() - t0) * 1000.0
            latencies_ms.append(dt_ms)
            assert res["record"]["frame_idx"] >= 2
    finally:
        pipe.close()

    avg_ms = float(np.mean(latencies_ms))
    p95_ms = float(np.percentile(latencies_ms, 95))
    avg_fps = 1000.0 / avg_ms
    assert avg_fps >= 15.0, f"Sustained CPU FPS {avg_fps:.2f} below required 15.0 FPS"

    print(
        f"[PASS] CPU FPS benchmark ({num_frames} frames @ 640x480): "
        f"avg={avg_ms:.2f}ms ({avg_fps:.1f} FPS), p95={p95_ms:.2f}ms"
    )


if __name__ == "__main__":
    test_synthetic_rotated_shape_geometry()
    test_e2e_video_and_live_modes()
    benchmark_cpu_fps()
    print("\nALL LEVEL 3 VERIFICATION & BENCHMARK CHECKS PASSED!")

