"""
Level 3 verification & FPS benchmark (offline, no API key needed).

  python test_and_benchmark.py            # all tests
  python test_and_benchmark.py --quick    # skip the real-time sequence test

1. Geometry unit tests: synthetic rotated rectangle + ellipse with exact ground truth
   (centroid, area, principal-axis angle) -> mask_geometry must match.
2. End-to-end sequence: synthetic 640x480 clip, textured background + distractors, a red
   rotated block that moves, LEAVES the frame (absence) and RETURNS. Run through the real
   pipeline with the mock VLM (0.4 s latency, background thread), fed at 30 FPS like a live
   stream. Checks LOST -> REACQUIRING -> TRACKING, no mask while absent, centroid accuracy.
3. Sustained throughput: 300 frames at 640x480 unpaced -> average & p95 per-frame latency,
   must be >= 15 FPS on CPU.
Artifacts: out/sample_input.mp4, out/tracks.jsonl, out/annotated.mp4, out/benchmark.json
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from geometry import clean_mask, mask_geometry  # noqa: E402
from grounder import VisionGrounder, parse_grounding_json  # noqa: E402
from runner import run  # noqa: E402
from segmenter_tracker import Pipeline, TrackerConfig  # noqa: E402

OUT = HERE / "out"
W, H, FPS, N_FRAMES = 640, 480, 30, 240
ABSENT = range(95, 150)   # object fully out of view in these frames
PASS, FAIL = "\033[32mPASS\033[0m", "\033[31mFAIL\033[0m"
results = []


def check(name, ok, detail=""):
    results.append((name, bool(ok)))
    print(f"  [{PASS if ok else FAIL}] {name} {detail}")


def angle_diff(a, b, period=180.0):
    d = (a - b) % period
    return min(d, period - d)


# --------------------------------------------------------------------- 1. geometry
def rotated_rect_points(cx, cy, w, h, theta_deg):
    t = math.radians(theta_deg)
    R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    corners = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]])
    return (corners @ R.T + [cx, cy])


def test_geometry():
    print("\n1) Mask geometry vs exact ground truth")
    for (cx, cy, w, h, th) in [(320, 240, 160, 50, 30.0), (200.5, 150.25, 120, 30, -55.0), (400, 300, 90, 20, 75.0)]:
        # Rasterise at 8x and downsample with 50% area coverage, so each pixel is "in" only
        # if most of it is inside the true shape (plain fillPoly adds the whole border band).
        S = 8
        big = np.zeros((480 * S, 640 * S), np.uint8)
        pts = rotated_rect_points((cx + 0.5) * S - 0.5, (cy + 0.5) * S - 0.5, w * S, h * S, th)
        cv2.fillPoly(big, [np.round(pts).astype(np.int32)], 255)
        m = (cv2.resize(big, (640, 480), interpolation=cv2.INTER_AREA) > 127).astype(np.uint8) * 255
        g = mask_geometry(m)
        ce = math.hypot(g["centroid_px"][0] - cx, g["centroid_px"][1] - cy)
        ae = abs(g["area_px"] - w * h) / (w * h)
        te = angle_diff(g["orientation_deg"], th)
        check(f"rect {w}x{h} @ {th:+.0f}deg", ce < 0.6 and ae < 0.03 and te < 0.5,
              f"(centroid err {ce:.2f}px, area err {100 * ae:.2f}%, angle {g['orientation_deg']:+.2f} vs {th:+.1f})")
    m = np.zeros((480, 640), np.uint8)
    cv2.ellipse(m, (300, 220), (110, 40), 20, 0, 360, 255, -1)
    g = mask_geometry(m)
    ea = math.pi * 110 * 40
    check("ellipse 220x80 @ +20deg", angle_diff(g["orientation_deg"], 20) < 0.5 and abs(g["area_px"] - ea) / ea < 0.02
          and math.hypot(g["centroid_px"][0] - 300, g["centroid_px"][1] - 220) < 0.6,
          f"(angle {g['orientation_deg']:+.2f}, area {g['area_px']} vs {ea:.0f})")
    # cleaning removes salt noise but keeps the object
    noisy = m.copy()
    rng = np.random.default_rng(0)
    noisy[rng.random(m.shape) < 0.01] = 255
    c = clean_mask(noisy, 2)
    n_cc = cv2.connectedComponents(c)[0] - 1
    check("morphological clean removes 1% salt noise", n_cc == 1, f"({n_cc} component left)")
    # VLM reply parsing robustness
    r = parse_grounding_json('Sure! ```json\n{"found": true, "box_2d": [100, 200, 500, 600]}\n```')
    check("parses Gemini box_2d replies", r["found"] and abs(r["bbox_norm"][0] - 0.2) < 1e-6)
    r = parse_grounding_json('{"found": false, "bbox_norm": null}')
    check("parses 'not found' replies", not r["found"])


# -------------------------------------------------------------- synthetic clip
def make_background(seed=1):
    rng = np.random.default_rng(seed)
    yy, xx = np.mgrid[0:H, 0:W]
    bg = np.stack([90 + 40 * xx / W, 95 + 30 * yy / H, 100 + 20 * np.sin(xx / 40.0)], -1)
    bg += rng.normal(0, 6, (H, W, 3))
    bg = bg.astype(np.uint8)
    # static distractors: blue disk, green bar, orange (near-red hue) blob, dark clutter
    cv2.circle(bg, (90, 380), 45, (200, 90, 30), -1)
    cv2.rectangle(bg, (480, 60), (600, 100), (40, 170, 40), -1)
    cv2.circle(bg, (560, 380), 35, (20, 120, 240), -1)
    for i in range(12):
        p = rng.integers([0, 0], [W, H])
        g = int(rng.integers(40, 150))  # low-saturation clutter (no accidental red objects)
        cv2.circle(bg, tuple(int(v) for v in p), int(rng.integers(6, 18)), (g, g + int(rng.integers(-15, 15)), g), -1)
    return bg


def object_pose(i):
    """Ground-truth pose of the red block for frame i (None while absent)."""
    if i in ABSENT:
        return None
    t = i / FPS
    if i < ABSENT.start:
        cx, cy = 140 + 2.6 * i, 200 + 60 * math.sin(t * 1.6)
    else:
        j = i - ABSENT.stop
        cx, cy = 470 - 2.2 * j, 330 - 40 * math.sin(j / FPS * 2.0)
    return cx, cy, 110, 44, 25 + 35 * math.sin(t * 0.9)


def render(i, bg, rng):
    f = bg.copy()
    pose = object_pose(i)
    if pose:
        cx, cy, w, h, th = pose
        pts = rotated_rect_points(cx, cy, w, h, th)
        shade = 200 + int(30 * math.sin(i / 12))
        cv2.fillPoly(f, [np.round(pts * 16).astype(np.int32)], (30, 30, shade), cv2.LINE_AA, shift=4)
    noise = rng.normal(0, 4, f.shape)
    return np.clip(f.astype(np.float32) + noise, 0, 255).astype(np.uint8)


def write_sample_clip(path: Path):
    bg, rng = make_background(), np.random.default_rng(7)
    vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    for i in range(N_FRAMES):
        vw.write(render(i, bg, rng))
    vw.release()


# ------------------------------------------------------------- 2. sequence test
def test_sequence():
    print("\n2) End-to-end clip with absence + re-entry (mock VLM 0.4 s latency, fed at 30 FPS)")
    OUT.mkdir(exist_ok=True)
    clip = OUT / "sample_input.mp4"
    write_sample_clip(clip)
    from runner import video_source
    frames, fps = video_source(str(clip), pace=True)
    g = VisionGrounder(backend="mock", mock_latency_s=0.4)
    summary = run("the red block", frames, fps, OUT, g, TrackerConfig(), write_video=True, quiet=True)
    recs = [json.loads(l) for l in (OUT / "tracks.jsonl").read_text().splitlines()]
    statuses = [r["status"] for r in recs]

    # collapse to transitions
    seq = [statuses[0]] + [s for a, s in zip(statuses, statuses[1:]) if s != a]
    print(f"     status transitions: {' -> '.join(seq)}")
    first_track = statuses.index("TRACKING")
    check("initial lock LOST -> REACQUIRING -> TRACKING", seq[:3] == ["LOST", "REACQUIRING", "TRACKING"],
          f"(tracking from frame {first_track}, i.e. {first_track / FPS * 1000:.0f} ms incl. VLM latency)")

    grace = TrackerConfig().lost_after
    absent_masks = [r for r in recs if r["frame_idx"] in ABSENT and r["area_px"] > 0]
    absent_lost = [r for r in recs if ABSENT.start + grace <= r["frame_idx"] < ABSENT.stop]
    check("no hallucinated mask while object absent", not absent_masks, f"({len(absent_masks)} frames with mask)")
    check("reports LOST (area 0) during absence", all(r["status"] == "LOST" and r["area_px"] == 0 for r in absent_lost),
          f"(frames {ABSENT.start + grace}-{ABSENT.stop - 1})")
    after = statuses[ABSENT.stop:]
    reacq_ok = "REACQUIRING" in after and "TRACKING" in after and after.index("REACQUIRING") < after.index("TRACKING")
    back = ABSENT.stop + after.index("TRACKING") if "TRACKING" in after else None
    check("re-acquires after re-entry LOST -> REACQUIRING -> TRACKING", reacq_ok,
          f"(TRACKING again at frame {back}, {((back or 0) - ABSENT.stop) / FPS * 1000:.0f} ms after re-entry)")

    errs, aerrs = [], []
    for r in recs:
        pose = object_pose(r["frame_idx"])
        if r["status"] == "TRACKING" and pose:
            errs.append(math.hypot(r["centroid_px"][0] - pose[0], r["centroid_px"][1] - pose[1]))
            aerrs.append(angle_diff(r["orientation_deg"], pose[4]))
    errs.sort(), aerrs.sort()
    visible = sum(1 for i in range(N_FRAMES) if object_pose(i))
    med, p95 = errs[len(errs) // 2], errs[int(0.95 * (len(errs) - 1))]
    check("centroid accuracy while TRACKING", med < 3.0 and p95 < 8.0,
          f"(median {med:.2f}px, p95 {p95:.2f}px over {len(errs)}/{visible} visible frames)")
    check("orientation accuracy while TRACKING", aerrs[len(aerrs) // 2] < 3.0,
          f"(median {aerrs[len(aerrs) // 2]:.2f} deg)")
    check("tracks.jsonl has all required fields", all(k in recs[-1] for k in [
        "frame_idx", "timestamp_ms", "status", "centroid_px", "centroid_norm", "bbox", "orientation_deg",
        "area_px", "area_pct", "fps_instant", "vlm_sync_age_ms"]))
    check("VLM ran asynchronously (frame loop never waited)", summary["p95_latency_ms"] < 66.7,
          f"(p95 frame {summary['p95_latency_ms']} ms while {len(summary['grounding_calls'])} VLM calls "
          f"of ~{np.mean([c['latency_ms'] for c in summary['grounding_calls']]):.0f} ms ran)")
    return summary


# --------------------------------------------------------------- 3. benchmark
def test_benchmark(n=300):
    print(f"\n3) Sustained throughput benchmark ({n} frames, {W}x{H}, CPU, unpaced)")
    bg, rng = make_background(), np.random.default_rng(3)
    frames = [render(i, bg, rng) for i in range(90)]
    frames += frames[::-1]  # ping-pong: continuous motion, object visible the whole time
    pipe = Pipeline(VisionGrounder(backend="mock", mock_latency_s=0.4), TrackerConfig())
    # warm-up until locked (VLM result needs ~0.4 s wall time)
    t0, k = time.time(), 0
    while pipe.status != "TRACKING" and time.time() - t0 < 10:
        pipe.process_frame(frames[k % 180], k * 33.3, "the red block")
        k += 1
        time.sleep(0.01)
    lat, tracked = [], 0
    t_start = time.perf_counter()
    for i in range(n):
        t = time.perf_counter()
        r = pipe.process_frame(frames[(k + i) % 180], (k + i) * 33.3, "the red block")
        lat.append((time.perf_counter() - t) * 1000)
        tracked += r["status"] == "TRACKING"
    wall = time.perf_counter() - t_start
    pipe.close()
    lat.sort()
    avg, p95 = sum(lat) / n, lat[int(0.95 * (n - 1))]
    fps = n / wall
    bench = {"frames": n, "resolution": [W, H], "work_width": TrackerConfig().work_width,
             "avg_latency_ms": round(avg, 2), "p95_latency_ms": round(p95, 2), "max_latency_ms": round(lat[-1], 2),
             "sustained_fps": round(fps, 1), "fps_from_p95": round(1000 / p95, 1),
             "tracking_ratio": round(tracked / n, 3), "vlm_keyframes_during_run": True}
    OUT.mkdir(exist_ok=True)
    (OUT / "benchmark.json").write_text(json.dumps(bench, indent=2), encoding="utf-8")
    check(">= 15 FPS sustained", fps >= 15, f"({fps:.1f} FPS, avg {avg:.2f} ms, p95 {p95:.2f} ms)")
    check("p95 frame latency <= 66.7 ms (15 FPS)", p95 <= 66.7)
    check("stayed locked during benchmark", tracked / n > 0.95, f"({100 * tracked / n:.1f}% TRACKING)")
    return bench


if __name__ == "__main__":
    test_geometry()
    if "--quick" not in sys.argv:
        test_sequence()
    test_benchmark()
    n_fail = sum(1 for _, ok in results if not ok)
    print(f"\n{len(results) - n_fail}/{len(results)} checks passed")
    sys.exit(1 if n_fail else 0)
