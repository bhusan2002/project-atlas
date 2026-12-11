#!/usr/bin/env python3
"""
Verification & FPS benchmark (offline, no API key needed).

  1. Mask-geometry unit test  - synthetic rotated rectangles/ellipse vs exact analytic truth
  2. End-to-end sample clip   - synthetic 640x480 video: textured background, a moving + rotating
                                red target, a blue distractor, and an ABSENCE segment.
                                Run through runner.py (--video, realtime pacing, mock grounder with
                                simulated 0.8 s latency) AND through --live <frame_dir>.
                                Asserts LOST -> REACQUIRING -> TRACKING after the absence, area_px = 0
                                while absent (no hallucinated mask), and centroid/angle accuracy
                                against the renderer's ground truth.
  3. FPS benchmark            - unpaced per-frame latency of process_frame (avg, p95) at 640x480 and
                                1280x720 input; must sustain >= 15 FPS.

Writes out/sample_clip.mp4, out/tracks.jsonl, out/annotated.mp4, out/benchmark.json.
Exit code 0 only if every check passes.
"""
from __future__ import annotations

import json
import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from geometry import clean_mask, mask_geometry, select_component  # noqa: E402
from grounder import MockGrounder  # noqa: E402
from pipeline import VisionPipeline  # noqa: E402

OUT = HERE / "out"
W, H, FPS, N = 640, 480, 30.0, 240
ABSENT = range(110, 150)          # target fully out of the scene for 40 frames (1.33 s)
RESULTS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = "") -> bool:
    RESULTS.append((name, bool(ok), detail))
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}  {detail}")
    return ok


def angle_diff(a: float, b: float) -> float:
    """Smallest difference between two axis angles (mod 180)."""
    d = (a - b) % 180.0
    return min(d, 180.0 - d)


# ============================================================================ 1. geometry
def test_geometry() -> None:
    print("\n[1] mask-geometry unit test (synthetic rotated shapes, exact ground truth)")
    S = 8  # render at 8x supersampling then downsample -> near-exact area/centroid for rasterized shapes
    cases = [(320.0, 240.0, 160.0, 60.0, 30.0), (200.5, 150.25, 120.0, 40.0, -55.0),
             (400.0, 300.0, 90.0, 30.0, 90.0), (321.0, 241.0, 200.0, 50.0, 0.0), (250.0, 260.0, 140.0, 70.0, 75.0)]
    for cx, cy, w, h, ang in cases:
        big = np.zeros((H * S, W * S), np.uint8)
        box = cv2.boxPoints(((cx * S, cy * S), (w * S, h * S), ang)).astype(np.int32)
        cv2.fillPoly(big, [box], 255)
        small = cv2.resize(big, (W, H), interpolation=cv2.INTER_AREA)
        mask = np.where(small >= 128, 255, 0).astype(np.uint8)
        g = mask_geometry(mask)
        exp_angle = ang if ang <= 90 else ang - 180
        # supersampled pixel i (small) averages big pixels iS..iS+S-1 -> exact offset (S-1)/(2S)
        ecx, ecy = cx - (S - 1) / (2 * S), cy - (S - 1) / (2 * S)
        err_c = math.hypot(g["centroid_px"][0] - ecx, g["centroid_px"][1] - ecy)
        err_a = abs(g["area_px"] - w * h) / (w * h)
        err_t = angle_diff(g["orientation_deg"], exp_angle)
        check(f"rect c=({cx},{cy}) {w}x{h} @ {ang:+.0f} deg",
              err_c <= 0.5 and err_a <= 0.02 and err_t <= 1.0,
              f"centroid err={err_c:.3f}px area err={100 * err_a:.2f}% angle={g['orientation_deg']:.2f} (exp {exp_angle:.1f}, err {err_t:.3f} deg)")
        nb = g["bbox"]
        ex = cv2.boundingRect(mask)
        check("  tight bbox matches mask extent", list(ex) == nb, f"{nb}")
        check("  normalized centroid in [0,1]", 0 <= g["centroid_norm"][0] <= 1 and 0 <= g["centroid_norm"][1] <= 1, f"{g['centroid_norm']}")

    # ellipse: analytic area = pi*a*b
    mask = np.zeros((H, W), np.uint8)
    cv2.ellipse(mask, (300, 220), (100, 40), -20, 0, 360, 255, -1)
    g = mask_geometry(mask)
    err_a = abs(g["area_px"] - math.pi * 100 * 40) / (math.pi * 100 * 40)
    check("ellipse 200x80 @ -20 deg", math.hypot(g["centroid_px"][0] - 300, g["centroid_px"][1] - 220) <= 0.5
          and err_a <= 0.02 and angle_diff(g["orientation_deg"], -20) <= 1.0,
          f"centroid={g['centroid_px']} area err={100 * err_a:.2f}% angle={g['orientation_deg']}")

    # cleaning + component selection: speckle noise and a far-away blob must be removed
    noisy = mask.copy()
    rng = np.random.default_rng(0)
    ys, xs = rng.integers(0, H, 400), rng.integers(0, W, 400)
    noisy[ys, xs] = 255
    cv2.circle(noisy, (580, 420), 25, 255, -1)               # distractor blob
    comp = select_component(clean_mask(noisy), predicted_xy=(300, 220), ref_area=g["area_px"], max_jump_px=60)
    g2 = mask_geometry(comp)
    check("clean_mask + select_component removes speckle & distractor",
          abs(g2["area_px"] - g["area_px"]) / g["area_px"] < 0.03 and math.hypot(g2["centroid_px"][0] - 300, g2["centroid_px"][1] - 220) < 1.0,
          f"area {g2['area_px']} vs {g['area_px']}")
    comp = select_component(clean_mask(noisy), predicted_xy=(580, 420), ref_area=g["area_px"], max_jump_px=60)
    check("area-spike rejection (blob 6x smaller than reference is refused)", comp is None)
    check("empty mask -> geometry None", mask_geometry(np.zeros((H, W), np.uint8)) is None)


# ============================================================================ 2. sample clip
def target_state(i: int):
    """Ground truth of the red target at frame i (None when absent)."""
    if i in ABSENT:
        return None
    t = i / FPS
    cx = 320 + 200 * math.sin(0.9 * t)
    cy = 240 + 120 * math.sin(1.7 * t + 0.4)
    ang = (25 * t * 3) % 180          # rotates 75 deg/s
    return cx, cy, 110.0, 44.0, ang


def make_background(rng) -> np.ndarray:
    base = np.zeros((H, W, 3), np.float32)
    xx, yy = np.meshgrid(np.linspace(0, 1, W), np.linspace(0, 1, H))
    base[..., 0] = 90 + 60 * xx        # B
    base[..., 1] = 110 + 50 * yy       # G
    base[..., 2] = 80 + 30 * (1 - xx)  # R  (muted, low saturation)
    tex = cv2.GaussianBlur(rng.normal(0, 25, (H, W)).astype(np.float32), (0, 0), 3)[..., None]
    bg = np.clip(base + tex, 0, 255).astype(np.uint8)
    for _ in range(25):                # clutter: grey/green/brown patches
        c = tuple(int(v) for v in rng.choice([[90, 90, 90], [60, 120, 60], [40, 70, 110], [150, 150, 140]]))
        p = (int(rng.integers(0, W)), int(rng.integers(0, H)))
        cv2.circle(bg, p, int(rng.integers(8, 30)), c, -1)
    return bg


def render_clip(path: Path, frame_dir: Path) -> list:
    rng = np.random.default_rng(7)
    bg = make_background(rng)
    vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    if frame_dir.exists():
        shutil.rmtree(frame_dir)
    frame_dir.mkdir(parents=True)
    truth = []
    for i in range(N):
        f = bg.copy()
        t = i / FPS
        # blue distractor (same size class) moving on its own path
        dx, dy = int(320 + 220 * math.cos(0.6 * t)), int(400 - 40 * math.sin(1.1 * t))
        cv2.rectangle(f, (dx - 45, dy - 25), (dx + 45, dy + 25), (200, 90, 30), -1)
        st = target_state(i)
        if st:
            cx, cy, w, h, ang = st
            S = 4
            big = np.zeros((H * S, W * S), np.uint8)
            cv2.fillPoly(big, [cv2.boxPoints(((cx * S, cy * S), (w * S, h * S), ang)).astype(np.int32)], 255)
            m = cv2.resize(big, (W, H), interpolation=cv2.INTER_AREA) >= 128
            shade = (np.array([30, 30, 200]) + rng.normal(0, 8, (int(m.sum()), 3))).clip(0, 255)
            f[m] = shade.astype(np.uint8)          # textured red object
        f = np.clip(f.astype(np.int16) + rng.normal(0, 4, f.shape).astype(np.int16), 0, 255).astype(np.uint8)  # sensor noise
        vw.write(f)
        cv2.imwrite(str(frame_dir / f"{i:05d}.png"), f)
        truth.append(st)
    vw.release()
    return truth


def evaluate_tracks(tracks: list, truth: list, label: str) -> None:
    statuses = [r["status"] for r in tracks]
    # (a) startup: LOST while waiting for the slow grounder, then REACQUIRING, then TRACKING
    first_track = next((i for i, s in enumerate(statuses) if s == "TRACKING"), None)
    check(f"{label}: startup LOST -> REACQUIRING -> TRACKING",
          first_track is not None and statuses[0] == "LOST" and "REACQUIRING" in statuses[:first_track],
          f"first TRACKING at frame {first_track} (async grounding; frames before it were not blocked)")
    # (b) absence: no hallucinated mask once the miss grace is over; must reach LOST
    absent = [tracks[i] for i in ABSENT if i < len(tracks)]
    halluc = [r["frame_idx"] for r in absent if r["area_px"] > 0]
    check(f"{label}: absent target -> area_px = 0 on every absent frame", not halluc, f"hallucinated frames: {halluc[:10]}")
    lost_during = [r for r in absent if r["status"] == "LOST"]
    check(f"{label}: absence reported as LOST", len(lost_during) >= len(absent) - 10,
          f"{len(lost_during)}/{len(absent)} absent frames LOST (rest = REACQUIRING grace)")
    # (c) re-entry: LOST -> REACQUIRING -> TRACKING after the absence
    after = statuses[ABSENT.stop:]
    seq = []
    for s in [statuses[ABSENT.stop - 1]] + after:
        if not seq or seq[-1] != s:
            seq.append(s)
    reacq_ok = len(seq) >= 3 and seq[0] == "LOST" and seq[1] == "REACQUIRING" and seq[2] == "TRACKING"
    retrack = next((i for i, s in enumerate(after) if s == "TRACKING"), None)
    check(f"{label}: re-entry LOST -> REACQUIRING -> TRACKING", reacq_ok,
          f"sequence {seq[:4]}, re-TRACKING {retrack} frames after re-entry")
    # (d) accuracy vs ground truth while TRACKING
    errs, aerrs, apct, miss = [], [], [], 0
    for r, st in zip(tracks, truth):
        if st is None:
            continue
        if r["status"] == "TRACKING" and r["area_px"] > 0:
            off = 3 / 8  # renderer supersampling S=4 -> (S-1)/(2S)
            errs.append(math.hypot(r["centroid_px"][0] - (st[0] - off), r["centroid_px"][1] - (st[1] - off)))
            exp = st[4] if st[4] <= 90 else st[4] - 180
            aerrs.append(angle_diff(r["orientation_deg"], exp))
            apct.append(abs(r["area_px"] - st[2] * st[3]) / (st[2] * st[3]))
        elif r["frame_idx"] > (first_track or 0) and r["frame_idx"] not in range(ABSENT.stop, ABSENT.stop + 6):
            miss += 1
    errs, aerrs, apct = np.array(errs), np.array(aerrs), np.array(apct)
    check(f"{label}: centroid accuracy (TRACKING frames)", len(errs) > 100 and errs.mean() < 3.0 and np.percentile(errs, 95) < 6.0,
          f"n={len(errs)} mean={errs.mean():.2f}px p95={np.percentile(errs, 95):.2f}px max={errs.max():.2f}px")
    check(f"{label}: orientation accuracy", aerrs.mean() < 3.0 and np.percentile(aerrs, 95) < 6.0,
          f"mean={aerrs.mean():.2f} deg p95={np.percentile(aerrs, 95):.2f} deg")
    check(f"{label}: area accuracy", apct.mean() < 0.08, f"mean area error={100 * apct.mean():.2f}%")
    check(f"{label}: target visible but not tracked (after lock, excl. re-entry)", miss <= 5, f"{miss} frames")
    req = [k for k in ("frame_idx", "timestamp_ms", "status", "centroid_px", "centroid_norm", "bbox",
                       "orientation_deg", "area_px", "area_pct", "fps_instant", "vlm_sync_age_ms") if k not in tracks[-1]]
    check(f"{label}: required JSONL fields present", not req, f"missing={req}")


def run_runner(extra: list, out: Path) -> list:
    cmd = [sys.executable, str(HERE / "runner.py"), "--prompt", "the red rectangular block", "--mock",
           "--mock-latency", "0.8", "--out", str(out)] + extra
    t0 = time.perf_counter()
    proc = subprocess.run(cmd, capture_output=True, text=True)
    print(f"    $ {' '.join(cmd[1:])}\n    ({time.perf_counter() - t0:.1f}s) {proc.stderr.strip().splitlines()[-1] if proc.stderr else ''}")
    if proc.returncode != 0:
        print(proc.stderr)
        raise SystemExit("runner failed")
    return [json.loads(l) for l in open(out / "tracks.jsonl")]


def test_clip() -> None:
    print("\n[2] end-to-end sample clip (mock grounder, 0.8 s simulated latency, realtime pacing)")
    OUT.mkdir(exist_ok=True)
    clip, fdir = OUT / "sample_clip.mp4", OUT / "_frames"
    truth = render_clip(clip, fdir)
    print(f"    rendered {N} frames {W}x{H} @ {FPS:.0f} fps; target absent frames {ABSENT.start}-{ABSENT.stop - 1}")
    tracks = run_runner(["--video", str(clip)], OUT)
    evaluate_tracks(tracks, truth, "--video")
    live_out = OUT / "_live"
    tracks2 = run_runner(["--live", str(fdir), "--no-video"], live_out)
    evaluate_tracks(tracks2, truth, "--live dir")
    shutil.rmtree(fdir, ignore_errors=True)
    shutil.rmtree(live_out, ignore_errors=True)
    # absence with the grounder: prompt for an object that is not in the scene -> always LOST
    pipe = VisionPipeline(MockGrounder(latency_s=0.05))
    cap = cv2.VideoCapture(str(clip))
    recs = []
    for i in range(60):
        ok, f = cap.read()
        recs.append(pipe.process_frame(f, i * 1000 / FPS, "the yellow tennis ball"))
        time.sleep(1 / FPS)
    pipe.close()
    check("prompt for an absent object -> LOST with area 0 on every frame",
          all(r["status"] == "LOST" and r["area_px"] == 0 for r in recs), f"{pipe.grounder.requests} grounding requests, all 'not found'")


# ============================================================================ 4. API adapter (offline)
def test_api_adapter() -> None:
    """Exercise the REAL ApiGrounder HTTP code path against a local fake server (no key, no network).
    The fake server decodes the posted JPEG and answers in OpenAI-compatible / Gemini JSON."""
    print("\n[4] VisionGrounder API adapter against a local fake OpenAI-compatible / Gemini server")
    import base64 as b64m
    import os
    import threading
    from http.server import BaseHTTPRequestHandler, HTTPServer
    from grounder import ApiGrounder, AsyncGrounder, parse_box_response

    seen = {}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            seen["calls"] = seen.get("calls", 0) + 1
            if "/fail500" in self.path and seen["calls"] % 2 == 1:      # transient error -> must retry
                self.send_response(503)
                self.end_headers()
                return
            if "/echo401" in self.path:                                   # server echoes the key back
                data = json.dumps({"error": f"bad key {self.headers.get('Authorization')}"}).encode()
                self.send_response(401)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            gemini = ":generateContent" in self.path
            seen["auth"] = self.headers.get("x-goog-api-key") if gemini else self.headers.get("Authorization")
            seen["path"] = self.path
            if gemini:
                parts = body["contents"][0]["parts"]
                prompt, img = parts[0]["text"], parts[1]["inline_data"]["data"]
            else:
                content = body["messages"][0]["content"]
                prompt, img = content[0]["text"], content[1]["image_url"]["url"].split(",", 1)[1]
            frame = cv2.imdecode(np.frombuffer(b64m.b64decode(img), np.uint8), cv2.IMREAD_COLOR)
            found, box, _, _ = MockGrounder(latency_s=0).ground(frame, prompt.split("description:")[1])
            h, w = frame.shape[:2]
            if found:
                x, y, bw, bh = box
                txt = "```json\n" + json.dumps({"found": True, "box_2d": [int(1000 * y / h), int(1000 * x / w), int(1000 * (y + bh) / h),
                                                   int(1000 * (x + bw) / w)], "confidence": 0.9}) + "\n```"
            else:
                txt = '{"found": false}'
            resp = {"candidates": [{"content": {"parts": [{"text": txt}]}}]} if gemini else {"choices": [{"message": {"content": txt}}]}
            data = json.dumps(resp).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    srv = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    port = srv.server_address[1]
    cap = cv2.VideoCapture(str(OUT / "sample_clip.mp4"))
    _, frame = cap.read()
    truth = target_state(0)
    saved = {k: os.environ.get(k) for k in ("VISION_API_URL", "VISION_API_KEY", "VISION_MODEL", "VISION_API_FORMAT")}
    try:
        for fmt, url in [("openai", f"http://127.0.0.1:{port}/v1"), ("gemini", f"http://127.0.0.1:{port}/v1beta")]:
            os.environ.update({"VISION_API_URL": url, "VISION_API_KEY": "test-key-not-real", "VISION_MODEL": "fake-vlm", "VISION_API_FORMAT": fmt})
            g = ApiGrounder()
            found, box, conf, raw = g.ground(frame, "the red rectangular block")
            cx, cy = (box[0] + box[2] / 2, box[1] + box[3] / 2) if found else (-1, -1)
            auth_ok = seen.get("auth") == ("Bearer test-key-not-real" if fmt == "openai" else "test-key-not-real")
            check(f"API {fmt}: request/auth/parse -> box around target", found and auth_ok and math.hypot(cx - truth[0], cy - truth[1]) < 8,
                  f"path={seen.get('path')} box={box} centre err={math.hypot(cx - truth[0], cy - truth[1]):.1f}px")
            found2, _, _, _ = g.ground(frame, "the purple umbrella")
            check(f"API {fmt}: absent object -> found=false", not found2)
        # transient HTTP 503 -> retried once -> success
        os.environ.update({"VISION_API_URL": f"http://127.0.0.1:{port}/fail500/v1", "VISION_API_FORMAT": "openai"})
        seen["calls"] = 0
        found, box, _, _ = ApiGrounder().ground(frame, "the red rectangular block")
        check("API: transient HTTP 503 is retried and then succeeds", found and seen["calls"] == 2, f"calls={seen['calls']}")
        # HTTP 401 whose body echoes the key: error is raised, key is redacted
        os.environ.update({"VISION_API_URL": f"http://127.0.0.1:{port}/echo401/v1"})
        try:
            ApiGrounder().ground(frame, "the red rectangular block")
            msg = "no error raised"
        except RuntimeError as exc:
            msg = str(exc)
        check("API: HTTP 401 reported with the API key redacted", "HTTP 401" in msg and "test-key-not-real" not in msg, msg[:80])
        check("API: repr() of the grounder hides the key", "test-key-not-real" not in repr(ApiGrounder()))
        # async wrapper never blocks the caller, and HTTP errors are contained
        os.environ.update({"VISION_API_URL": "http://127.0.0.1:9/v1", "VISION_API_FORMAT": "openai", "VISION_API_TIMEOUT": "2"})
        ag = AsyncGrounder(ApiGrounder())
        t0 = time.perf_counter()
        ag.submit(frame, 0.0, "the red block")
        submit_ms = (time.perf_counter() - t0) * 1000
        res = None
        while res is None:
            res = ag.poll()
            time.sleep(0.01)
        ag.shutdown()
        check("async submit returns immediately; connection error is contained (found=false, no crash)",
              submit_ms < 20 and not res.found and res.raw.startswith("error"), f"submit {submit_ms:.2f} ms, result raw={res.raw[:50]!r}")
    finally:
        srv.shutdown()
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        os.environ.pop("VISION_API_TIMEOUT", None)
    ok1 = parse_box_response('Sure! {"found": true, "box_2d": [100, 200, 300, 400], "confidence": 0.7}', 640, 480)
    check("parse_box_response: prose-wrapped JSON, 0-1000 [ymin,xmin,ymax,xmax] -> px [x,y,w,h]",
          ok1[0] and ok1[1] == (128, 48, 128, 96), f"{ok1}")
    check("parse_box_response: garbage -> not found", parse_box_response("I cannot see it.", 640, 480)[0] is False)
    from grounder import validate_response
    cases = [
        ('{"found": true, "box_norm": {"x": 0.25, "y": 0.5, "w": 0.1, "h": 0.2}, "confidence": 0.9, '
         '"description": "red mug", "attributes": {"colour": "red"}}', True, "box_norm accepted"),
        ('{"found": true, "box_2d": [100, 200, 1300, 400], "confidence": 0.9}', False, "out-of-range box rejected"),
        ('{"found": true, "box_2d": [100, 200, 300, 400], "confidence": 0.1}', False, "low confidence rejected"),
        ('{"found": true, "box_2d": [0, 0, 1000, 1000], "confidence": 0.9}', False, "whole-frame box rejected"),
        ('{"found": true, "confidence": 0.9}', False, "found without box rejected"),
        ('{"found": true, "box_2d": [100, 200', False, "truncated JSON rejected"),
        ('{"found": false}', False, "explicit not-found"),
    ]
    for text, exp, name in cases:
        v = validate_response(text, 640, 480)
        check(f"validate_response: {name}", v["found"] == exp, f"error={v['error']} bbox={v['bbox']}")
    v = validate_response(cases[0][0], 640, 480)
    check("validate_response: description/attributes extracted, box_norm -> px", v["bbox"] == (160, 240, 64, 96)
          and v["description"] == "red mug" and v["attributes"].get("colour") == "red", f"{v['bbox']} {v['description']}")


# ============================================================================ 3. FPS benchmark
def bench(size: tuple[int, int], frames: int = 600) -> dict:
    cap = cv2.VideoCapture(str(OUT / "sample_clip.mp4"))
    src = []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        src.append(cv2.resize(f, size) if size != (W, H) else f)
    pipe = VisionPipeline(MockGrounder(latency_s=0.8))
    lat = []
    wall0 = time.perf_counter()
    # warm-up until locked (pace the first frames so the async grounder can return)
    i = 0
    while pipe.tracker.status != "TRACKING" and i < 300:
        pipe.process_frame(src[i % 100], i * 33.3, "the red rectangular block")
        time.sleep(0.03)
        i += 1
    statuses = {}
    t_start = time.perf_counter()
    for k in range(frames):
        f = src[(i + k) % len(src)]
        t0 = time.perf_counter()
        rec = pipe.process_frame(f, (i + k) * 33.3, "the red rectangular block")
        lat.append((time.perf_counter() - t0) * 1000)
        statuses[rec["status"]] = statuses.get(rec["status"], 0) + 1
    elapsed = time.perf_counter() - t_start
    api_lat = list(pipe.grounder.latencies_ms)
    pipe.close()
    lat = np.array(lat)
    return {"input": f"{size[0]}x{size[1]}", "work_width": pipe.work_width, "frames": frames,
            "avg_latency_ms": round(float(lat.mean()), 3), "p95_latency_ms": round(float(np.percentile(lat, 95)), 3),
            "max_latency_ms": round(float(lat.max()), 3), "sustained_fps": round(frames / elapsed, 1),
            "fps_at_p95": round(1000 / float(np.percentile(lat, 95)), 1), "status_counts": statuses,
            "warmup_s": round(t_start - wall0, 2),
            "api_latency_ms_separate": {"backend": "mock (simulated 0.8 s)", "requests": len(api_lat),
                                        "avg": round(float(np.mean(api_lat)), 1) if api_lat else None},
            "note": "per-frame latency = local segmentation/tracking only; grounding runs on a background thread"}


def test_benchmark() -> dict:
    print("\n[3] sustained sampling-rate benchmark (CPU only, unpaced, includes grounder polling and re-grounding)")
    import platform
    out = {"cpu": platform.processor() or platform.machine(), "python": platform.python_version(),
           "opencv": cv2.__version__, "opencv_threads": cv2.getNumThreads(), "runs": []}
    for size in [(640, 480), (1280, 720)]:
        r = bench(size)
        out["runs"].append(r)
        check(f"benchmark {r['input']}: >= 15 FPS (avg and p95)", r["sustained_fps"] >= 15 and r["fps_at_p95"] >= 15,
              f"avg {r['avg_latency_ms']} ms, p95 {r['p95_latency_ms']} ms, sustained {r['sustained_fps']} FPS, "
              f"FPS@p95 {r['fps_at_p95']}, statuses {r['status_counts']}")
    return out


if __name__ == "__main__":
    print(f"OpenCV {cv2.__version__}, NumPy {np.__version__}")
    test_geometry()
    test_clip()
    test_api_adapter()
    import test_colours
    colour_report = test_colours.main(check)
    check("annotated.mp4 written and readable", cv2.VideoCapture(str(OUT / "annotated.mp4")).read()[0])
    bench_res = test_benchmark()
    passed = sum(ok for _, ok, _ in RESULTS)
    report = {"passed": passed, "total": len(RESULTS), "benchmark": bench_res,
              "colour_summary": colour_report["colour_table"][-1], "tracking_colour": colour_report["tracking"],
              "checks": [{"name": n, "ok": ok, "detail": d} for n, ok, d in RESULTS]}
    (OUT / "benchmark.json").write_text(json.dumps(report, indent=2))
    print(f"\nSUMMARY: {passed}/{len(RESULTS)} checks passed -> {OUT / 'benchmark.json'}")
    sys.exit(0 if passed == len(RESULTS) else 1)
