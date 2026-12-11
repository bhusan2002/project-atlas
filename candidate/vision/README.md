# Level 3: Prompt-Driven Object Segmentation & Localization

This pipeline finds an object described in plain English, segments it to a binary mask, and tracks it at high frame rate. A slow VLM grounds the description in a background thread. A fast local loop (GrabCut, then colour back-projection, then mask cleaning, then geometry from image moments) runs on every frame and never waits for the VLM.

## Quick start (under 2 minutes)

```bash
cd candidate/vision
python3 -m venv .venv && source .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -r requirements.txt                          # opencv-python, numpy

# 1) Verify everything offline (no key): geometry unit test, sample clip, API adapter, FPS benchmark
python test_and_benchmark.py                             # exit code 0 = all checks pass, ~25 s

# 2) Plug in the live API: no code edits
cp .env.example .env    # then fill in VISION_API_URL / VISION_API_KEY / VISION_MODEL (or export them)

# 3) Run on a video file or a live stream
python runner.py --prompt "the red coffee mug near the left edge" --video clip.mp4
python runner.py --prompt "the person holding a backpack" --live 0            # webcam index
python runner.py --prompt "the silver wrench" --live ./frames/                # directory of frames
python runner.py --prompt "..." --live rtsp://host/stream                     # HTTP/RTSP URL
```

Outputs go to `out/tracks.jsonl` (one JSON object per frame) and `out/annotated.mp4` (overlay). Add `--display` for a live preview window.

### Useful flags
| flag | meaning |
|---|---|
| `--grounder auto\|api\|mock` | `auto` (the default) uses the API when `VISION_API_URL` and `VISION_API_KEY` are set, otherwise the offline mock |
| `--mock` | offline mock grounder (colour-word heuristic with simulated latency; for testing only, it is not a VLM) |
| `--init-bbox X Y W H` | skip the VLM: start from a box (for example one pasted from a web-chat VLM answer) |
| `--no-realtime` | process files as fast as possible. By default, file and directory input is paced at its native FPS, like a live feed, so a slow VLM reply refers to the frame it was asked about |
| `--reground-ms 4000` | periodic re-grounding interval while tracking (drift correction) |
| `--work-width 640` | processing resolution. Output coordinates are always in original-frame pixels |
| `--no-video`, `--max-frames N`, `--out DIR` | output control |

## Architecture

```
frame ──► process_frame(frame, timestamp_ms, description) ──► record (+ mask)
            │ 1. poll grounder (non-blocking) ── result? ─► GrabCut on the KEYFRAME that was sent
            │                                               ─► HSV ratio histogram (object / background)
            │ 2. tracker.step(frame):  back-projection in a motion-predicted search window
            │        ─► threshold ─► open 3x3 / close 5x5 ─► connected components
            │        ─► reject teleports (max jump) and area spikes (0.33x–3x reference) ─► mask
            │ 3. maybe submit grounding (background thread): startup, every 1 s while LOST,
            │        every 4 s while TRACKING
            └ 4. geometry from the mask: centroid (px + norm), tight bbox, min-area OBB,
                 principal-axis angle 0.5·atan2(2μ11, μ20−μ02), area px / %, displacement, velocity
```

| file | role |
|---|---|
| `grounder.py` | `VisionGrounder` backends: `ApiGrounder` (OpenAI-compatible `chat/completions` or Gemini `generateContent`, configured from environment variables or `.env`), `MockGrounder` (offline), `ManualGrounder`. `AsyncGrounder` runs one background worker thread with `submit()` and `poll()`, and contains every error. Uses a strict JSON prompt: `{"found", "box_2d":[ymin,xmin,ymax,xmax] 0-1000, "confidence"}` |
| `segmenter_tracker.py` | GrabCut initialisation, ratio-histogram back-projection tracker, and the status machine |
| `geometry.py` | `clean_mask`, `select_component`, `mask_geometry`: every metric is computed from the binary mask, never from the VLM box |
| `pipeline.py` | `VisionPipeline.process_frame()`, the single core API that every input mode uses |
| `runner.py` | CLI (`--video` / `--live`), JSONL writer, overlay renderer |
| `test_and_benchmark.py` | automated verification and FPS benchmark, which writes `out/benchmark.json` |

**Status:** `LOST` means there is no target (`area_px = 0`, no mask). `REACQUIRING` means a candidate was found but is not confirmed yet, or the tracker is coasting through a short miss of up to 8 frames. `TRACKING` means at least 2 consecutive masks were accepted. When the grounder answers `found: false`, the track is dropped immediately.

**Angle convention:** image coordinates (x right, y down). `orientation_deg` is the major axis measured from +x towards +y, in the range (−90, 90].

### Per-frame record (`out/tracks.jsonl`)
`frame_idx, timestamp_ms, status, centroid_px, centroid_norm, bbox [x,y,w,h], obb {center,size,angle_deg}, orientation_deg, elongation, area_px, area_pct, displacement_px, velocity_px_s, latency_ms, fps_instant, vlm_sync_age_ms, vlm_busy`

`vlm_sync_age_ms` is the current frame timestamp minus the timestamp of the frame the latest grounding answer was computed on.

## Measured results (Apple M2, CPU only, OpenCV 5.1.0, Python 3.13)

These numbers come from `python test_and_benchmark.py`: 48/48 checks passed. The full report is in `out/benchmark.json`.

| check | result |
|---|---|
| geometry: 5 rotated rectangles plus an ellipse vs analytic truth | centroid error ≤ 0.09 px, area error ≤ 0.35 % (ellipse 1.8 %), angle error ≤ 0.04° |
| sample clip `--video` (240 frames, 640×480, 40-frame absence, mock latency 0.8 s) | LOST → REACQUIRING → TRACKING at startup and after re-entry. 0 hallucinated frames while absent. Centroid error mean 0.29 px (p95 0.58 px). Angle error mean 0.19° |
| same clip via `--live <frame dir>` | same status sequence, centroid error mean 0.19 px |
| prompt for an object that is not present | LOST with `area_px = 0` on all 60 frames |
| API adapter against a local fake OpenAI and Gemini server | request format, auth header and JSON parsing correct; `found:false` handled; connection errors contained; `submit()` returns in 0.1 ms |
| **FPS, 640×480 input** | **avg 1.31 ms, p95 2.40 ms per frame, sustained ≈ 765 FPS** |
| **FPS, 1280×720 input** (downscaled to 640 wide) | **avg 1.20 ms, p95 1.90 ms, sustained ≈ 834 FPS** |

FPS numbers vary by about ±30 % between runs and machines. The required floor is 15 FPS.

## Limitations (honest)
- **The appearance model is a colour histogram.** It is fast and robust to rotation and deformation. It is weak when the target has the same colours as the background or as a nearby distractor (for example grey or silver objects on grey backgrounds), and under strong lighting changes. Periodic re-grounding every 4 s and the background-ratio histogram reduce this but do not remove it.
- **The sample clip is synthetic** and has a well-separated colour target, so its accuracy numbers are an upper bound. Real footage will be noisier.
- **The real API path was tested only against a local fake server** that implements both wire formats. No live key was available during the build. Models that ignore the JSON instruction are handled with tolerant parsing (JSON is extracted from prose or a code fence), and a parse failure counts as "not found".
- **The mock grounder is a colour-word heuristic** for offline testing only. It cannot ground prompts like "the person holding a backpack". That needs the live API.
- **Single target.** Multiple identical objects are disambiguated only by the VLM box and by motion continuity.
