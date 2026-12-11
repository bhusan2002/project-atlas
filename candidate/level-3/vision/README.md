# Level 3: Prompt-Driven Object Segmentation & Localization

A hybrid pipeline that finds an object described in plain English, segments it to a binary mask, and tracks it at high frame rate.

- A **vision-language model** (OpenAI-compatible or Gemini) grounds the description in a background thread and returns a validated JSON box.
- A **fast local OpenCV loop** runs on every frame and never waits for the model: GrabCut in the box, then a lighting-normalized HSV colour model with a named-colour prior, then mask cleaning, connected components, and geometry from image moments.
- The model is asked again periodically to correct drift, and every second while the object is lost.

## Install (under 2 minutes)

```bash
cd candidate/vision
python3 -m venv .venv && source .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -r requirements.txt                          # opencv-python, numpy (nothing else)
python test_and_benchmark.py                             # offline: 67 checks, ~70 s, exit 0 = all pass
```

## Configure the real vision API (no code edits)

The pipeline reads only `VISION_API_URL`, `VISION_API_KEY` and `VISION_MODEL`, from the environment or from `candidate/vision/.env`. `.env` is excluded from git. Never commit keys.

```bash
# Option A: current terminal only (recommended; the key is not saved to a file or to shell history)
export VISION_API_URL="https://api.openai.com/v1"          # any OpenAI-compatible /v1 endpoint
export VISION_MODEL="gpt-4o-mini"
read -s "VISION_API_KEY?Paste API key: " && export VISION_API_KEY && echo     # zsh; bash: read -s -p "Key: " VISION_API_KEY

# Gemini instead (format is auto-detected from the URL)
export VISION_API_URL="https://generativelanguage.googleapis.com/v1beta"
export VISION_MODEL="gemini-2.0-flash"

# Option B: file
cp .env.example .env && chmod 600 .env                    # then edit the three values

python test_live_api.py        # REAL model calls: face / dark blue bottle / orange box / red object / negative
```

Optional settings:
| variable | default | meaning |
|---|---|---|
| `VISION_API_FORMAT` | auto | `openai` or `gemini` |
| `VISION_API_TIMEOUT` | 20 | seconds per request |
| `VISION_API_RETRIES` | 1 | retries on timeouts, HTTP 408/409/429/5xx |
| `VISION_MIN_CONFIDENCE` | 0.35 | model boxes below this confidence are rejected |
| `VISION_JSON_MODE` | 1 | ask for JSON mode; it is switched off automatically if the endpoint answers HTTP 400 |

## Run

```bash
python runner.py --prompt "Find the person holding a backpack." --video clip.mp4 --display   # video file
python runner.py --prompt "Find a person's face." --live 0 --display                          # webcam
python runner.py --prompt "the dark blue bottle" --live ./frames/                             # frame directory
python runner.py --prompt "..." --live rtsp://host/stream                                     # stream URL
python runner.py --prompt "the orange rectangular object" --video clip.mp4 --mock             # offline, colour prompts only
python runner.py --prompt "..." --video clip.mp4 --init-bbox 100 80 60 120                    # no model: start from a box
```

Outputs go to `out/tracks.jsonl` (one JSON object per frame) and `out/annotated.mp4` (mask, contour, crosshair, orientation arrow, status badge, FPS, VLM age).

| flag | meaning |
|---|---|
| `--grounder auto\|api\|mock` | `auto` (default) uses the API when the URL and key are set, otherwise the mock. `api` fails loudly if the credentials are missing |
| `--no-realtime` | process files as fast as possible. By default, files and frame directories are paced at their native FPS, like a live feed. Keep the default with a real model, otherwise a short clip can end before the first answer arrives |
| `--reground-ms 4000` | drift-correction interval while tracking |
| `--work-width 640` | processing width. Output coordinates are always in original-frame pixels |
| `--mock-latency 0.8`, `--no-video`, `--max-frames N`, `--out DIR`, `--display` | |

## How it works

```
frame ─► process_frame(frame, timestamp_ms, description)
   1. poll the grounder (non-blocking). A new validated box arrives:
        GrabCut inside the box on the KEYFRAME that was sent ─► object mask
        ─► HSV ratio histogram (object vs surroundings), on brightness-normalized V
   2. tracker.step(frame), every frame, ~1-6 ms:
        back-projection in a motion-predicted window
        × named-colour prior from the prompt ("dark blue" pixels keep full weight, others ×0.4)
        ─► threshold ─► open 3×3 / close 5×5 ─► connected components
        ─► reject teleports (max jump) and area spikes (0.33–3× the reference area)
        ─► choose by colour confidence + size similarity + distance to the prediction
   3. ask the model again (background thread): at startup, every 1 s while LOST, every 4 s while TRACKING
   4. geometry from the MASK: centroid (px and normalized), tight bbox, min-area oriented box,
      principal-axis angle 0.5·atan2(2μ11, μ20−μ02), area px / %, displacement, velocity
```

**Status:** `LOST` means no target (`area_px = 0`, no mask). `REACQUIRING` means a candidate is not yet confirmed, or the tracker is coasting through a miss of up to 8 frames. `TRACKING` means at least 2 consecutive accepted masks. When the model answers "not found", the track is dropped. When the model fails or returns an invalid reply, the current state is kept and the request is retried later. No position is ever invented.

| file | role |
|---|---|
| `grounder.py` | `ApiGrounder` (OpenAI-compatible and Gemini; structured JSON prompt asking for description, `box_2d`, `box_norm`, confidence and attributes; `validate_response`; retry, timeout and JSON-mode fallback; key only in a header and redacted from errors), `MockGrounder`, `ManualGrounder`, `AsyncGrounder` (one worker thread) |
| `colors.py` | configurable `COLOUR_RULES` table (14 colours), prompt colour parsing, brightness normalization, `find_colour_object` |
| `segmenter_tracker.py` | GrabCut initialisation, back-projection tracker with the colour prior, status machine |
| `geometry.py` | `clean_mask`, `select_component` (scored by colour confidence, size and position), `mask_geometry` |
| `pipeline.py` | `VisionPipeline.process_frame()`, the single API used by every input mode |
| `runner.py` | CLI, JSONL writer, overlay renderer |
| `test_and_benchmark.py` | all offline checks plus the FPS benchmark, written to `out/benchmark.json` |
| `test_colours.py` | colour precision/recall, lighting and distractor tracking tests, written to `out/colour_report.json` |
| `test_live_api.py` | real model test. It runs only when credentials are set, otherwise it prints SKIPPED |

### Colour recognition (`colors.py`)
- **Colours:** red, dark red, orange, yellow, green, light blue, blue, dark blue, purple, pink, white, black, grey, brown. Aliases include navy, maroon, cyan, silver, gray and more.
- **Ordered rules:** each pixel gets the first matching rule. Black, white and grey are decided first from saturation and brightness only, because hue is meaningless there. Chromatic colours are then split by hue band and by shade.
- **Red wrap-around:** red uses two hue intervals, 0–7 and 165–179.
- **Lighting:** brightness is normalized with a partial gain (power 0.75, clamped to 0.9–1.6×).
- **Strict shades:** "blue" does not return a navy object. Components the size of the background are rejected.

## Measured results (Apple M2, CPU only, OpenCV 5.1.0, Python 3.13)
All numbers come from `python test_and_benchmark.py`: **67/67 checks passed**.

| test | result |
|---|---|
| geometry vs analytic truth (5 rotated rectangles + ellipse) | centroid ≤ 0.09 px, area ≤ 0.35 % (ellipse 1.8 %), angle ≤ 0.04° |
| sample clip, `--video` and `--live <dir>` (40-frame absence) | LOST → REACQUIRING → TRACKING at startup and on re-entry; 0 frames with a false mask; centroid error 0.2–0.3 px |
| **colour recognition**: 672 queries over pairs, palettes, absence, similar backgrounds and multiple objects × 4 lighting conditions | **precision 0.986, recall 0.929, false-positive rate on absent colours 0.018**; pixel precision 1.000, pixel recall 0.991 |
| by lighting (precision / recall) | normal 1.000 / 1.000 · dim 0.6× 0.974 / 0.899 · bright 1.25× 0.972 / 0.839 · uneven 0.994 / 0.976 |
| tracking: orange target, yellow look-alike 70 px away, half occlusion, disappearance | 0 frames locked onto the distractor; mask kept through 20/20 occluded frames; 0 masks while absent; re-acquired; centroid error 0.06 px |
| API connector against a local fake OpenAI and Gemini server | request format and auth correct; HTTP 503 retried; HTTP 401 reported with the key redacted; malformed, out-of-range, low-confidence and whole-frame boxes rejected |
| **FPS, 640×480** (local loop; grounding is asynchronous) | **avg 6.4 ms, p95 20.1 ms per frame, 156 FPS sustained, 50 FPS at p95** |
| **FPS, 1280×720** | **avg 5.2 ms, p95 15.5 ms, 190 FPS sustained, 64 FPS at p95** |
| API latency, measured separately | mock: 800 ms (simulated). Real model: measured by `test_live_api.py` when a key is present |

**Real API status:** no real model call has been made yet, because no credentials were available. Face and person prompts need the real API: the offline mock only understands colour words and answers "not found" for anything else.

## Limitations
- The local tracker follows colour. Objects that have the **same shade** as the background, or as an adjacent object, cannot be separated by colour. Re-grounding with the model and GrabCut reduce this but do not remove it.
- Under strong under- or over-exposure, borderline shades get misclassified (orange/brown, white/grey). Recall falls to about 0.84 at 1.25× over-exposure, where channels clip and hue actually shifts.
- Faces and people are tracked by their colour histogram after the model grounds them, so a background with similar skin or clothing colours can cause drift until the next re-grounding (4 s).
- This OpenCV 5.1 build has no Haar or HOG detectors, so there is no offline face or person detection.
- All colour and tracking tests use synthetic images. The accuracy numbers are best-case.

## Live colour tools (Mac camera) and calibration
```bash
python colour_live.py labels                          # see what the classifier assigns to every pixel
python colour_live.py detect --colour "dark blue"     # live detection (mask, bbox, centroid, confidence); press c to calibrate
python colour_live.py detect --colour orange --track  # through the full tracker (TRACKING / REACQUIRING / LOST)
python colour_live.py calibrate --name "my mug"       # SPACE, drag a box, ENTER: saves colour_profiles.json (reloaded automatically)
python colour_live.py sample --colour white           # saves a labelled webcam sample to samples/; test_colours.py scores it
```
Lighting correction (`colors.LIGHTING`): 3×3 Gaussian denoise, mild grey-world white balance (50 %, ±12 %), white-patch brightness gain (capped 0.85–1.25×), and 50 % CLAHE on V for detection. The tracker skips CLAHE. Objects are chosen by colour fraction (majority vote, including shadow siblings), solidity, size and previous position. Touching objects are split by watershed. Candidates with confidence below 0.55 are reported as not found.

Latest `test_and_benchmark.py` run: **68/70 checks**. Two recall checks fail:
- overall detection recall is 0.833 (target 0.85);
- normal-light recall is 0.897 (target 0.95).

Precision is 0.956 and the false-positive rate on absent colours is 0.054. The 14-colour confusion-matrix accuracy is 0.931 over 8 lighting conditions. Speed at 640×480: 138.6 FPS sustained, p95 21.4 ms. No real webcam samples have been evaluated yet.
