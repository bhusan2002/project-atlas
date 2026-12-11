# Level 3 — Live Prompt-Driven Object Segmentation & Localization

Independent CPU-only Computer Vision pipeline supporting **both** video files (`--video`) and live streams/cameras/frame directories (`--live`) with pluggable async VLM/LLM grounding (`OpenAI-compatible`, `Gemini REST`, or offline `mock`).

## 1. Quick Setup (< 2 Minutes)

```bash
pip install -r candidate/vision/requirements.txt
```

*(Dependencies: `opencv-python>=4.8.0`, `numpy>=1.24.0`)*

## 2. Live API Configuration (Zero Code Edits)

Copy `candidate/vision/.env.example` to `candidate/vision/.env` (or export environment variables):

```bash
# OpenAI-compatible example
VISION_API_PROVIDER=openai
VISION_API_URL=https://api.openai.com/v1/chat/completions
VISION_API_KEY=<your-key>
VISION_MODEL=gpt-4o-mini
```

Or for Gemini REST:
```bash
VISION_API_PROVIDER=gemini
VISION_API_URL=https://generativelanguage.googleapis.com/v1beta/models/gemini-2.0-flash:generateContent
VISION_API_KEY=<your-key>
VISION_MODEL=gemini-2.0-flash
```

*(If `VISION_API_KEY` is unset, `VisionGrounder` automatically runs in offline `mock` mode.)*

## 3. Run Commands

- **Video file mode:**
  ```bash
  python candidate/vision/runner.py --prompt "the red coffee mug" --video path/to/video.mp4
  ```
- **Live webcam / stream / frame directory mode:**
  ```bash
  python candidate/vision/runner.py --prompt "the silver wrench" --live 0 --show
  python candidate/vision/runner.py --prompt "the blue box" --live path/to/frames_dir
  ```
- **Run verification tests & CPU FPS benchmark:**
  ```bash
  python candidate/vision/test_and_benchmark.py
  ```

## 4. Outputs
- `candidate/vision/out/tracks.jsonl` — Per-frame JSONL (`frame_idx`, `timestamp_ms`, `status`, `centroid_px`, `centroid_norm`, `bbox`, `orientation_deg`, `area_px`, `area_pct`, `fps_instant`, `vlm_sync_age_ms`)
- `candidate/vision/out/annotated.mp4` — Visual overlay with mask, contour, centroid crosshair, principal-axis arrow, status badge, and live FPS
