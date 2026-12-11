# Level 3 — Live Prompt-Driven Object Segmentation & Localization

## Setup
```bash
pip install -r candidate/vision/requirements.txt
```

## Live API Configuration
Set environment variables (or copy `.env.example`):
- `VISION_API_URL`: OpenAI-compatible chat/completions endpoint
- `VISION_API_KEY`: API key
- `VISION_MODEL`: Vision-capable model name (e.g., `gpt-4o-mini`)

If `VISION_API_KEY` is unset (or `--offline` is passed), `VisionGrounder` automatically uses its deterministic offline grounder.

## Run
```bash
# Video file
python candidate/vision/runner.py --prompt "the red coffee mug" --video path/to/video.mp4

# Live camera or frame directory
python candidate/vision/runner.py --prompt "the silver wrench" --live 0
```
Outputs are written to `candidate/vision/out/tracks.jsonl` and `candidate/vision/out/annotated.mp4`.

## Verify & Benchmark
```bash
python candidate/vision/test_and_benchmark.py
```
