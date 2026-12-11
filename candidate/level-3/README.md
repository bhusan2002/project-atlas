# Level 3: Prompt-Driven Object Segmentation and Localization

This folder only indexes Level 3. All Level 3 code lives in [../vision/](../vision/), as `assessment/level-03/TASK.md` requires. Do not move it. Setup and usage are in [../vision/README.md](../vision/README.md).

| File | Purpose |
|---|---|
| [../vision/grounder.py](../vision/grounder.py) | Gemini / OpenAI-compatible async grounding, offline mock, response validation |
| [../vision/segmenter_tracker.py](../vision/segmenter_tracker.py) | GrabCut initialisation, fast colour-model tracker, TRACKING / REACQUIRING / LOST |
| [../vision/geometry.py](../vision/geometry.py) | mask cleaning, component selection, centroid / bbox / orientation / area |
| [../vision/colors.py](../vision/colors.py) | 14-colour HSV engine, lighting correction, calibration profiles |
| [../vision/pipeline.py](../vision/pipeline.py) | `process_frame(frame, timestamp, description)` |
| [../vision/runner.py](../vision/runner.py) | CLI: `--prompt` with `--video` or `--live` |
| [../vision/colour_live.py](../vision/colour_live.py) | live Mac camera colour tools (all / detect / labels / calibrate / sample) |
| [../vision/test_and_benchmark.py](../vision/test_and_benchmark.py), [../vision/test_colours.py](../vision/test_colours.py), [../vision/test_live_api.py](../vision/test_live_api.py) | tests and FPS benchmark |
| [../vision/out/](../vision/out/) | `tracks.jsonl`, `annotated.mp4`, `benchmark.json`, `colour_report.json` |
| [../notes/level-03-answers.md](../notes/level-03-answers.md) | questionnaire answers |

```bash
cd candidate/vision && source .venv/bin/activate
python test_and_benchmark.py
python colour_live.py all
python runner.py --prompt "Find the person's face." --live 0 --grounder api --display
```
