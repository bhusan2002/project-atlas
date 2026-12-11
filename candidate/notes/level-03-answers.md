# Level 3 Engineering Questionnaire Answers

1. **Hybrid Architecture & Sampling Rate**:
   I decoupled plain-English VLM/LLM grounding from the per-frame loop using `AsyncVisionGrounder` (`candidate/vision/grounder.py`) backed by a 1-worker `ThreadPoolExecutor`, which submits grounding jobs on startup, periodic keyframes (every 45 frames), or lost-track re-acquisition and is polled non-blockingly on each frame. The fast local loop (`candidate/vision/segmenter_tracker.py`) propagates an appearance model (HSV 2D backprojection + Lab distance) inside a velocity-predicted ROI, sustaining **184.7 FPS (`avg = 5.41 ms`, `p95 = 7.17 ms`)** at `640×480` on CPU.

2. **Mask Image Processing**:
   Each frame's raw binary mask undergoes morphological `MORPH_OPEN` and `MORPH_CLOSE` (`5×5` elliptical kernel) followed by connected-component selection (`cv2.connectedComponentsWithStats`) scored by area similarity and proximity to the predicted centroid. From the cleaned binary mask, `extract_mask_geometry` computes `area_px`, `area_pct`, `centroid_px` / `centroid_norm`, tight `bbox`, and principal-axis `orientation_deg` via `cv2.moments(..., binaryImage=True)`, verified on a synthetic `32.0°` rotated rectangle (`centroid_err = (0.03, 0.02) px`, `area_err = 2.26%`, `angle = 31.77°`).

3. **Failure & Re-Acquisition Handling**:
   `SegmenterTracker` rejects impossible frame-to-frame teleports (`jump > 0.30 * diag` while `TRACKING`) and minimum/maximum area outliers without hallucinating a mask; when no valid component exists, it transitions `TRACKING → REACQUIRING` and then `LOST` (`area_px = 0`). During `REACQUIRING` and `LOST`, `AsyncVisionGrounder` continues polling asynchronously so that when the object re-enters (verified in `test_and_benchmark.py`: `39/39` tracked → `26/26` `LOST` → `33/33` re-acquired), the appearance model re-initializes cleanly.

4. **Live API Readiness**:
   The evaluator can set `VISION_API_URL`, `VISION_API_KEY`, `VISION_MODEL`, and `VISION_API_PROVIDER` (`openai` or `gemini`, or copy `candidate/vision/.env.example` to `.env`) and run `python candidate/vision/runner.py --prompt "<description>" --video <file>` or `--live <camera|frame_dir|stream>` with zero code changes. An edge case that can still challenge the local tracker is a target whose color/luminance closely matches the background under rapid lighting shifts—though periodic async VLM keyframe re-syncs mitigate long-term drift.

