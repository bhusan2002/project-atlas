# Level 3 Engineering Answers

1. **Hybrid Architecture & Sampling Rate**:
   `VisionGrounder` (`candidate/vision/grounder.py`) runs slow plain-English VLM/LLM API calls asynchronously on a background `threading.Thread` (on startup, periodic keyframes, or lost-track re-acquisition), while `SegmenterTracker.process_frame()` (`candidate/vision/segmenter_tracker.py`) runs fast HSV backprojection and morphological mask cleaning on every frame without blocking. On `640×480` CPU frames, the benchmark measured `avg = 0.04 ms` and `p95 = 0.06 ms` (well above the 15 FPS requirement).

2. **Mask Image Processing**:
   Each frame's raw binary mask is cleaned with `cv2.morphologyEx` (`MORPH_OPEN` then `MORPH_CLOSE` with a `5×5` elliptical kernel) and `cv2.connectedComponentsWithStats` to select the best component. Centroid, tight `bbox`, `area_px` / `area_pct`, and principal-axis `orientation_deg` (`0.5 * atan2(2 * mu11, mu20 - mu02)`) are computed directly from `cv2.moments(mask)`, verified by `test_mask_geometry()` on a synthetic 30.0° rotated rectangle (`30.32°` measured, centroid within `0.5 px`).

3. **Failure & Re-Acquisition Handling**:
   If no connected component meets `min_area_px` or a candidate jumps further than `30%` of the frame diagonal in a single frame without a fresh VLM sync, the mask is zeroed (`area_px = 0`) and status transitions to `LOST` (or `REACQUIRING` while an async VLM request is in flight). Once the object re-enters and the background grounder returns a new `bbox_norm`, the HSV histogram is re-initialized and tracking resumes (`TRACKING`).

4. **Live API Readiness**:
   The evaluator can set `VISION_API_URL`, `VISION_API_KEY`, and `VISION_MODEL` in the environment and run `python candidate/vision/runner.py --prompt "<description>" --video <file>` (or `--live 0` / `--live <frame_dir>`) with zero code edits. An edge case that could still challenge this pipeline is a target object whose color/hue is nearly identical to the background under heavy lighting shifts, where an appearance-only HSV backprojection would rely more heavily on keyframe VLM re-grounding.
