# Level 3: Engineering Answers

**1. Hybrid architecture and sampling rate.**
Grounding runs on a single background worker thread (`AsyncGrounder`). `process_frame` only calls `poll()` (non-blocking) and `submit()` (about 0.1 ms, copies the frame). The model is asked at startup, every 1 s while LOST, and every 4 s while TRACKING to correct drift.

When an answer arrives, it is validated as JSON and applied to the keyframe that was actually sent. GrabCut inside the box builds a brightness-normalized HSV object/background histogram. Every frame after that is local:
- back-projection inside a motion-predicted window, weighted by the named-colour prior from the prompt;
- morphology;
- scored component selection.

Measured on an Apple M2 (CPU only), the local per-frame latency is:
- 640×480: avg 6.4 ms, p95 20.1 ms (156 FPS sustained, 50 FPS at p95);
- 1280×720: avg 5.2 ms, p95 15.5 ms.

API latency is measured separately: 800 ms simulated for the mock; for a real model it is reported by `test_live_api.py`.

**2. Mask image processing.**
- **Cleaning:** a 3×3 elliptical open, then a 5×5 close.
- **Component filtering:** connected components are filtered by minimum area, by an area ratio of 0.33–3× the running reference area, and by a maximum-jump gate that scales with object size and velocity. Background-sized regions are rejected.
- **Scoring:** survivors are scored by colour confidence (mean back-projection), size similarity and distance to the predicted position. A nearby look-alike of a different shade therefore loses.
- **Geometry:** centroid from moments (pixels and normalized), tight bbox, min-area oriented box, principal-axis angle 0.5·atan2(2μ11, μ20−μ02), area in px and %, displacement and velocity. All of these come from the mask, never from the model's box.
- **Verification:** analytic-truth tests give centroid ≤ 0.09 px, area ≤ 0.35 % and angle ≤ 0.04°.
- **Colour recognition:** 14 colours, red hue wrap-around, black, white and grey decided separately from saturation and brightness. Over 672 synthetic queries and 4 lighting conditions: precision 0.986, recall 0.929, false-positive rate on absent colours 0.018.

**3. Failure and re-acquisition.**
- A miss (no component passes the gates) moves the status to REACQUIRING, and the tracker coasts on the velocity prediction.
- After 8 misses the status becomes LOST: `area_px = 0` and no mask.
- A model answer of "not found" forces LOST. A failed or invalid API reply keeps the current state and the request is retried. No position is ever invented.
- While LOST, the tracker searches the whole frame with the stored model and asks the model again every 1 s. A new candidate needs 2 consecutive accepted masks before it becomes TRACKING.
- Tests: 0 frames with a false mask across all absence segments, and a clean LOST → REACQUIRING → TRACKING on re-entry. With a yellow look-alike 70 px from an orange target, 0 frames locked onto the distractor, and the mask was kept through a half-occlusion.

**4. Live API readiness.**
1. `cd candidate/vision && pip install -r requirements.txt`.
2. Set `VISION_API_URL`, `VISION_API_KEY` and `VISION_MODEL` in the terminal, or in a git-ignored `.env`. OpenAI-compatible and Gemini endpoints are both supported, and the format is auto-detected.
3. Optionally run `python test_live_api.py`.
4. Run `python runner.py --prompt "<description>" --video <file>` or `--live <camera | dir | URL>`.

Model replies are validated (schema, ranges, confidence ≥ 0.35). Timeouts and HTTP 429/5xx are retried, and the key is redacted from every error.

**Not yet verified:** no real model call has been made, because no key was available. The connector has only been tested against a local fake server that implements both wire formats.

**Edge cases:**
- Targets with the same shade as the background or a neighbouring object.
- Strong over- or under-exposure.
- Faces and people whose colours are close to the background. These are tracked by colour between re-groundings.
