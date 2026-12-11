# Level 3 — Engineering Answers

**1. Hybrid architecture and sampling rate.**
Grounding runs on a single background worker thread (`AsyncGrounder`). `process_frame` only calls `poll()` (non-blocking) and `submit()` (returns in about 0.1 ms after copying the frame). A request is sent at startup, every 1 s while LOST, and every 4 s while TRACKING.
- When an answer arrives, the box is applied to the keyframe that was actually sent, not the current frame. GrabCut on that keyframe builds an HSV object/background ratio histogram.
- After that, every frame is processed locally: back-projection in a motion-predicted window, then morphology, then component selection.

Measured on an Apple M2 (CPU only), unpaced, including grounder polling and re-grounding:
- 640×480 input: avg 1.31 ms, p95 2.40 ms per frame (about 765 FPS sustained)
- 1280×720 input: avg 1.20 ms, p95 1.90 ms

Both are far above the required 15 FPS.

**2. Mask image processing.**
- Cleaning: a 3×3 elliptical open (removes speckle), then a 5×5 close (fills holes).
- Component selection: connected components are filtered by minimum area, by an area ratio of 0.33–3× the running reference area (rejects noise spikes), and by a maximum-jump gate that scales with object size and velocity (rejects teleports). Among the survivors, the one closest to the predicted position wins.
- Geometry, all from the mask: centroid from moments (pixels and normalized), tight bounding box, min-area oriented box, principal-axis angle 0.5·atan2(2μ11, μ20−μ02), area in px and %, and frame-to-frame displacement and velocity.
- Verification: `test_and_benchmark.py` renders rotated rectangles and an ellipse with 8× supersampling and compares against analytic truth. Results: centroid error ≤ 0.09 px, area error ≤ 0.35 % (ellipse 1.8 %), angle error ≤ 0.04°. On the synthetic clip, the tracked centroid error is 0.29 px mean / 0.58 px p95 against the renderer's ground truth.

**3. Failure and re-acquisition.**
- A miss is a frame where no component passes the area, jump and threshold gates. A miss moves the status to REACQUIRING; the tracker coasts on the velocity prediction while the search window grows.
- After 8 consecutive misses the status becomes LOST, with `area_px = 0` and no mask. A `found:false` answer from the grounder forces LOST immediately.
- While LOST, the tracker searches the whole frame with the stored colour model (the area gate stays on) and re-grounds every 1 s.
- A new candidate starts in REACQUIRING and needs 2 consecutive accepted masks before it becomes TRACKING.
- Test results: on the 40-frame absence segment, 0 frames had a hallucinated mask and the re-entry sequence was LOST → REACQUIRING → TRACKING. A prompt for an absent object stayed LOST on every frame.

**4. Live API readiness.**
1. `cd candidate/vision && pip install -r requirements.txt`.
2. Set `VISION_API_URL`, `VISION_API_KEY` and `VISION_MODEL` in the environment or in `candidate/vision/.env`. Any OpenAI-compatible endpoint works, and so does Gemini (`…/v1beta`, auto-detected).
3. Run `python runner.py --prompt "<description>" --video <file>` or `--live <camera index | frame dir | URL>`.

No code edits are needed. `--init-bbox` is a fallback that skips the VLM entirely.

What could still be hard:
- Targets whose colours match the background or a nearby distractor (for example a silver wrench on a steel bench), and strong lighting changes, because the local appearance model is a colour histogram.
- A VLM that returns poor boxes or very slow answers. Grounding latency only delays the first lock and does not lower the frame rate.
- The real API was exercised only against a local fake server that implements both formats, since no key was available during the build.
