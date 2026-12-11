# Level 3 — Engineering Answers

**1. Hybrid architecture & sampling rate.**
The VLM never runs inside the frame loop. `AsyncGrounder` owns a background thread with at
most one request in flight. The loop only calls a non-blocking `submit()` (at startup, every
3 s as a drift-check keyframe, and every 1 s while LOST) and a non-blocking `poll()`. The
worker also turns the VLM box into a pixel mask (GrabCut) and a colour model, so the fast
loop just swaps the model in. Per frame, the fast loop runs a 1152-bin HSV likelihood lookup
inside a search window around the motion-predicted position, then morphology and moments.
Measured on a 2-core CPU at 640×480: **~500 FPS, avg 1.96 ms, p95 2.09 ms per frame**
(`out/benchmark.json`). During the clip test 4 mock-VLM calls of ~400 ms ran in the background
while frame p95 stayed at 2.5 ms.

**2. Mask image processing.**
Threshold of the blurred probability map → morphological open (removes speckle) → close
(fills holes) → the single best connected component, scored by size, distance to the
predicted position and similarity to the previous area. Geometry comes only from that mask
via image moments: centroid = (m10/m00, m01/m00), principal-axis angle = ½·atan2(2μ11, μ20−μ02),
tight bbox from the mask pixels, oriented box from `minAreaRect`, and area in px and % of frame.
Jitter and noise filtering: blobs that jump much further than the predicted motion, or grow or
shrink more than 3× in one frame, are rejected as spikes. Verified with synthetic rotated
rectangles and an ellipse against exact ground truth: centroid ≤ 0.04 px, area ≤ 1.1 %,
angle ≤ 0.02°. In the moving clip: median 0.32 px and 0.35°.

**3. Failure & re-acquisition.**
A frame only counts as found if the blob passes the gates and has a high mean object
probability. A miss gives `REACQUIRING` with no mask reported, and 8 misses give `LOST` with
`area_px = 0`. Nothing is extrapolated, so no mask is invented. Two "not visible" answers in a
row from the VLM also force `LOST`. While LOST, the loop searches the whole frame (only
accepting a confident, plausibly sized blob) and asks the VLM again every second. A re-found
object must be consistent for 3 frames (`REACQUIRING`) before it goes back to `TRACKING`. The
test clip shows LOST for the whole absence with 0 masked frames, then TRACKING again 67 ms
after re-entry. Drift: when a keyframe VLM box disagrees with where the tracker was on that
same frame, the VLM wins and the model is rebuilt.

**4. Live API readiness.**
`cp candidate/vision/.env.example candidate/vision/.env`, fill in `VISION_API_URL`,
`VISION_API_KEY` and `VISION_MODEL` (OpenAI-compatible or Gemini, auto-detected), then run
`python runner.py --prompt "<description>" --video <file>` or `--live <0|url|frame_dir>`.
No code edits are needed. Both request formats were tested against a local fake server.
Edge cases that could still challenge it: a target with the same colours as the background
or a nearby look-alike (e.g. "the left one of two identical red mugs"), and grey/silver
objects on grey scenes. The local model is colour-based, so it relies on VLM keyframes to
correct those. A slow or rate-limited API only delays the first lock; it never slows the
frame loop.
