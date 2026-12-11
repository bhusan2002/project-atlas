# Level 3 Engineering Questionnaire (~3 minutes)

Save your brief answers to `candidate/notes/level-03-answers.md` and commit them with your `candidate/vision/` implementation. Two to four sentences per question is plenty.

1. **Hybrid Architecture & Sampling Rate**: How did you decouple slow plain-English VLM/LLM grounding from your fast per-frame segmentation loop, and what sustained FPS / p95 frame latency did you measure?
2. **Mask Image Processing**: What morphological cleaning and geometric calculations (centroid, orientation angle, area, jitter filtering) do you run on the binary segmentation mask, and how did you verify their accuracy?
3. **Failure & Re-Acquisition Handling**: How does your pipeline detect drift or object absence (`LOST`) without hallucinating a mask, and how does it re-acquire cleanly when the object returns?
4. **Live API Readiness**: How should the evaluator plug in their live API key, plain-English prompt, and unseen video or frame stream right now, and what edge case could still challenge your pipeline?

<!-- Answers are given in`candidate/notes/level-03-answers.md` folder  --> 