# Level 3 — Step-by-Step Solution Plan & Implementation Log

**Language:** Python 3.12 (`opencv-python 5.1.0`, `numpy 2.5.5`)  
**Goal:** Build a non-blocking, high-FPS (`>= 15 FPS` on CPU) plain-English object segmentation & localization pipeline in `candidate/vision/` supporting both `--video` and `--live` modes, with pluggable VLM/LLM grounding and offline/mock testing.

---

## Step-by-Step Execution Log

### Step 1 — Create Level 3 Solutions Log & Setup Files
- **Files Created:** `assignment-solutions/level-03/solutions-level3.md`, `candidate/vision/requirements.txt`, `candidate/vision/.env.example`
- **Status:** Done

### Step 2 — Build Pluggable Async `VisionGrounder`
- **Files Created:** `candidate/vision/grounder.py` (`VisionGrounder` supporting OpenAI-compatible, Gemini REST, and offline/mock mode + `AsyncVisionGrounder` 1-worker `ThreadPoolExecutor`)
- **Status:** Done

### Step 3 — Build High-FPS Segmenter & Tracker
- **Files Created:** `candidate/vision/segmenter_tracker.py` (`clean_binary_mask`, `select_best_component`, `extract_mask_geometry`, `SegmenterTracker`, `annotate_frame`)
- **Status:** Done

### Step 4 — Build Dual-Mode Runner & Docs
- **Files Created / Updated:** `candidate/vision/runner.py` (`--video`, `--live`, `process_frame`), `candidate/vision/README.md`
- **Status:** Done

### Step 5 — Automated Verification & CPU FPS Benchmark
- **Files Created:** `candidate/vision/test_and_benchmark.py`
- **Verified Outputs:**
  - Synthetic rotated-shape geometry test: `centroid_err=(0.03, 0.02)px`, `area_err=2.26%`, `angle=31.77deg` (true `32.0deg`)
  - E2E video + live frame-dir test: `early_tracking=39/39`, `absent_lost=26/26`, `reacquired=33/33`, `avg_fps=156.02` (`p95=9.232ms`), generated `candidate/vision/out/tracks.jsonl` and `candidate/vision/out/annotated.mp4`
  - Sustained CPU FPS benchmark (`150` frames @ `640×480`): **`avg=5.41ms (184.7 FPS)`, `p95=7.17ms`** (requirement: `>= 15 FPS`)
- **Status:** Done

### Step 6 — Questionnaire & Final Commit
- **Files Created:** `candidate/notes/level-03-answers.md`
- **Status:** Done
