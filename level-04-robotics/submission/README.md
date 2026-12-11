# Level 4 Submission

This submission contains an evidence-based architecture, a unified control abstraction, a runnable standard-library Python simulator/CLI, automated tests, and generated command/feedback traces.

## Run in under two minutes

```powershell
cd level-04-robotics\submission
python -m unittest discover -s tests -v
python cli.py demo --trace out\weld-cycle.jsonl
python cli.py demo --fault gas --trace out\fault-cycle.jsonl
```

Use `py` instead of `python` when required on Windows. No third-party packages or hardware are needed.

## Contents

- `capability-inventory.md` - documented device capabilities and limitations with manual/page citations.
- `architecture.md` and `architecture.svg` - electrical, network, ownership, signal direction, safety, and alternative architecture.
- `control-abstraction.md` - operations, units, frames, feedback, adapter mapping, and failure semantics.
- `pseudocode.md` - command flow and complete weld-cycle pseudocode.
- `conclusion.md` - evidence, assumptions, tested behavior, limitations, and deployment work.
- `weldcell/` and `cli.py` - executable workcell simulation.
- `tests/` - baseline, Anybus map, interlock, and injected-fault tests.
- `out/` - generated successful and fault command/feedback traces.

The manufacturer PDFs remain in `../documentation/`. `architecture.svg` is a clean digital reference for the requested paper sketch; the candidate should redraw it and add photos/scans before a submission process that strictly requires original handwriting.
