"""
ATLAS-6R Black Box — persistent shift handover (stdlib only).

The knowledge lives in handover.json next to this file, so it survives process
restarts and can be read by a person, a script, or pasted into a fresh AI chat.

Usage:
  python candidate/black-box/blackbox.py summary          # one-screen briefing (start here)
  python candidate/black-box/blackbox.py facts            # verified facts + citations
  python candidate/black-box/blackbox.py claims           # outdated / false claims + the truth
  python candidate/black-box/blackbox.py search <word>    # e.g. search speed, search MC-412
  python candidate/black-box/blackbox.py note "<text>"    # append a dated note (persisted)
  python candidate/black-box/blackbox.py export           # regenerate handover.md
"""

import datetime
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
STORE = HERE / "handover.json"
MD = HERE / "handover.md"


def load():
    return json.loads(STORE.read_text(encoding="utf-8"))


def save(data):
    tmp = STORE.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(STORE)  # atomic on the same filesystem


def fmt_fact(f):
    return f"[{f['id']}] VERIFIED: {f['fact']}\n      sources: {'; '.join(f['sources'])}"


def fmt_claim(c):
    return (f"[{c['id']}] {c['status'].upper()}: \"{c['claim']}\"\n"
            f"      from: {c['origin']}\n      truth: {c['truth']}\n"
            f"      sources: {'; '.join(c['sources'])}")


def summary(d):
    out = [f"ATLAS BLACK BOX — {d['workcell']} (updated {d['updatedAt']} by {d['updatedBy']})", "",
           "CURRENT STATE:"]
    out += [f"  - {k}: {v}" for k, v in d["currentState"].items()]
    out += ["", "DO NOT REPEAT (debunked):"]
    out += [f"  - [{c['id']}] {c['status']}: {c['claim']}" for c in d["debunkedClaims"]]
    out += ["", "NEXT ACTIONS:"] + [f"  - {a}" for a in d["nextActions"]]
    if d.get("notes"):
        out += ["", "NOTES:"] + [f"  - {n['at']}: {n['text']}" for n in d["notes"]]
    return "\n".join(out)


def to_markdown(d):
    lines = [f"# ATLAS-6R Black Box Handover — {d['workcell']}", "",
             f"_Updated {d['updatedAt']} by {d['updatedBy']}. Generated from `handover.json` "
             f"by `blackbox.py export` — edit the JSON, not this file._", "",
             "## Current state", ""]
    lines += [f"- **{k}**: {v}" for k, v in d["currentState"].items()]
    lines += ["", "## Verified facts (trust these)", "", "| ID | Fact | Sources |", "|---|---|---|"]
    lines += [f"| {f['id']} | {f['fact']} | {'<br>'.join(f['sources'])} |" for f in d["verifiedFacts"]]
    lines += ["", "## Outdated / false claims (do NOT repeat)", "",
              "| ID | Status | Old claim | Truth | Sources |", "|---|---|---|---|---|"]
    lines += [f"| {c['id']} | {c['status']} | {c['claim']} ({c['origin']}) | {c['truth']} | {'<br>'.join(c['sources'])} |"
              for c in d["debunkedClaims"]]
    lines += ["", "## Open questions (REC-07) answered", ""]
    lines += [f"- **{q['ref']}**: {q['answer']}" for q in d["openQuestionsAnswered"]]
    lines += ["", "## Files that matter", ""]
    lines += [f"- **{k}**: " + ", ".join(f"`{x}`" for x in v) for k, v in d["filesThatMatter"].items()]
    lines += ["", "## Next actions", ""] + [f"1. {a}" for a in d["nextActions"]]
    if d.get("notes"):
        lines += ["", "## Notes", ""] + [f"- {n['at']}: {n['text']}" for n in d["notes"]]
    return "\n".join(lines) + "\n"


def main(argv):
    cmd = argv[1] if len(argv) > 1 else "summary"
    d = load()
    if cmd == "summary":
        print(summary(d))
    elif cmd == "facts":
        print("\n".join(fmt_fact(f) for f in d["verifiedFacts"]))
    elif cmd == "claims":
        print("\n".join(fmt_claim(c) for c in d["debunkedClaims"]))
    elif cmd == "search" and len(argv) > 2:
        q = " ".join(argv[2:]).lower()
        hits = [fmt_fact(f) for f in d["verifiedFacts"] if q in json.dumps(f).lower()]
        hits += [fmt_claim(c) for c in d["debunkedClaims"] if q in json.dumps(c).lower()]
        print("\n".join(hits) if hits else f"No entries mention '{q}'.")
    elif cmd == "note" and len(argv) > 2:
        d.setdefault("notes", []).append(
            {"at": datetime.datetime.now().isoformat(timespec="minutes"), "text": " ".join(argv[2:])})
        save(d)
        MD.write_text(to_markdown(d), encoding="utf-8")
        print("Note saved.")
    elif cmd == "export":
        MD.write_text(to_markdown(d), encoding="utf-8")
        print(f"Wrote {MD}")
    else:
        print(__doc__)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
