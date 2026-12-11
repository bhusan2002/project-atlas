# Engineering Black Box (Level 2)

Persistent shift handover for ATLAS-6R. **Start with `handover.md`.**

| File | Purpose |
|---|---|
| `data.json` | Source of truth: one entry per claim (`verified`, `outdated`, `false`, `changed`, `open`, `next_action`) with evidence and citations (shift records such as MC-412 / REC-02 / REC-06, or `packages/` source files). |
| `store.js` | API: `saveEntry`, `listEntries`, `queryEntries`, `exportHandover`. Works in Node (reads/writes `data.json`) and in the dashboard (via `/api/black-box`). |
| `handover.md` | Human/AI-readable handover generated from `data.json`. |
| `cli.js` | Lookups from the terminal. |

```bash
node candidate/black-box/cli.js handover          # full handover
node candidate/black-box/cli.js list false        # debunked claims and corrections
node candidate/black-box/cli.js query speedScale  # search by text, record ID or file
node candidate/black-box/cli.js export            # regenerate handover.md after edits
```
