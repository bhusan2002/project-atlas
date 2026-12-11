/**
 * PROJECT ATLAS — Engineering Black Box (Level 2)
 *
 * Persistent shift-handover store. The single source of truth is
 * `candidate/black-box/data.json` (on disk, survives restarts).
 *
 *   - Node (validator, CLI):   reads/writes data.json directly via node:fs.
 *   - Browser (3D dashboard):  reads/writes the same file via the dashboard's
 *                              existing GET/POST /api/black-box endpoint.
 *
 * Every entry is one claim classified against the simulator source and test runs:
 *   verified | outdated | false | changed | open | next_action
 * with `evidence` and `citations` (shift records such as MC-412 / REC-06, or source files).
 */

export const BLACK_BOX_STATUS = {
  implemented: true,
  message: 'Black Box active: persistent handover in candidate/black-box/data.json.',
};

export const CATEGORIES = Object.freeze(['verified', 'outdated', 'false', 'changed', 'open', 'next_action']);

const IS_NODE = typeof window === 'undefined' && typeof process !== 'undefined' && Boolean(process.versions?.node);

// Node built-ins are imported lazily with non-literal specifiers so the browser bundle never touches them.
async function nodeIo() {
  const fs = await import(/* @vite-ignore */ 'node:' + 'fs');
  const path = await import(/* @vite-ignore */ 'node:' + 'path');
  const url = await import(/* @vite-ignore */ 'node:' + 'url');
  const file = path.join(path.dirname(url.fileURLToPath(import.meta.url)), 'data.json');
  return { fs, file };
}

function emptyStore() {
  return { schema: 'atlas-black-box/v1', updatedAt: null, entries: [] };
}

/** Load the store from disk (Node) or via the dashboard API (browser). */
export async function loadStore() {
  if (IS_NODE) {
    const { fs, file } = await nodeIo();
    if (!fs.existsSync(file)) return emptyStore();
    return JSON.parse(fs.readFileSync(file, 'utf8'));
  }
  const res = await fetch('/api/black-box');
  const body = await res.json();
  return body?.data ?? emptyStore();
}

async function persistStore(store) {
  store.updatedAt = new Date().toISOString();
  if (IS_NODE) {
    const { fs, file } = await nodeIo();
    fs.writeFileSync(file, `${JSON.stringify(store, null, 2)}\n`, 'utf8');
    return;
  }
  await fetch('/api/black-box', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(store),
  });
}

/**
 * Save a contextual engineering record. Requires a valid category, claim, truth,
 * and at least one citation, so nothing ungrounded enters the handover.
 * @param {{ id?: string, category: string, topic?: string, claim: string, truth: string, evidence?: string[], citations: string[] }} entry
 */
export async function saveEntry(entry) {
  if (!entry || !CATEGORIES.includes(entry.category)) {
    return { ok: false, message: `category must be one of: ${CATEGORIES.join(', ')}` };
  }
  if (!entry.claim || !entry.truth) return { ok: false, message: 'claim and truth are required.' };
  if (!Array.isArray(entry.citations) || entry.citations.length === 0) {
    return { ok: false, message: 'At least one citation (shift record or source file) is required.' };
  }
  const store = await loadStore();
  const id = entry.id || `BB-${String(store.entries.length + 1).padStart(3, '0')}`;
  const record = { evidence: [], topic: 'general', ...entry, id };
  const idx = store.entries.findIndex((e) => e.id === id);
  if (idx >= 0) store.entries[idx] = record;
  else store.entries.push(record);
  await persistStore(store);
  return { ok: true, entry: record, total: store.entries.length };
}

/** List stored engineering context entries (optionally by category). */
export async function listEntries({ category } = {}) {
  const store = await loadStore();
  const entries = category ? store.entries.filter((e) => e.category === category) : store.entries;
  return { ok: true, implemented: true, updatedAt: store.updatedAt, count: entries.length, entries };
}

/**
 * Query entries by free text, category, topic, or citation (e.g. 'speed', 'MC-412', 'packages/kinematics').
 * @param {{ text?: string, category?: string, topic?: string, citation?: string }} query
 */
export async function queryEntries(query = {}) {
  const store = await loadStore();
  const text = (query.text || '').toLowerCase();
  const cite = (query.citation || '').toLowerCase();
  const entries = store.entries.filter((e) => {
    if (query.category && e.category !== query.category) return false;
    if (query.topic && e.topic !== query.topic) return false;
    if (cite && !e.citations.some((c) => c.toLowerCase().includes(cite))) return false;
    if (text) {
      const hay = [e.id, e.topic, e.claim, e.truth, ...(e.evidence || []), ...e.citations].join(' ').toLowerCase();
      if (!hay.includes(text)) return false;
    }
    return true;
  });
  return { ok: true, implemented: true, count: entries.length, entries };
}

/** Render the handover as Markdown for a fresh engineer or AI chat with zero context. */
export function renderHandoverMarkdown(store) {
  const by = (cat) => store.entries.filter((e) => e.category === cat);
  const cites = (e) => e.citations.map((c) => `\`${c}\``).join(', ');
  const section = (title, cat, intro) => {
    const list = by(cat);
    if (!list.length) return '';
    return [`## ${title}`, intro, '', ...list.map((e) => `- **${e.id}**: ${e.claim}\n  - ${e.truth}\n  - Sources: ${cites(e)}`), ''].join('\n');
  };
  const header = [
    '# ATLAS-6R Shift Handover (Black Box)',
    '',
    `_Generated from \`candidate/black-box/data.json\` (updated ${store.updatedAt}). Every claim was checked against the simulator source in \`packages/\` or reproduced with \`npm run sim\`._`,
    '',
  ].join('\n');
  return [
    header,
    section('Verified facts and limits', 'verified', 'Confirmed against source code or test runs. Safe to rely on.'),
    section('Outdated claims (do not reuse)', 'outdated', 'Were true once, or describe work since completed.'),
    section('False / contradicted claims (do not repeat)', 'false', 'Contradicted by the source code or the raw fault trace.'),
    section('What changed in the workcell', 'changed', ''),
    section('Open issues', 'open', ''),
    section('Key files and next actions', 'next_action', ''),
  ].filter(Boolean).join('\n');
}

/** Generate a concise shift-handover summary for a fresh engineering / AI agent session. */
export async function exportHandover() {
  const store = await loadStore();
  const by = (cat) => store.entries.filter((e) => e.category === cat);
  return {
    ok: true,
    implemented: true,
    updatedAt: store.updatedAt,
    summary: {
      verifiedFacts: by('verified').map((e) => ({ id: e.id, fact: e.truth, citations: e.citations })),
      outdatedClaims: by('outdated').map((e) => ({ id: e.id, claim: e.claim, correction: e.truth, citations: e.citations })),
      falseClaims: by('false').map((e) => ({ id: e.id, claim: e.claim, correction: e.truth, citations: e.citations })),
      workcellChanges: by('changed').map((e) => ({ id: e.id, change: e.truth, citations: e.citations })),
      openIssues: by('open').map((e) => ({ id: e.id, issue: e.truth })),
      nextActions: by('next_action').map((e) => ({ id: e.id, action: e.truth })),
    },
    markdown: renderHandoverMarkdown(store),
  };
}
