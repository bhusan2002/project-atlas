/**
 * PROJECT ATLAS — Persistent Engineering Black Box (Level 2)
 *
 * Reads and persists structured shift-handover knowledge to `handover.json`
 * so both human engineers and fresh AI sessions can query verified facts vs.
 * outdated/contradicted claims with exact citations.
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const HANDOVER_JSON_PATH = path.join(__dirname, 'handover.json');

export const BLACK_BOX_STATUS = {
  implemented: true,
  storage: 'candidate/black-box/handover.json',
  message: 'Persistent Black Box handover active with verified vs. outdated/false claims and citations.',
};

function loadStore() {
  if (!fs.existsSync(HANDOVER_JSON_PATH)) {
    return { verifiedFacts: [], outdatedOrFalseClaims: [], customEntries: [], nextActions: [] };
  }
  return JSON.parse(fs.readFileSync(HANDOVER_JSON_PATH, 'utf8'));
}

function writeStore(data) {
  fs.writeFileSync(HANDOVER_JSON_PATH, `${JSON.stringify(data, null, 2)}\n`, 'utf8');
}

/**
 * Save a contextual engineering record persistently to handover.json.
 * @param {object} entry
 */
export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object') {
    return { ok: false, message: 'Entry must be a non-null object.' };
  }
  const store = loadStore();
  if (!Array.isArray(store.customEntries)) {
    store.customEntries = [];
  }
  const record = {
    id: entry.id || `CUSTOM-${store.customEntries.length + 1}`,
    savedAt: new Date().toISOString(),
    ...entry,
  };
  store.customEntries.push(record);
  writeStore(store);
  return { ok: true, entry: record };
}

/**
 * List all stored engineering context entries (verified + outdated/false + custom).
 */
export async function listEntries() {
  const store = loadStore();
  const entries = [
    ...(store.verifiedFacts || []),
    ...(store.outdatedOrFalseClaims || []),
    ...(store.customEntries || []),
  ];
  return { ok: true, implemented: true, entries };
}

/**
 * Query relevant context entries by keyword, status, or topic.
 * @param {{ keyword?: string, status?: string }} [query]
 */
export async function queryEntries(query = {}) {
  const { entries } = await listEntries();
  const kw = typeof query.keyword === 'string' ? query.keyword.toLowerCase() : '';
  const st = typeof query.status === 'string' ? query.status.toLowerCase() : '';

  const filtered = entries.filter((item) => {
    if (st && String(item.status || '').toLowerCase() !== st) return false;
    if (kw && !JSON.stringify(item).toLowerCase().includes(kw)) return false;
    return true;
  });

  return { ok: true, count: filtered.length, entries: filtered };
}

/**
 * Generate a concise shift-handover summary for a fresh engineering / AI agent session.
 */
export async function exportHandover() {
  const store = loadStore();
  return {
    ok: true,
    implemented: true,
    summary: store.summary,
    verifiedFacts: store.verifiedFacts || [],
    outdatedOrFalseClaims: store.outdatedOrFalseClaims || [],
    keyFiles: store.keyFiles || [],
    nextActions: store.nextActions || [],
  };
}
