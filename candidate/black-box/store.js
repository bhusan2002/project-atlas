/**
 * PROJECT ATLAS — Persistent Engineering Black Box (Level 2).
 *
 * Node processes persist JSON to candidate/black-box/data.json. Browser
 * dashboard instances use localStorage as the matching persistence fallback.
 */

export const BLACK_BOX_STATUS = {
  implemented: true,
  message: 'Level 2 Engineering Black Box is implemented.',
};

const STORAGE_KEY = 'project-atlas:black-box';
let memoryEntries = [];

function isNode() {
  return typeof process !== 'undefined' && process?.versions?.node;
}

async function nodeModules() {
  const dynamicImport = new Function('specifier', 'return import(specifier)');
  const fs = await dynamicImport('node:fs');
  const path = await dynamicImport('node:path');
  return { fs, path };
}

async function dataPath() {
  if (!isNode()) return null;
  const { path } = await nodeModules();
  const base = process.cwd();
  return path.join(base, 'candidate', 'black-box', 'data.json');
}

async function readEntries() {
  if (isNode()) {
    const file = await dataPath();
    const { fs } = await nodeModules();
    if (!fs.existsSync(file)) return [...memoryEntries];
    try {
      const parsed = JSON.parse(await fs.promises.readFile(file, 'utf8'));
      return Array.isArray(parsed.entries) ? parsed.entries : [];
    } catch {
      return [...memoryEntries];
    }
  }

  try {
    const parsed = JSON.parse(globalThis.localStorage?.getItem(STORAGE_KEY) || '{"entries":[]}');
    return Array.isArray(parsed.entries) ? parsed.entries : [];
  } catch {
    return [...memoryEntries];
  }
}

async function writeEntries(entries) {
  memoryEntries = entries;
  if (isNode()) {
    const file = await dataPath();
    const { fs, path } = await nodeModules();
    await fs.promises.mkdir(path.dirname(file), { recursive: true });
    await fs.promises.writeFile(file, JSON.stringify({ entries }, null, 2), 'utf8');
  } else {
    try {
      globalThis.localStorage?.setItem(STORAGE_KEY, JSON.stringify({ entries }));
    } catch {
      // Memory persistence remains available in browsers without storage.
    }
  }
}

export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object') {
    return { ok: false, implemented: true, message: 'Entry must be a JSON object.' };
  }
  const entries = await readEntries();
  const record = {
    id: entry.id || `BB-${Date.now()}`,
    createdAt: entry.createdAt || new Date().toISOString(),
    ...entry,
  };
  entries.push(record);
  await writeEntries(entries);
  return { ok: true, implemented: true, entry: record };
}

export async function listEntries() {
  const entries = await readEntries();
  return { ok: true, implemented: true, entries };
}

export async function queryEntries(query = {}) {
  const entries = await readEntries();
  const terms = Object.entries(query).filter(([, value]) => value !== undefined && value !== null);
  if (!terms.length) return { ok: true, implemented: true, entries };

  const filtered = entries.filter((entry) => terms.every(([key, value]) => {
    const expected = String(value).toLowerCase();
    const actual = String(entry[key] ?? '').toLowerCase();
    return actual.includes(expected);
  }));
  return { ok: true, implemented: true, entries: filtered };
}

export async function exportHandover() {
  const entries = await readEntries();
  return {
    ok: true,
    implemented: true,
    summary: {
      title: 'ATLAS-6R Level 2 Shift Handover',
      entries,
      verifiedFacts: entries.filter((entry) => entry.status === 'verified'),
      outdatedOrFalse: entries.filter((entry) => entry.status === 'outdated' || entry.status === 'false'),
      nextActions: entries
        .filter((entry) => Array.isArray(entry.nextActions))
        .flatMap((entry) => entry.nextActions),
    },
  };
}
