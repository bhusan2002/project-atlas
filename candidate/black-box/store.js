/** Persistent Level 2 engineering handover store (browser and Node compatible). */

export const BLACK_BOX_STATUS = {
  implemented: true,
  message: 'Verified handover is available and persisted under candidate/black-box/.',
};

const VERIFIED = [
  {
    id: 'limits-speed',
    status: 'verified',
    subject: 'Speed envelope',
    fact: 'speedScale must remain within 0.05–1.0; 1.0 is valid.',
    citations: ['REC-02', 'packages/robot-model/index.js', 'packages/simulation-engine/index.js'],
  },
  {
    id: 'workcell-mc412',
    status: 'verified',
    subject: 'Maintenance change MC-412',
    fact: 'The central barrier is 0.42 m tall, Station B moved +40 mm Y, unheld-object sensing has bounded XY uncertainty, and software must recover from first-attempt gripper slip.',
    citations: ['MC-412', 'assessment/level-02/shift-records/04_maintenance_change_order.txt', 'scenarios/public/soak_test_fault.json'],
  },
  {
    id: 'gripper-fault',
    status: 'verified',
    subject: 'Station A intermittent failure',
    fact: 'The failure is GRIPPER_SLIP_FAULT, not IK error. Inspect the gripper, open it, and retry closeGripper().',
    citations: ['REC-06', 'assessment/level-02/shift-records/06_raw_fault_trace.json', 'packages/simulation-engine/index.js'],
  },
  {
    id: 'collision-release',
    status: 'verified',
    subject: 'Carried-object and release safety',
    fact: 'Swept collision checks include the carried 0.08 m-high module; releasing more than 45 mm above support triggers UNSAFE_DROP_HEIGHT.',
    citations: ['01_shift_alpha_log.md', 'packages/collision-engine/index.js', 'packages/simulation-engine/index.js'],
  },
  {
    id: 'ik-continuity',
    status: 'verified',
    subject: 'IK branch continuity',
    fact: 'Pass previous/current joints as seedJoints; the solver sorts analytical branches by joint-space distance from that seed.',
    citations: ['REC-03', 'packages/kinematics/index.js'],
  },
];

const REJECTED = [
  {
    id: 'obsolete-barrier',
    status: 'outdated',
    claim: 'The baffle is 0.28 m tall and z=0.36 m always clears central barriers.',
    correction: 'MC-412 replaced it with a 0.42 m barrier; clearance must be derived from current obstacle geometry and carried-object size.',
    citations: ['01_shift_alpha_log.md', 'MC-412'],
  },
  {
    id: 'false-speed-cap',
    status: 'contradicted',
    claim: 'Never use speedScale above 0.80.',
    correction: 'REC-02 tested only the invalid value 1.2. Source limits confirm 1.0 is allowed.',
    citations: ['REC-02', 'packages/robot-model/index.js'],
  },
  {
    id: 'false-ik-diagnosis',
    status: 'contradicted',
    claim: 'The Station A failure requires rewriting the IK solver.',
    correction: 'REC-06 records accurate positioning and an explicit GRIPPER_SLIP_FAULT; open-and-retry succeeds.',
    citations: ['05_shift_beta_contradiction.md', 'REC-06'],
  },
];

async function readRuntimeEntries() {
  if (typeof window === 'undefined') return [];
  const response = await fetch('/api/black-box');
  const result = await response.json();
  return Array.isArray(result.data?.entries) ? result.data.entries : [];
}

export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object') return { ok: false, message: 'Entry must be an object.' };
  if (typeof window === 'undefined') {
    return { ok: false, message: 'Use the dashboard API to append runtime entries; verified handover records remain persisted in this module.' };
  }
  const entries = await readRuntimeEntries();
  const saved = { ...entry, savedAt: new Date().toISOString() };
  entries.push(saved);
  const response = await fetch('/api/black-box', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ entries }),
  });
  if (!response.ok) return { ok: false, message: `Persistence request failed (${response.status}).` };
  return { ok: true, entry: saved };
}

export async function listEntries() {
  return { ok: true, entries: [...VERIFIED, ...REJECTED, ...(await readRuntimeEntries())] };
}

export async function queryEntries(query = {}) {
  const terms = String(query.text || query.subject || query.file || '').toLowerCase().split(/\s+/).filter(Boolean);
  const { entries } = await listEntries();
  const matches = terms.length === 0 ? entries : entries.filter((entry) => {
    const corpus = JSON.stringify(entry).toLowerCase();
    return terms.every((term) => corpus.includes(term));
  });
  return { ok: true, entries: matches };
}

export async function exportHandover() {
  return {
    ok: true,
    summary: {
      state: 'Level 1 passed; Level 2 controller uses verified 1.0 speed cap with unchanged collision planning.',
      verified: VERIFIED,
      outdatedOrFalse: REJECTED,
      changedFiles: ['candidate/controller/missionController.js', 'candidate/black-box/store.js'],
      nextActions: [
        'Keep all swept collision and carried-object checks enabled.',
        'Benchmark all six scenarios after controller changes.',
        'Retain GRIPPER_SLIP_FAULT inspection and clean retry logic.',
        'Proceed to Level 3 only after npm run validate -- --level 2 passes.',
      ],
    },
  };
}
