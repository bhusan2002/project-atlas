/**
 * PROJECT ATLAS — Persistent Engineering Black Box (Level 2)
 *
 * Works in BOTH:
 *   - Node.js (persists to `candidate/black-box/handover.json` on disk)
 *   - Browser 3D Dashboard (`npm run dev` / `vite build`) without `node:*` import errors
 */

const DEFAULT_HANDOVER = {
  schemaVersion: '1.0.0',
  workcell: 'ATLAS-6R Cell 04',
  summary:
    'Distilled shift handover separating verified physical/codebase facts from outdated or contradicted shift-log assumptions, with citations.',
  verifiedFacts: [
    {
      id: 'VF-01',
      topic: 'Robot Dimensions & Grasp Envelope',
      claim:
        'Tool offset dTool = 0.14 m; EM-01 height = 0.08 m (half-height 0.04 m); graspRadiusXY = 0.032 m (32 mm), graspToleranceZ = 0.028 m (28 mm); moveCommandOverhead = 0.15 s.',
      status: 'verified',
      citations: ['packages/robot-model/index.js', '01_shift_alpha_log.md', 'MC-412'],
    },
    {
      id: 'VF-02',
      topic: 'Swept Collision & Carried Module OBB',
      claim:
        'Swept collision checks cover all robot links, gripper, AND the carried 0.07 x 0.07 x 0.08 m module OBB; TCP must clear obstacle tops by at least 0.04 m plus margin.',
      status: 'verified',
      citations: ['packages/collision-engine/index.js', '01_shift_alpha_log.md'],
    },
    {
      id: 'VF-03',
      topic: 'Safe Release Height',
      claim:
        'Releasing EM-01 more than 45 mm above destination surfaceZ triggers UNSAFE_DROP_HEIGHT.',
      status: 'verified',
      citations: ['packages/simulation-engine/index.js', '01_shift_alpha_log.md'],
    },
    {
      id: 'VF-04',
      topic: 'Valid Speed Scale Range',
      claim:
        'speedScale is valid across [0.05, 1.0] (maxSpeedScale = 1.0). Only values > 1.0 trigger SPEED_LIMIT_EXCEEDED.',
      status: 'verified',
      citations: ['packages/robot-model/index.js', 'REC-02'],
    },
    {
      id: 'VF-05',
      topic: 'IK Branch Continuity',
      claim:
        'Passing { seedJoints: prevJoints } to solveIK prevents ~180 deg wrist/shoulder branch flips near y = 0 or negative-x arcs.',
      status: 'verified',
      citations: ['packages/kinematics/index.js', '03_experiment_ik_flip.md'],
    },
    {
      id: 'VF-06',
      topic: 'Upgraded Workcell & Sensor Noise',
      claim:
        'Central barrier upgraded to 0.42 m; Station B shifted +40 mm Y in soak_test_fault; bounded sensor noise (<= 10-12 mm XY) is inside graspRadiusXY (32 mm) and destination tolerance (25 mm) if controller adds no XY bias.',
      status: 'verified',
      citations: ['04_maintenance_change_order.txt (MC-412)', 'scenarios/public/soak_test_fault.json'],
    },
    {
      id: 'VF-07',
      topic: 'Gripper Slip Fault Root Cause',
      claim:
        'First-attempt grasp failure on Station A was GRIPPER_SLIP_FAULT (attempt #1), NOT an IK bug (dXY = 9.4 mm <= 32 mm). Calling openGripper() and retrying closeGripper() recovers cleanly.',
      status: 'verified',
      citations: ['06_raw_fault_trace.json (REC-06)', '04_maintenance_change_order.txt (MC-412)'],
    },
  ],
  outdatedOrFalseClaims: [
    {
      id: 'OF-01',
      claim: 'baffle_main top height is 0.28 m, so z = 0.36 m always clears any central barrier.',
      status: 'outdated',
      truth:
        'Barrier was upgraded to 0.42 m (MC-412) and obstacle_pillar_shifted has a 0.88 m tall column; dynamic collision-checked routing is required.',
      citations: ['01_shift_alpha_log.md', '04_maintenance_change_order.txt (MC-412)'],
    },
    {
      id: 'OF-02',
      claim: 'Safe maximum speedScale is 0.80 — never exceed 0.80.',
      status: 'contradicted',
      truth:
        'REC-02 only tested 1.2 (which failed). Source code (packages/robot-model/index.js) and REC-02 own error confirm valid range is [0.05, 1.0].',
      citations: ['02_experiment_speed_cap.json (REC-02)', '05_shift_beta_contradiction.md', 'packages/robot-model/index.js'],
    },
    {
      id: 'OF-03',
      claim: 'Grasp failure was an IK inaccuracy requiring a rewrite of packages/kinematics/index.js.',
      status: 'false',
      truth:
        'REC-06 trace proved dXY = 9.4 mm (well within 32 mm graspRadiusXY) and the failure was GRIPPER_SLIP_FAULT. packages/kinematics/index.js is accurate and must remain untouched.',
      citations: ['05_shift_beta_contradiction.md', '06_raw_fault_trace.json (REC-06)'],
    },
  ],
  keyFiles: [
    'candidate/controller/missionController.js',
    'candidate/strategies/motionPlanner.js',
    'candidate/experiments/baseline_metrics.json',
    'packages/robot-model/index.js',
    'packages/kinematics/index.js',
    'packages/collision-engine/index.js',
    'packages/simulation-engine/index.js',
  ],
  nextActions: [
    'Keep packages/ unmodified and all mission logic pure ES modules inside candidate/.',
    'Always use dynamic scanEnvironment() + solveIK(..., { seedJoints }) + swept checkCollision() routing.',
    'Maintain closeGripper() -> inspectGripper() -> openGripper() retry loop for GRIPPER_SLIP_FAULT.',
    'Use speedScale up to 1.0 and time-optimal IK/via-point selection for Level 2 efficiency across all 6 scenarios.',
  ],
  customEntries: [],
};

export const BLACK_BOX_STATUS = {
  implemented: true,
  storage: 'candidate/black-box/handover.json',
  message: 'Persistent Black Box handover active with verified vs. outdated/false claims and citations.',
};

const isNodeRuntime =
  typeof process !== 'undefined' && Boolean(process.versions && process.versions.node);

let memoryFallback = structuredClone(DEFAULT_HANDOVER);

async function getNodeHelpers() {
  const fs = await import(/* @vite-ignore */ 'node:fs');
  const path = await import(/* @vite-ignore */ 'node:path');
  const { fileURLToPath } = await import(/* @vite-ignore */ 'node:url');
  const dir = path.dirname(fileURLToPath(import.meta.url));
  return { fs, handoverPath: path.join(dir, 'handover.json') };
}

async function loadStore() {
  if (!isNodeRuntime) {
    return memoryFallback;
  }
  const { fs, handoverPath } = await getNodeHelpers();
  if (!fs.existsSync(handoverPath)) {
    return structuredClone(DEFAULT_HANDOVER);
  }
  return JSON.parse(fs.readFileSync(handoverPath, 'utf8'));
}

async function writeStore(data) {
  if (!isNodeRuntime) {
    memoryFallback = data;
    return;
  }
  const { fs, handoverPath } = await getNodeHelpers();
  fs.writeFileSync(handoverPath, `${JSON.stringify(data, null, 2)}\n`, 'utf8');
}

/**
 * Save a contextual engineering record persistently to handover.json.
 * @param {object} entry
 */
export async function saveEntry(entry) {
  if (!entry || typeof entry !== 'object') {
    return { ok: false, message: 'Entry must be a non-null object.' };
  }
  const store = await loadStore();
  if (!Array.isArray(store.customEntries)) {
    store.customEntries = [];
  }
  const record = {
    id: entry.id || `CUSTOM-${store.customEntries.length + 1}`,
    savedAt: new Date().toISOString(),
    ...entry,
  };
  store.customEntries.push(record);
  await writeStore(store);
  return { ok: true, entry: record };
}

/**
 * List all stored engineering context entries (verified + outdated/false + custom).
 */
export async function listEntries() {
  const store = await loadStore();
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
  const store = await loadStore();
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
