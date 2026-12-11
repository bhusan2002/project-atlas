/**
 * PROJECT ATLAS — Low-Level Diagnostic Demo
 *
 * Run with: `npm run diagnostic`
 *
 * Demonstrates individual low-level tool calls (sensing, IK, collision checking,
 * and a single safe motion test) without implementing a complete mission controller.
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { SimulationEngine } from '../../../packages/simulation-engine/index.js';
import { createRobotTools } from '../../../packages/robot-tools/index.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const baselinePath = path.resolve(__dirname, '../../../scenarios/public/baseline.json');
const baselineScenario = JSON.parse(fs.readFileSync(baselinePath, 'utf8'));

const engine = new SimulationEngine(baselineScenario, { seed: 42 });
const tools = createRobotTools(engine);

console.log('=== PROJECT ATLAS — Low-Level Diagnostic ===\n');

// 1. Inspect initial state
const initState = tools.getRobotState().data;
console.log('1. Initial TCP position:', initState.endEffectorPose.position.map((v) => Number(v.toFixed(4))));
console.log('   Initial joints (rad):', initState.joints.map((v) => Number(v.toFixed(4))));

// 2. Scan environment
const env = tools.scanEnvironment().data;
console.log('\n2. Environment scan:', env.scenarioName);
console.log('   Objects:', env.objects.map((o) => `${o.id} @ [${o.position.join(', ')}]`).join('; '));
console.log('   Destination:', `${env.destination.id} @ [${env.destination.position.join(', ')}] (tol=${env.destination.tolerance} m)`);
console.log('   Obstacles:', env.obstacles.length);

// 3. Test analytical IK for a single safe test point above the workspace center
const testPose = tools.createTopDownPose([0.42, 0.0, 0.45], 0);
const ik = tools.solveIK(testPose);
console.log('\n3. IK check for [0.42, 0.00, 0.45]:', ik.ok ? `OK (${ik.data.allSolutions.length} valid branches)` : ik.message);

// 4. Static & swept collision check before moving
if (ik.ok) {
  const col = tools.checkCollision({
    fromJoints: tools.getJointPositions().data,
    toJoints: ik.data.joints,
  });
  console.log('4. Swept collision check:', col.ok ? `colliding=${col.data.colliding}, minClearance=${col.data.minClearance.toFixed(4)} m` : col.message);

  // 5. Execute single diagnostic move
  const move = tools.moveJoints(ik.data.joints, { speedScale: 0.6 });
  console.log('5. Diagnostic move result:', move.ok ? `OK in ${move.data.duration}s -> TCP [${move.data.tcpPosition.map((v) => v.toFixed(3)).join(', ')}]` : move.message);
}

// 6. Inspect gripper and reset cleanly
console.log('6. Gripper status:', tools.inspectGripper().data);
tools.resetSimulation({ seed: 42 });
console.log('7. Reset complete. Sim time:', tools.getRobotState().data.simTime, 's');
