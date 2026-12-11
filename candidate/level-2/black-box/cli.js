#!/usr/bin/env node
/**
 * Black Box lookup CLI.
 *
 *   node candidate/black-box/cli.js handover            # print the full handover (Markdown)
 *   node candidate/black-box/cli.js export              # regenerate candidate/black-box/handover.md
 *   node candidate/black-box/cli.js list [category]     # verified | outdated | false | changed | open | next_action
 *   node candidate/black-box/cli.js query <text>        # e.g. speed, MC-412, packages/kinematics
 *   node candidate/black-box/cli.js add '<json entry>'  # persist a new cited entry
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { exportHandover, listEntries, queryEntries, saveEntry } from './store.js';

const here = path.dirname(fileURLToPath(import.meta.url));
const [cmd = 'handover', ...rest] = process.argv.slice(2);
const show = (e) => console.log(`[${e.id}] (${e.category}) ${e.claim}\n    -> ${e.truth}\n    sources: ${e.citations.join(', ')}\n`);

if (cmd === 'handover') {
  console.log((await exportHandover()).markdown);
} else if (cmd === 'export') {
  const out = path.join(here, 'handover.md');
  fs.writeFileSync(out, `${(await exportHandover()).markdown}\n`, 'utf8');
  console.log(`Wrote ${path.relative(process.cwd(), out)}`);
} else if (cmd === 'list') {
  const res = await listEntries({ category: rest[0] });
  res.entries.forEach(show);
  console.log(`${res.count} entr${res.count === 1 ? 'y' : 'ies'}`);
} else if (cmd === 'query') {
  const res = await queryEntries({ text: rest.join(' ') });
  res.entries.forEach(show);
  console.log(`${res.count} match${res.count === 1 ? '' : 'es'}`);
} else if (cmd === 'add') {
  console.log(JSON.stringify(await saveEntry(JSON.parse(rest.join(' '))), null, 2));
} else {
  console.error('Usage: cli.js handover | export | list [category] | query <text> | add <json>');
  process.exit(1);
}
