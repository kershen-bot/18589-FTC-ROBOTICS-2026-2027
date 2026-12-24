// WP2.1 / WP2.4 determinism: the headless runner (no graphics) runs spec 8.4 test 1 fast, writes machine-readable samples every 10 ms,
// and the same inputs twice give bit-identical results (two separate engine instances). Also: reset gives a valid state, no NaN.
import fs from 'fs'; import path from 'path';
import { ROOT, makeSim, runManoeuvre, MANOEUVRES, SAMPLE_COLS, robotContacts, stateBits } from './lib/headless.mjs';
import { check, finish } from './lib/check.mjs';
const M = MANOEUVRES.fwd1s;
const t0 = Date.now();
const A = await makeSim({ floorStart: false });
let maxC = 0; { const adv = A.mt.advance.bind(A.mt); A.mt.advance = (s, c) => { adv(s, c); maxC = Math.max(maxC, robotContacts(A.mt)); }; }
const ra = runManoeuvre(A.mt, M.segs, { start: M.start }); const ha = stateBits(A.mt);
const wall = (Date.now() - t0) / 1000;
fs.mkdirSync(path.join(ROOT, 'tests/results'), { recursive: true });
const outFile = path.join(ROOT, 'tests/results/spec84_test1_forward.json');
fs.writeFileSync(outFile, JSON.stringify({ test: 'spec 8.4 test 1: forward, full power, 1 s, then 0 for 1 s', evidence: 'SIMULATED', start: M.start, columns: SAMPLE_COLS, samples: ra }));
const z = ra[ra.length - 1], at1 = ra[99];
check('spec 8.4 test 1 runs headless in < 30 s wall (incl. engine start)', wall < 30, `${wall.toFixed(1)} s wall for ${ra.length * 0.01} s sim`);
check('samples every 10 ms with pose, velocity, bus V, current (JSON written)', ra.length === 200 && ra.every((r, i) => Math.abs(r[0] - 0.01 * (i + 1)) < 1e-9 && r.length === SAMPLE_COLS.length), `${ra.length} rows x ${SAMPLE_COLS.length} cols -> tests/results/spec84_test1_forward.json`);
check('manoeuvre touches nothing but the floor', maxC === 0, `max robot contacts with walls/field/pieces: ${maxC}`);
check('no NaN / Infinity in any sample', ra.every(r => r.every(Number.isFinite)), 'all finite');
console.log(`      (SIMULATED result: ${(Math.hypot(at1[1] - M.start[0], at1[2] - M.start[1])).toFixed(3)} m after 1 s, v ${at1[5].toFixed(3)} m/s, total ${(Math.hypot(z[1] - M.start[0], z[2] - M.start[1])).toFixed(3)} m, bus min ${Math.min(...ra.map(r => r[7])).toFixed(2)} V, peak ${Math.max(...ra.map(r => r[8])).toFixed(1)} A)`);
const B = await makeSim({ floorStart: false });
const rb = runManoeuvre(B.mt, M.segs, { start: M.start }); const hb = stateBits(B.mt);
const same = ra.every((r, i) => r.every((v, k) => Object.is(v, rb[i][k])));
check('same inputs twice (two engine instances) -> bit-identical trajectory and full state', same && ha === hb, `trajectory ${same ? 'identical' : 'DIFFERENT'}; state ${ha} vs ${hb}`);
// all standard manoeuvres, twice
let allSame = true; const hs = [];
for (const [k, Mk] of Object.entries(MANOEUVRES)) { if (k === 'fwd1s') continue; runManoeuvre(A.mt, Mk.segs, { start: Mk.start }); runManoeuvre(B.mt, Mk.segs, { start: Mk.start }); const x = stateBits(A.mt), y = stateBits(B.mt); hs.push(k + ' ' + (x === y ? 'same' : 'DIFF')); allSame &&= x === y; }
check('4 more manoeuvres in sequence on both instances: identical state after each', allSame, hs.join(', '));
// reset behaviour
A.mt.reset(); const p = A.mt.pose(), d = A.mt.d;
check('after reset: finite state, time 0, robot at the default start, wheels commanded 0', d.qpos.every(Number.isFinite) && d.qvel.every(Number.isFinite) && d.time === 0 && Math.abs(p[0] - 0.98) < 1e-3 && A.mt.wheels.every(w => w.command === 0), `pose ${p.map(v => v.toFixed(3)).join(', ')}, t ${d.time}`);
finish('headless');
