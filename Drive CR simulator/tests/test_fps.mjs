// WP2.4 frame-rate independence (spec 23.4): the same input recording (a function of SIM time) is run through the page's frame
// loop (src/simclock.js, as main.js uses it) at 15/30/60/90/120/144/240 fps and headless (no frames). The robot uses the built-in
// driving control (field-centric + heading hold, which used to run once per drawn frame). Pose at t = 10 s must be bit-identical.
// For comparison the OLD loop (control once per frame, the Phase 1 snapshot's main.js) is run too and its spread is reported.
import { makeSim, stateBits } from './lib/headless.mjs';
import { SimClock } from '../src/simclock.js';
import { check, note, finish } from './lib/check.mjs';
const T_END = 10;
// input recording in sim time: drive, strafe, turn, release (heading hold engages), diagonal, stop
function input(t) {
  const c = { forward: 0, strafe: 0, turn: 0, shoot: false, intake: false, hold: true, events: new Set() };
  if (t < 1.5) c.forward = 0.8; else if (t < 3) { c.strafe = 0.7; c.turn = 0.2; } else if (t < 4) c.turn = -0.6;
  else if (t < 6) { c.forward = -0.5; c.strafe = -0.4; } else if (t < 7.5) c.forward = 0.6; else if (t < 8.5) c.turn = 0.5;
  return c;
}
async function run(fps, legacy = false) {
  const S = await makeSim({ floorStart: false }); const mt = S.mt; mt.placeRobot(0.98, 0.2, 180); mt.prespin = false; mt.intakeOn = false;
  const tick = () => { const c = input(mt.time - t0); mt.control(c, 0.01); mt.advance(0.01, c); return true; };
  const t0 = mt.time; const tEnd = t0 + T_END - 1e-9;
  if (!fps) { while (mt.time < tEnd) tick(); return { mt, frames: 0 }; }
  const clock = new SimClock({ tickS: mt.P.control_tick_s, maxBacklogS: 0.1, budgetMs: 12 }); let frames = 0;
  while (mt.time < tEnd) {
    frames++;
    if (legacy) {   // Phase 1 main.js: mt.control once per frame with the input of that frame, then the 10 ms ticks
      const c = input(mt.time - t0); mt.control(c, 1 / 60);
      clock.frame(1 / fps, () => { if (mt.time >= tEnd) return false; mt.advance(0.01, c); return true; }, { now: () => 0 });
    } else clock.frame(1 / fps, () => (mt.time >= tEnd ? false : tick()), { now: () => 0 });   // (now = 0: no CPU budget cut in the test)
  }
  return { mt, frames, clock };
}
const ref = await run(0); const hRef = stateBits(ref.mt), pRef = ref.mt.pose();
note('headless reference (SIMULATED)', `t ${ref.mt.time.toFixed(2)} s pose ${pRef.map(v => v.toFixed(4)).join(', ')} state ${hRef}`);
const rows = [];
for (const fps of [15, 30, 60, 90, 120, 144, 240]) {
  const r = await run(fps); const h = stateBits(r.mt), p = r.mt.pose();
  rows.push([fps, h === hRef, Math.hypot(p[0] - pRef[0], p[1] - pRef[1]), r.frames, r.clock.droppedS]);
}
check('identical state at t = 10 s for 15/30/60/90/120/144/240 fps and headless', rows.every(r => r[1]), rows.map(r => `${r[0]} fps: ${r[1] ? 'identical' : 'DIFF ' + r[2].toExponential(2) + ' m'} (${r[3]} frames, ${r[4].toFixed(2)} s dropped)`).join('; '));
const old = {};
for (const fps of [15, 60, 144]) old[fps] = (await run(fps, true)).mt.pose();
const o60 = old[60], od = f => `${f} fps: ${(Math.hypot(old[f][0] - o60[0], old[f][1] - o60[1]) * 100).toFixed(2)} cm, ${(((old[f][2] - o60[2] + 540) % 360) - 180).toFixed(2)} deg`;
note('OLD loop (control once per drawn frame, before Phase 2): pose at t = 10 s vs the same old loop at 60 fps', od(15) + '; ' + od(144));
// backlog accounting: a 0.5 s frame stall drops 0.4 s and says so
const ck = new SimClock({ tickS: 0.01, maxBacklogS: 0.1, budgetMs: 12 }); let n = 0; ck.frame(0.5, () => { n++; return true; }, { now: () => 0 });
check('a 0.5 s frame stall: 10 ticks run, 0.4 s backlog dropped and counted', n === 10 && Math.abs(ck.droppedS - 0.4) < 1e-9 && ck.dropEvents === 1, `ticks ${n}, dropped ${ck.droppedS.toFixed(3)} s, events ${ck.dropEvents}`);
let k = 0; const ck2 = new SimClock({ tickS: 0.01 }); ck2.stepOnce(() => { k++; return true; });
check('single step = exactly one tick, accumulator untouched', k === 1 && ck2.acc === 0, `ticks ${k}`);
finish('fps');
