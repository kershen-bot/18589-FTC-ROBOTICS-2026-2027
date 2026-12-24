// Headless Drive CR simulator (spec 19.7, Phase 2 WP2.1): MuJoCo WASM + src/sim.js in Node, no three.js, no Limelight, no page.
// Everything it produces is SIMULATED evidence (spec 4.1): it describes the simulator, never the physical robot.
import loadMujoco from '../../vendor/mujoco/mujoco.js';
import fs from 'fs'; import zlib from 'zlib'; import path from 'path'; import { fileURLToPath } from 'url';

export const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const readJsonAt = (root, rel) => JSON.parse(fs.readFileSync(path.join(root, rel), 'utf8'));
let mjbCache = null;
function mjbBytes() {
  if (mjbCache) return mjbCache;
  const b64 = fs.readFileSync(path.join(ROOT, 'dist2/model_hull.mjb.b64.txt'), 'utf8').replace(/\s+/g, '');
  let raw = Buffer.from(b64, 'base64'); if (raw[0] === 0x1f && raw[1] === 0x8b) raw = zlib.gunzipSync(raw);
  return (mjbCache = new Uint8Array(raw));
}
export function loadData(root = ROOT) {
  const J = n => readJsonAt(root, 'dist/' + n);
  return { robot: J('robot.json'), tuning: J('tuning.json'), profile: J('profile.json'), shotTable: J('shot_table.json'),
    launchTable: J('launch_table.json'), stacks: J('flower_stacks.json'), K: J('shot_k.json'), ...(fs.existsSync(path.join(root, 'dist/robot_profile.json')) ? { robotProfile: J('robot_profile.json') } : {}) };
}
// A fresh engine + model + Match each call (WASM instance per sim: no shared state between runs).
// opts.edit(data): change the parsed JSON before the Match is built (e.g. a different profile value).
// opts.root: another copy of the simulator to run its own src/sim.js and dist/*.json.
export async function makeSim(opts = {}) {
  const root = opts.root || ROOT;
  const { Match } = await import(path.join(root, 'src/sim.js'));
  const mj = await loadMujoco();
  try { mj.FS.mkdir('/w'); } catch (e) { /* exists */ }
  mj.FS.writeFile('/w/m.mjb', mjbBytes());
  const model = mj.MjModel.from_binary_path('/w/m.mjb', new mj.MjVFS());
  mj.FS.unlink('/w/m.mjb');
  const data = new mj.MjData(model); mj.mj_forward(model, data);
  const D = loadData(root); if (opts.edit) opts.edit(D);
  const mt = new Match({ mj, model, data }, D, { practice: true, floorStart: opts.floorStart ?? 'teleop' });
  if (opts.dt) { mt.step(0); mt.dt0 = opts.dt; model.opt.timestep = opts.dt; mt.dt = opts.dt; }
  const c0 = idle();
  const settle = opts.settle ?? 0.6; for (let i = 0; i < Math.round(settle * 100); i++) mt.advance(0.01, c0);   // as main.js (the app's SETTLE_S)
  return { mj, model, data, mt, D };
}
export const idle = () => ({ forward: 0, strafe: 0, turn: 0, shoot: false, intake: false, hold: false, events: new Set() });

// V87 mixer (the drive() of the V87 TeleOp): LF = f+s+r, RF = f-s-r, LB = f-s+r, RB = f+s-r, normalised by max(1, |.|)
export function wheelCmds(f, s, r) {
  const v = { FL: f + s + r, FR: f - s - r, BL: f - s + r, BR: f + s - r };
  const big = Math.max(1, ...Object.values(v).map(Math.abs));
  for (const k in v) v[k] /= big;
  return v;
}
// Drive a scripted manoeuvre with direct wheel commands (the baseline_sim_script.mjs method): segs = [[seconds, fwd, strafe, turn], ...]
// Returns per-10 ms samples: t, x, y, heading(deg), vRight, vFwd (m/s, robot frame), yawRate (deg/s), bus V, total A.
export function runManoeuvre(mt, segs, opts = {}) {
  const c = idle();
  if (opts.empty) mt.balls.forEach((b, i) => mt.setBall(b, [3 + 0.2 * i, 3, 0.05]));   // drivetrain-only runs: no preloaded game pieces (Phase 3)
  if (opts.start) mt.placeRobot(...opts.start);
  mt.prespin = false; mt.intakeOn = false; mt.setShooterRpm(0);
  mt.codeMode = true;
  const out = []; let t = 0;
  for (const [s, f, st, tu] of segs) {
    const w = wheelCmds(f, st, tu);
    for (let i = 0; i < Math.round(s * 100); i++) {
      for (const wh of mt.wheels) wh.command = w[wh.name];
      mt.advance(0.01, c); t += 0.01;
      const [x, y, h] = mt.pose(), v = mt.velocity();
      out.push([+t.toFixed(2), x, y, h, v[0], v[1], v[2], mt.busVolts(), mt.ampsTotal || 0]);
    }
  }
  mt.codeMode = false;
  return out;
}
export const SAMPLE_COLS = ['t_s', 'x_m', 'y_m', 'heading_deg', 'v_right_mps', 'v_fwd_mps', 'yaw_rate_dps', 'bus_V', 'current_A'];

// Standard drivetrain manoeuvres (spec 8.4 subset). Start poses (x m, y m, heading deg; sim field frame) are in the clear corridor
// x = 0.98 m so no manoeuvre touches a wall, HIVE or game piece (checked by robotContacts() in tests/test_headless.mjs).
export const MANOEUVRES = {
  fwd1s:     { start: [0.98, 1.2, 180], segs: [[1, 1, 0, 0], [1, 0, 0, 0]] },      // spec 8.4 test 1: forward, full power, 1 s, then zero
  back1s:    { start: [0.98, -0.6, 180], segs: [[1, -1, 0, 0], [1, 0, 0, 0]] },
  strafeR1s: { start: [0.98, -0.8, 90], segs: [[1, 0, 1, 0], [1, 0, 0, 0]] },
  turn1s:    { start: [0.98, 0.3, 180], segs: [[1, 0, 0, 1], [1, 0, 0, 0]] },
  fwdHalf2s: { start: [0.98, 1.2, 180], segs: [[2, 0.5, 0, 0], [1, 0, 0, 0]] },
};
// Contacts between the robot and anything other than the floor (geom 0) and the game pieces it carries, right now.
export function robotContacts(mt) {
  const m = mt.m, d = mt.d, root = m.body_rootid[mt.chassis]; let n = 0;
  const pieces = mt._pieceSet || (mt._pieceSet = new Set(mt.allBalls));
  if (d.ncon === 0) return 0;
  const con = d.contact;
  try {
    const k = Math.min(d.ncon, con.size());
    for (let i = 0; i < k; i++) {
      const ci = con.get(i); const g1 = ci.geom1, g2 = ci.geom2; ci.delete();
      const r1 = m.body_rootid[m.geom_bodyid[g1]], r2 = m.body_rootid[m.geom_bodyid[g2]];
      if ((r1 === root) !== (r2 === root) && g1 !== 0 && g2 !== 0 && !pieces.has(r1) && !pieces.has(r2)) n++;
    }
  } finally { con.delete(); }
  return n;
}
// Physics state fingerprint: every qpos and qvel as exact float64 bits (bitwise determinism checks).
export function stateBits(mt) {
  const d = mt.d, buf = new Float64Array(d.qpos.length + d.qvel.length + 1);
  buf.set(d.qpos, 0); buf.set(d.qvel, d.qpos.length); buf[buf.length - 1] = d.time;
  let h1 = 0x811c9dc5 >>> 0, h2 = 0; const u8 = new Uint8Array(buf.buffer);
  for (let i = 0; i < u8.length; i++) { h1 = Math.imul(h1 ^ u8[i], 16777619) >>> 0; h2 = (h2 + u8[i] * (i + 1)) % 4294967291; }
  return h1.toString(16).padStart(8, '0') + h2.toString(16).padStart(8, '0');
}
