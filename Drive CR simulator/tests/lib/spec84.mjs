// Spec 8.4 drive calibration tests (Phase 3 WP3.4): the 16 scripted manoeuvres, run headless on any copy of the simulator.
// Everything measured here is SIMULATED evidence (spec 4.1): it describes the simulator, never the physical robot.
// The test harness is the "driver": it may look at the simulator's true pose to decide when to stop a timed/closed turn and to
// measure results. None of that reaches the robot, the HUD or user Java.
import { makeSim, wheelCmds, robotContacts, stateBits } from './headless.mjs';

const D2R = Math.PI / 180;
const wrap = a => { a = ((a + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };

// One test = start pose + a list of segments. A segment: { s: seconds, f, st, tu } (V87 mixer inputs), or { until: fn(state) -> bool, max_s, f, st, tu }.
// opts: zero (BRAKE/FLOAT for all drive motors), variation {FL..BR torque factors}, battery {ocv, r}
export const SPEC84 = [
  { n: 1, key: 'fwd1s', name: 'Forward, full power, 1 s, then 0 (1.5 s)', start: [0.98, 1.3, 180], segs: [{ s: 1, f: 1 }, { s: 1.5 }] },
  { n: 2, key: 'fwd3s', name: 'Forward 3 s at 0.5 power, then 0 (1 s) [full power for 3 s does not fit: ~4.4 m > 3.66 m field]', start: [0.98, 1.45, 180], segs: [{ s: 3, f: 0.5 }, { s: 1 }] },
  { n: 3, key: 'back1s', name: 'Backward, full power, 1 s, then 0 (1.5 s)', start: [0.98, -1.3, 180], segs: [{ s: 1, f: -1 }, { s: 1.5 }] },
  { n: 3.1, key: 'back1sPreload', name: 'Backward 1 s WITH the 4 preloaded POLLEN in the robot (game-piece interaction check, not a drivetrain number)', start: [0.98, -1.3, 180], segs: [{ s: 1, f: -1 }, { s: 1.5 }], opts: { preload: true } },
  { n: 4, key: 'strafeL', name: 'Strafe left, full power, 1 s, then 0 (1.5 s)', start: [0.98, 1.0, 90], segs: [{ s: 1, st: -1 }, { s: 1.5 }] },
  { n: 5, key: 'strafeR', name: 'Strafe right, full power, 1 s, then 0 (1.5 s)', start: [0.98, -1.0, 90], segs: [{ s: 1, st: 1 }, { s: 1.5 }] },
  { n: 6, key: 'rotCW', name: 'Rotate clockwise (turn +1), 1 s, then 0 (1 s)', start: [0.98, 0.3, 180], segs: [{ s: 1, tu: 1 }, { s: 1 }] },
  { n: 7, key: 'rotCCW', name: 'Rotate counter-clockwise (turn -1), 1 s, then 0 (1 s)', start: [0.98, 0.3, 180], segs: [{ s: 1, tu: -1 }, { s: 1 }] },
  { n: 8, key: 'turn90', name: '90 deg turn: turn 0.5 until 90 deg CW, then 0 (1 s); overshoot reported', start: [0.98, 0.3, 180], target: -90, segs: [{ until: 'target', max_s: 3, tu: 0.5 }, { s: 1 }] },
  { n: 9, key: 'turn180', name: '180 deg turn: turn 0.5 until 180 deg CW, then 0 (1 s)', start: [0.98, 0.3, 180], target: -180, segs: [{ until: 'target', max_s: 4, tu: 0.5 }, { s: 1 }] },
  { n: 10, key: 'turn360', name: 'Full rotation: turn 0.5 until 360 deg CW, then 0 (1 s); net translation reported', start: [0.98, 0.3, 180], target: -360, segs: [{ until: 'target', max_s: 6, tu: 0.5 }, { s: 1 }] },
  { n: 11, key: 'diag', name: 'Diagonal forward-right (f=1, s=1 -> FL,BR = 1; FR,BL = 0), 1 s, then 0 (1.5 s); robot at 225 deg so the path runs down the clear corridor', start: [0.98, 1.45, 225], segs: [{ s: 1, f: 1, st: 1 }, { s: 1.5 }] },
  { n: 12, key: 'arc', name: 'Turning while driving forward (f=0.6, turn=0.3), 1.0 s, then 0 (1 s)', start: [1.0, -1.4, 0], segs: [{ s: 1.0, f: 0.6, tu: 0.3 }, { s: 1 }] },
  { n: 13, key: 'stopMax', name: 'Stop from maximum speed: forward 1.2 s full, then 0 (1.5 s), BRAKE', start: [0.98, 1.45, 180], segs: [{ s: 1.2, f: 1 }, { s: 1.5 }] },
  { n: 13.1, key: 'stopMaxFloat', name: 'Stop from maximum speed with FLOAT (open circuit) zero-power behaviour', start: [0.98, 1.45, 180], segs: [{ s: 1.2, f: 1 }, { s: 1.5 }], opts: { zero: 'FLOAT' } },
  { n: 14, key: 'reverse', name: 'Reversing: forward 1 s full, then backward full 1 s, then 0 (1 s)', start: [0.98, 1.0, 180], segs: [{ s: 1, f: 1 }, { s: 1, f: -1 }, { s: 1 }] },
  { n: 15, key: 'unequal', name: 'Unequal motors: FR motor at 90 % torque/strength, forward full 1.0 s, then 0 (1 s)', start: [0.98, -1.45, 0], segs: [{ s: 1.0, f: 1 }, { s: 1 }], opts: { variation: { FR: 0.9 } } },
  { n: 16.1, key: 'batt13', name: 'Battery 13.0 V OCV / 0.06 ohm ("fresh", scenario only), forward full 1 s, then 0 (1 s)', start: [0.98, 1.3, 180], segs: [{ s: 1, f: 1 }, { s: 1 }], opts: { battery: { ocv: 13.0, r: 0.06 } } },
  { n: 16.2, key: 'batt12', name: 'Battery 12.0 V OCV / 0.10 ohm ("used", scenario only), forward full 1 s, then 0 (1 s)', start: [0.98, 1.3, 180], segs: [{ s: 1, f: 1 }, { s: 1 }], opts: { battery: { ocv: 12.0, r: 0.10 } } },
  { n: 16.3, key: 'batt11', name: 'Battery 11.0 V OCV / 0.20 ohm ("weak", scenario only), forward full 1 s, then 0 (1 s)', start: [0.98, 1.3, 180], segs: [{ s: 1, f: 1 }, { s: 1 }], opts: { battery: { ocv: 11.0, r: 0.20 } } },
];

const TPR = 537.7;   // only for reporting wheel rotation as encoder ticks (profile drive_encoder_ticks_per_rev)

// Build a sim for one test (fresh engine each test: no state carried between tests).
export async function simFor(T, root) {
  const o = T.opts || {};
  const edit = D => {
    const P = D.robotProfile && D.robotProfile.params;
    if (o.battery && P) { P.battery_open_circuit_V.value = o.battery.ocv; P.battery_internal_resistance_ohm.value = o.battery.r; }
    if (o.variation && P && P.drive_motor_strength_factor) P.drive_motor_strength_factor.value = { ...P.drive_motor_strength_factor.value, ...o.variation };
  };
  return makeSim({ root, floorStart: false, edit });
}

export function runTest(S, T) {
  const mt = S.mt, d = mt.d, o = T.opts || {};
  const notes = [];
  // Drivetrain calibration runs with an EMPTY robot (no game pieces): the 4 preloaded POLLEN are moved off the field, because a loose
  // preload jams under the intake in hard backward runs and lifts the front wheels (Phase 3 finding; kept as test 3.1 with opts.preload).
  if (!o.preload) { mt.balls.forEach((b, i) => mt.setBall(b, [3 + 0.2 * i, 3, 0.05])); }
  mt.placeRobot(...T.start);
  mt.prespin = false; mt.intakeOn = false; mt.setShooterRpm(0); mt.codeMode = true;
  const hasZero = mt.wheels.every(w => 'zeroPower' in w);
  if (o.zero) { if (hasZero) mt.wheels.forEach(w => { w.zeroPower = o.zero; }); else notes.push(`this simulator version has no ${o.zero} mode: every unpowered drive motor brakes by back-EMF`); }
  let cmdScale = null;
  if (o.variation && !(mt.P && mt.P.drive_motor_strength_factor)) { cmdScale = o.variation; notes.push('this simulator version has no per-motor strength parameter: emulated by scaling that wheel\'s command (not the same physics)'); }
  const q0 = {}; for (const w of mt.wheels) q0[w.name] = d.qpos[w.joint.qadr];
  const c = { forward: 0, strafe: 0, turn: 0, shoot: false, intake: false, hold: false, events: new Set() };
  const S0 = mt.pose(); let h0 = S0[2], hAcc = 0, hPrev = S0[2];
  const rows = []; let t = 0, stopT = null, stopPose = null, contacts = 0, energyJ = 0, segIdx = [];
  for (const sg of T.segs) {
    const w = wheelCmds(sg.f || 0, sg.st || 0, sg.tu || 0);
    const powered = (sg.f || 0) || (sg.st || 0) || (sg.tu || 0);
    if (!powered && stopT === null) { stopT = t; const p = mt.pose(); stopPose = [p[0], p[1], hAcc]; }
    const n = sg.until ? Math.round(sg.max_s * 100) : Math.round(sg.s * 100);
    segIdx.push(rows.length);
    for (let i = 0; i < n; i++) {
      for (const wh of mt.wheels) wh.command = w[wh.name] * (cmdScale && cmdScale[wh.name] !== undefined ? cmdScale[wh.name] : 1);
      mt.advance(0.01, c); t += 0.01;
      const [x, y, h] = mt.pose(), v = mt.velocity();
      hAcc += wrap(h - hPrev); hPrev = h;
      const V = mt.busVolts(), I = mt.ampsTotal || 0; energyJ += V * I * 0.01;
      contacts = Math.max(contacts, robotContacts(mt));
      const enc = mt.wheels.map(wh => (d.qpos[wh.joint.qadr] - q0[wh.name]) * TPR / (2 * Math.PI));
      rows.push([+t.toFixed(2), x, y, hAcc, v[0], v[1], v[2], V, I, ...enc]);
      if (sg.until === 'target' && (T.target < 0 ? hAcc <= T.target : hAcc >= T.target)) break;
    }
  }
  mt.codeMode = false;
  return { rows, stopT, stopPose, contacts, energyJ, notes, wheelNames: mt.wheels.map(w => w.name), hash: stateBits(mt) };
}

// Summary metrics from the samples (all SIMULATED).
export function metrics(T, R) {
  const r = R.rows, s0 = T.start, last = r[r.length - 1];
  const speed = r.map(x => Math.hypot(x[4], x[5]));
  const acc = speed.map((v, i) => i < 2 ? 0 : (v - speed[i - 2]) / 0.02);
  const vmax = Math.max(...speed);
  const ipk = speed.indexOf(vmax);
  const t90 = (() => { const i = speed.findIndex(v => v >= 0.9 * vmax); return i < 0 ? null : r[i][0]; })();
  const dist = (p, q) => Math.hypot(p[1] - q[0], p[2] - q[1]);
  const yawPk = Math.max(...r.map(x => Math.abs(x[6])));
  // robot-frame displacement (forward / right) relative to the start heading
  const dx = last[1] - s0[0], dy = last[2] - s0[1], a = s0[2] * Math.PI / 180;
  const fwd = -dx * Math.sin(a) + dy * Math.cos(a), right = dx * Math.cos(a) + dy * Math.sin(a);
  const m = {
    total_distance_m: +Math.hypot(dx, dy).toFixed(4), robot_fwd_m: +fwd.toFixed(4), robot_right_m: +right.toFixed(4),
    heading_change_deg: +last[3].toFixed(2), peak_speed_mps: +vmax.toFixed(3), t_to_90pct_speed_s: t90,
    peak_accel_mps2: +Math.max(...acc).toFixed(2), peak_decel_mps2: +(-Math.min(...acc)).toFixed(2), peak_yaw_rate_dps: +yawPk.toFixed(1),
    min_bus_V: +Math.min(...r.map(x => x[7])).toFixed(2), peak_current_A: +Math.max(...r.map(x => x[8])).toFixed(1), energy_J: +R.energyJ.toFixed(1),
    encoder_ticks_end: Object.fromEntries(R.wheelNames.map((n, i) => [n, Math.round(last[9 + i])])),
    max_robot_contacts: R.contacts, duration_s: last[0],
  };
  if (R.stopT !== null) {
    const i0 = r.findIndex(x => x[0] > R.stopT + 1e-9);
    const sp = R.stopPose;
    const iStill = r.findIndex((x, i) => i >= i0 && Math.hypot(x[4], x[5]) < 0.01 && Math.abs(x[6]) < 1);
    m.speed_at_stop_cmd_mps = +speed[Math.max(0, i0 - 1)].toFixed(3);
    m.stopping_distance_m = +Math.hypot(last[1] - sp[0], last[2] - sp[1]).toFixed(4);
    m.stopping_heading_change_deg = +(last[3] - sp[2]).toFixed(2);
    m.stopping_time_s = iStill < 0 ? null : +(r[iStill][0] - R.stopT).toFixed(2);
    m.distance_at_stop_cmd_m = +Math.hypot(sp[0] - s0[0], sp[1] - s0[1]).toFixed(4);
  }
  if (T.target !== undefined) { m.turn_target_deg = T.target; m.turn_cmd_duration_s = R.stopT; m.overshoot_deg = +(-(last[3] - T.target) * Math.sign(T.target)).toFixed(2); m.net_translation_m = m.total_distance_m; }
  return m;
}

export async function runSuite(root, only) {
  const out = [];
  for (const T of SPEC84) {
    if (only && !only.includes(T.key)) continue;
    const S = await simFor(T, root);
    const R = runTest(S, T);
    out.push({ n: T.n, key: T.key, name: T.name, start: T.start, opts: T.opts || {}, notes: R.notes, metrics: metrics(T, R), hash: R.hash, samples: R.rows });
  }
  return out;
}
export const SAMPLE_COLS84 = ['t_s', 'x_m', 'y_m', 'heading_unwrapped_deg', 'v_right_mps', 'v_fwd_mps', 'yaw_rate_dps', 'bus_V', 'battery_current_A', 'enc_FL', 'enc_FR', 'enc_BL', 'enc_BR'];
