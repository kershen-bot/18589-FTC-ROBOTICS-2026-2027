// "Compare with the real robot": load a CSV from SimMatchLogger.java (the real robot doing a fixed test), replay the SAME
// motor commands in the sim, then show how far apart they are: drive distance, heading, stopping, flywheel spool-up and coast-down.
// This is how "1:1" gets measured instead of guessed. F10 or the button opens a log. UNVERIFIED until a real log has been run.
import { ColorSensors, COLOR_SPEC } from './colorsens.js';
const TICKS_FLY = 28;   // launcher encoder (bare goBILDA motor, V87 TICKS_PER_REV); the drive encoder resolution and wheel size come from robot_profile.json

export function parseLog(text) {
  const lines = text.trim().split(/\r?\n/), head = lines[0].split(',').map(s => s.trim());
  const rows = [];
  for (let i = 1; i < lines.length; i++) { const v = lines[i].split(',').map(Number); if (v.length !== head.length || v.some(Number.isNaN)) continue; const o = {}; head.forEach((h, k) => { o[h] = v[k]; }); rows.push(o); }
  if (!rows.length || !('cmd_fwd' in rows[0])) throw new Error('This is not a SimMatchLogger log (no cmd_fwd column).');
  const t0 = rows[0].t_s; rows.forEach(r => { r.t = r.t_s - t0; });
  return rows;
}

export class RealCompare {
  constructor(mt) { this.mt = mt; this.active = false; this.real = null; this.sim = []; this.report = null; }
  start(rows) {
    const mt = this.mt;
    this.real = rows; this.sim = []; this.k = 0; this.report = null;
    mt.reset(); mt.prespin = false; mt.intakeOn = false;
    this.t0 = mt.d.time; this.p0 = mt.pose(); this.enc = [0, 0, 0, 0]; this.fly = 0; this.lastT = mt.d.time; this.cs = new ColorSensors(mt); mt.codeMode = true;
    this.active = true; mt.message = 'Replaying the real robot\'s commands in the sim (' + rows[rows.length - 1].t.toFixed(1) + ' s)...';
  }
  // called every 10 ms of sim time (before the physics): the real robot's commands at this moment
  apply() {
    const mt = this.mt, t = mt.d.time - this.t0, R = this.real;
    while (this.k < R.length - 1 && R[this.k + 1].t <= t) this.k++;
    const r = R[this.k], f = r.cmd_fwd * (r.held_A ? 1 : 1), st = r.cmd_strafe, tu = r.cmd_turn;
    const a = f + st + tu, b = f - st - tu, c = f - st + tu, d = f + st - tu, big = Math.max(1, Math.abs(a), Math.abs(b), Math.abs(c), Math.abs(d));
    const cmd = { FL: a / big, FR: b / big, BL: c / big, BR: d / big };     // V87 mix; with V87's directions the sim command = the power
    for (const w of mt.wheels) w.command = cmd[w.name] ?? 0;
    mt.shooterOpen = r.cmd_launcher === 0 ? 'coast' : Math.abs(r.cmd_launcher);   // the logger sets the launcher to FLOAT
    // V2 logs: the same intake / ramp / feed-servo commands. Ramp running without the feeders = loading (gate open); feeders = one POLLEN in (gate shut)
    const ip = r.cmd_intake ?? 0, rp = r.cmd_ramp ?? 0, fp = r.cmd_feed ?? 0;
    mt.intakePower = ip; mt.transferPower = rp; mt.feederPower = fp > 0 ? 1 : 0; mt.setGate(rp > 0 && fp <= 0 ? 'open' : 'closed');
    if (t > R[R.length - 1].t) this.finish();
  }
  record() {
    if (!this.active) return;
    const mt = this.mt, dt = mt.d.time - this.lastT; this.lastT = mt.d.time;
    mt.wheels.forEach((w, i) => { this.enc[i] += mt.d.qvel[w.joint.vadr] * dt * mt.P.drive_encoder_ticks_per_rev / (2 * Math.PI); });   // (with V87's left-REVERSE setup every encoder counts up going forward, as in the Java runner)
    const p = mt.pose(), dy = ((p[2] - this.p0[2] + 540) % 360) - 180;
    this.sim.push({ t: mt.d.time - this.t0, enc: (this.enc[0] + this.enc[1] + this.enc[2] + this.enc[3]) / 4, yaw: dy, fly: mt.shooterRpm() / 60 * TICKS_FLY, v: mt.busVolts(), cf: this.cs.read('feeder').cm, cr: this.cs.read('ramp').cm });
  }
  finish() {
    this.active = false; const mt = this.mt; mt.shooterOpen = null; for (const w of mt.wheels) w.command = 0; mt.codeMode = false; mt.intakePower = mt.transferPower = mt.feederPower = 0; mt.setGate('closed');
    const R = this.real, S = this.sim, at = (arr, t, key) => { let i = 0; while (i < arr.length - 1 && arr[i + 1].t <= t) i++; return arr[i][key]; };
    const realEnc = r => (r.lf_pos + r.rf_pos + r.lb_pos + r.rb_pos) / 4;
    const rows = R.map(r => ({ t: r.t, step: r.step, enc: realEnc(r) - realEnc(R[0]), yaw: r.yaw_deg - R[0].yaw_deg, fly: Math.abs(r.launcher_vel), v: r.battery_v, sEnc: at(S, r.t, 'enc'), sYaw: at(S, r.t, 'yaw'), sFly: at(S, r.t, 'fly'), sV: at(S, r.t, 'v') }));
    for (const k of ['yaw', 'sYaw']) rows.reduce((p, r) => { r[k] += 360 * Math.round((p[k] - r[k]) / 360); return r; });   // (both headings jump at 180 degrees: follow the turn instead)
    const rms = (k, s) => Math.sqrt(rows.reduce((a, r) => a + (r[k] - r[s]) ** 2, 0) / rows.length);
    const steps = {}; for (const r of rows) (steps[r.step] ||= []).push(r);
    const lines = [];
    const P = this.mt.P, inch = P.drive_encoder_ticks_per_rev / (Math.PI * 2000 * P.wheel_radius_m);   // ticks per mm (robot_profile.json wheel_radius_m, drive_encoder_ticks_per_rev: UNVERIFIED until measured)
    lines.push('Drive distance error (RMS): ' + (rms('enc', 'sEnc') / inch).toFixed(0) + ' mm   heading error (RMS): ' + rms('yaw', 'sYaw').toFixed(1) + ' deg');
    lines.push('Flywheel speed error (RMS): ' + (rms('fly', 'sFly') / TICKS_FLY * 60).toFixed(0) + ' rpm   battery: real ' + Math.min(...rows.map(r => r.v)).toFixed(2) + ' V low, sim ' + Math.min(...rows.map(r => r.sV)).toFixed(2) + ' V low');
    for (const [st, rs] of Object.entries(steps)) {
      const a = rs[0], z = rs[rs.length - 1];
      lines.push(`step ${st}: real moved ${((z.enc - a.enc) / inch).toFixed(0)} mm, sim ${((z.sEnc - a.sEnc) / inch).toFixed(0)} mm; turn real ${(z.yaw - a.yaw).toFixed(1)}, sim ${(z.sYaw - a.sYaw).toFixed(1)} deg; flywheel end real ${(z.fly / TICKS_FLY * 60).toFixed(0)}, sim ${(z.sFly / TICKS_FLY * 60).toFixed(0)} rpm`);
    }
    const spool = (k) => { const s = rows.filter(r => r.step === 13); if (!s.length) return null; const top = Math.max(...s.map(r => r[k])); const hit = s.find(r => r[k] >= 0.9 * top); return hit ? hit.t - s[0].t : null; };
    const sr = spool('fly'), ss = spool('sFly');
    if (sr !== null) lines.push(`Flywheel time to 90%: real ${sr.toFixed(2)} s, sim ${ss.toFixed(2)} s  -> flywheel inertia factor to try: ${(sr / Math.max(0.01, ss)).toFixed(2)}`);
    // V2 shooting test: how long each LOAD took until the feed colour sensor saw a POLLEN, how far the flywheel dipped per shot, made/missed
    if (R.some(r => r.shot_phase > 0)) {
      const seen = cm => cm < COLOR_SPEC.presentCm;
      for (let k = 1; k <= 9; k++) {
        const load = R.filter(r => r.shot_no === k && r.shot_phase === 2), fire = R.filter(r => r.shot_no === k && (r.shot_phase === 3 || r.shot_phase === 4));
        if (!load.length && !fire.length) continue;
        const li = load.length ? R.indexOf(load[load.length - 1]) : -1, win = li >= 0 ? load.concat(R.slice(li + 1, li + 3)) : [];   // (the row that sees it is already logged as FIRE)
        const tr = win.find(r => seen(r.col_feed_cm)), ts = win.find(r => seen(at(S, r.t, 'cf')));
        const dip = (arr, f) => arr.length ? Math.max(...arr.map(f)) - Math.min(...arr.map(f)) : 0;
        const realDip = dip(fire, r => Math.abs(r.launcher_vel)) / TICKS_FLY * 60, simDip = dip(fire, r => at(S, r.t, 'fly')) / TICKS_FLY * 60;
        const res = R.filter(r => r.shot_no === k).reduce((a, r) => r.shot_result || a, 0);
        const near = (arr, f) => arr.length ? Math.min(...arr.map(f)).toFixed(1) : '--';
        lines.push(`shot ${k}: load real ${tr ? (tr.t - load[0].t).toFixed(2) + ' s' : 'not seen (closest ' + near(win, r => r.col_feed_cm) + ' cm)'}, sim ${ts ? (ts.t - load[0].t).toFixed(2) + ' s' : 'not seen (closest ' + near(win, r => at(S, r.t, 'cf')) + ' cm)'}; flywheel dip real ${realDip.toFixed(0)}, sim ${simDip.toFixed(0)} rpm; real result ${res === 1 ? 'IN' : res === 2 ? 'MISSED' : 'not answered'}`);
      }
    }
    this.report = { rows, lines };
    mt.message = 'Real vs sim: ' + lines[0];
    return this.report;
  }
  csv() { return 't,step,real_enc,sim_enc,real_yaw,sim_yaw,real_fly,sim_fly,real_v,sim_v\n' + this.report.rows.map(r => [r.t.toFixed(3), r.step, r.enc.toFixed(1), r.sEnc.toFixed(1), r.yaw.toFixed(2), r.sYaw.toFixed(2), r.fly.toFixed(0), r.sFly.toFixed(0), r.v.toFixed(2), r.sV.toFixed(2)].join(',')).join('\n'); }
}
