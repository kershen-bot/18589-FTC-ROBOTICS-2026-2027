// Drive CR "Match": the app's robot control, ShotSolver, practice launch, HIVE and scoring, ported from the Python source.
// UNVERIFIED for real-robot use. Heading 0 = facing +y, + = turned left (as the app).
import { PinpointSim, HubImuSim } from './pinpoint.js';
import { resolveProfile, applyProfileToModel } from './profile.js';
const RPM = 60 / (2 * Math.PI);
const D2R = Math.PI / 180;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const WALL_IN = 1.8288, BODY_TC = 0.006, ROLL_OVER_M = 0.02, FIELD_BIT = 1 << 20;

export const HOLD_KP = 0.03, HOLD_KD = 0.002, HOLD_MAX = 0.5, HOLD_CAPTURE_DPS = 20.0, HOLD_WALL_M = 1.8288;
const MATCH_S = 120;
const FLOWER_F3 = [-1.7283, -0.5942];
const F3_ROT = { F3: 0, F1: 90, F4: 180, F2: -90 };
const FLOWERS = ['F1', 'F2', 'F3', 'F4'];
const FLOOR_SPREAD = [[0.45, -0.18], [0.45, 0.18], [0.75, -0.36], [0.75, 0.36]];
const TELEOP_FULL = ['F3', 'F4'];
const WIN = { up: [0.324, 0.403], down: [0.324, -0.403] };

function flowerColumn(f) {
  const a = -F3_ROT[f] * D2R, p = FLOWER_F3;
  return [p[0] * Math.cos(a) - p[1] * Math.sin(a), p[0] * Math.sin(a) + p[1] * Math.cos(a)];
}

export class Motor {
  constructor(s) { this.free = s.free_rpm / RPM; this.stall = s.stall_torque_Nm; }
  torque(cmd, speed) { cmd = clamp(cmd, -1, 1); return clamp(this.stall * (cmd - speed / this.free), -this.stall, this.stall); }
}

// ---- ShotSolver.java, line for line (only the parts the app calls: aim, targetRpm, feedNow, wheelCommandRpm)
export class ShotSolverPort {
  constructor(K, pollen = 'MIDDLE') {
    this.K = { ...K }; this.pollen = pollen;
    this.hasTarget = false; this.distanceM = 0; this.turretTargetDeg = 0;
    this.feeding = false; this.shots = 0; this.waitStartS = 0; this.lastShotS = -1e9;
    this.feedPeakRpm = 0; this.boostUntilS = -1e9; this.firstBall = true;
  }
  interp(d, v) {
    const D = this.K.DIST_M, n = D.length;
    if (d <= D[0]) return v[0];
    if (d >= D[n - 1]) return v[n - 1];
    let i = 1; while (D[i] < d) i++;
    const t = (d - D[i - 1]) / (D[i] - D[i - 1]);
    return v[i - 1] + t * (v[i] - v[i - 1]);
  }
  targetRpm() {
    let r = this.interp(this.distanceM, this.K.RPM_MIDDLE);
    if (this.pollen === 'SOFT') r += this.interp(this.distanceM, this.K.SOFT_OFFSET_RPM);
    if (this.pollen === 'HARD') r += this.interp(this.distanceM, this.K.HARD_OFFSET_RPM);
    return r * this.K.CALIBRATION;
  }
  startUnload(now) { this.feeding = false; this.shots = 0; this.firstBall = true; this.waitStartS = now; this.lastShotS = -1e9; this.boostUntilS = -1e9; }
  wheelReady(w) {
    const K = this.K, t = this.targetRpm();
    if (K.READY_WITHIN_2_PERCENT) return Math.abs(w - t) <= 0.02 * t;
    return t - this.interp(this.distanceM, K.BAND_DOWN_RPM) * K.CALIBRATION <= w && w <= t + this.interp(this.distanceM, K.BAND_UP_RPM) * K.CALIBRATION;
  }
  readyToFeed(w, turretDeg) { return this.hasTarget && this.wheelReady(w) && Math.abs(this.turretTargetDeg - turretDeg) <= this.K.TURRET_TOL_DEG; }
  feedNow(now, w, turretDeg) {
    const K = this.K;
    if (!this.feeding && now < this.lastShotS + (K.FEED_HOLD_S || 0)) return true;
    if (K.CONTINUOUS_FEED && !this.firstBall) {
      if (this.feeding) {
        this.feedPeakRpm = Math.max(this.feedPeakRpm, w);
        if (w < this.feedPeakRpm - K.SHOT_DROP_FRACTION * this.targetRpm()) { this.shots++; this.lastShotS = now; this.feedPeakRpm = w; }
      } else { this.feeding = true; this.feedPeakRpm = w; }
      return true;
    }
    if (this.feeding) {
      this.feedPeakRpm = Math.max(this.feedPeakRpm, w);
      if (w < this.feedPeakRpm - K.SHOT_DROP_FRACTION * this.targetRpm()) {
        this.shots++; this.feeding = false; this.firstBall = false; this.lastShotS = now; this.waitStartS = now; this.boostUntilS = now + K.BOOST_MAX_S;
      }
      return this.feeding;
    }
    const limit = this.firstBall ? K.SPINUP_TIMEOUT_S : K.FEED_TIMEOUT_S;
    if (this.readyToFeed(w, turretDeg) || now - this.waitStartS > limit) { this.feeding = true; this.feedPeakRpm = w; }
    return this.feeding;
  }
  wheelCommandRpm(now, w) {
    const t = this.targetRpm();
    if (now < this.boostUntilS && w < t) return t * (1 + this.K.BOOST_FRACTION);
    this.boostUntilS = -1e9;
    return t;
  }
}

// ---- the held-POLLEN box for the roller-and-wedge robot (drive_match.held_mask, "roller_wedge")
function heldAt(q) {
  const x = q[0], y = q[1], z = q[2];
  const mouth = y > 0.18 && z < 0.042;
  return Math.abs(x) < 0.03 && y > -0.12 && y < 0.24 && z > 0.02 && z < 0.29 && !mouth;
}

export class Match {
  constructor(L, data, opts = {}) {
    this.mj = L.mj; this.m = L.model; this.d = L.data; this.exact = L.exact;
    this.stiffBody();
    const { robot, tuning, profile, shotTable, launchTable, stacks } = data;
    this.info = robot; this.tuning = tuning; this.profile = profile; this.stacksData = stacks;
    this.practice = opts.practice !== false;           // practice (no time limit) is the app's default
    Object.defineProperty(this, 'physicsMode', { value: 'full', enumerable: true });
    this.floorStart = opts.floorStart ?? 'teleop';
    const m = this.m, mj = this.mj;
    this.nameCache = {};
    const id = (type, n) => mj.mj_name2id(m, mj.mjtObj[type].value, n);
    this.id = id;
    // every physical number comes from dist/robot_profile.json (Phase 2 WP2.2); robot.json only says which joint / actuator / motor part is which
    const P = this.P = { ...(data.phys || resolveProfile(data.robotProfile, tuning)),
      physics_timestep_s: 0.0005, precise_timestep_s: 0.0005 };   // (0.5 ms: within 1.7 cm / 0.8 deg of the 0.125 ms reference, tests/eval_timestep.mjs)
    this.motors = {}; for (const [k, v] of Object.entries(P.motors)) this.motors[k] = new Motor(v);
    const joint = (n) => { const j = id('mjOBJ_JOINT', n); return { id: j, qadr: m.jnt_qposadr[j], vadr: m.jnt_dofadr[j] }; };
    const driven = (s) => {
      if (!this.motors[s.motor]) throw new Error('robot.json names motor "' + s.motor + '", which robot_profile.json motors does not list');
      if (typeof s.ratio !== 'number') throw new Error('robot.json ' + s.joint + ': no ratio');
      return { joint: joint(s.joint), act: id('mjOBJ_ACTUATOR', s.actuator), motor: this.motors[s.motor], ratio: s.ratio, spec: s };
    };
    this.wheels = Object.entries(robot.drive.wheels).map(([name, s]) => {
      const w = driven({ ...s, motor: P.drive_motor_part, ratio: P.drive_gear_ratio }); w.name = name; w.mix = s.mix; w.command = 0; w.zeroPower = 'BRAKE';   // 'BRAKE' or 'FLOAT' (DcMotor ZeroPowerBehavior)
      w.axis = [m.jnt_axis[3 * w.joint.id], m.jnt_axis[3 * w.joint.id + 1], m.jnt_axis[3 * w.joint.id + 2]];
      w.roller = id('mjOBJ_BODY', s.roller_body);
      w.q0 = [0, 1, 2, 3].map(i => m.body_quat[4 * w.roller + i]);
      return w;
    });
    this.chassis = id('mjOBJ_BODY', robot.chassis_body);
    this.profileChanges = applyProfileToModel(mj, m, this.d, P, { chassis: this.chassis, wheelGeoms: this.wheels.map(w => m.body_geomadr[w.roller]) });
    this.cdof = m.jnt_dofadr[m.body_jntadr[this.chassis]];
    this.flying = false; this.hiveBusy = true;
    this.balls = robot.balls.map(n => id('mjOBJ_BODY', n));
    this.fieldBalls = [];
    for (let k = 0; k < 60; k++) { const b = id('mjOBJ_BODY', 'field_ball_' + k); if (b < 0) break; this.fieldBalls.push(b); }
    this.allBalls = [...this.balls, ...this.fieldBalls];
    this.ballQ = this.allBalls.map(b => m.jnt_qposadr[m.body_jntadr[b]]);
    this.ballV = this.allBalls.map(b => m.jnt_dofadr[m.body_jntadr[b]]);
    this.turret = driven(robot.turret); this.shooter = driven(robot.shooter); this.transfer = driven(robot.transfer);
    this.intake = driven(robot.jaw_rollers);
    this.feeders = [driven(robot.feeder), ...robot.feeder.also.map(a => driven({ ...robot.feeder, ...a }))];
    for (const fd of this.feeders) { fd.lockAt = null; fd.implicitC = fd.motor.stall / fd.motor.free / (fd.ratio ** 2); }
    this.servos = {};
    for (const [k, s] of Object.entries(robot.servos)) this.servos[k] = { joint: joint(s.joint), act: id('mjOBJ_ACTUATOR', s.actuator), goal: 0, target: 0, locked: false };
    const wj = this.servos.wedge.joint.id;
    this.servos.wedge.range0 = [m.jnt_range[2 * wj], m.jnt_range[2 * wj + 1]];
    this.hives = {};
    for (const h of ['hive_red', 'hive_blue']) {
      const j = id('mjOBJ_JOINT', h); if (j < 0) continue;
      const b = m.jnt_bodyid[j];
      this.hives[h] = { qa: m.jnt_qposadr[j], va: m.jnt_dofadr[j], lo: m.jnt_range[2 * j], hi: m.jnt_range[2 * j + 1], piv: [m.body_pos[3 * b], m.body_pos[3 * b + 1], m.body_pos[3 * b + 2]], released: false, fromHi: false, t: -1 };
    }
    this.hq = this.hives.hive_blue.qa;
    // POLLEN and NECTAR bodies for the HIVE latch's count and the score
    this.latchBodies = []; this.latchW = []; this.nectarBlue = [];
    for (let b = 0; b < m.nbody; b++) {
      const n = mj.mj_id2name(m, mj.mjtObj.mjOBJ_BODY.value, b) || '';
      if (/^(ball|field_ball_|nectar_)/.test(n)) {
        const jn = m.body_jntadr[b];
        this.latchBodies.push({ b, qa: m.jnt_qposadr[jn], va: m.jnt_dofadr[jn] }); this.latchW.push(n.startsWith('nectar_') ? 1.75 : 1);
        if (n.startsWith('nectar_blue')) this.nectarBlue.push(b);
      }
    }
    this.cellBodies = [...this.allBalls, ...this.nectarBlue];
    // Fixed browser solver resolution, independent of the practice stopwatch.
    this.dt = this.dt0 = m.opt.timestep = P.precise_timestep_s;
    this.ns0 = m.opt.noslip_iterations;
    this.nextTick = -1;
    // shot tables (v15a table, spine 9)
    const t9 = shotTable.tables['9.0'];
    this.K = { ...data.K };
    this.K.DIST_M = t9.DIST_M; this.K.RPM_MIDDLE = t9.RPM_MIDDLE;
    const band = shotTable.band_rpm ?? 70; const n = t9.DIST_M.length;
    this.K.BAND_DOWN_RPM = Array(n).fill(band); this.K.BAND_UP_RPM = Array(n).fill(band);
    this.K.SOFT_OFFSET_RPM = t9.SOFT_OFFSET_RPM || Array(n).fill(0); this.K.HARD_OFFSET_RPM = t9.HARD_OFFSET_RPM || Array(n).fill(0);
    this.K.CALIBRATION = shotTable.calibration ?? 1; this.K.FEED_TIMEOUT_S = shotTable.feed_timeout_s ?? this.K.FEED_TIMEOUT_S;
    this.spineSet = 9.0;
    this.launch = launchTable;
    this.launchShots = launchTable.shots.filter(s => s.exit);
    this.hold = { stopped: true };
    this.rng = mulberry(12345);
    this.resets = 0;
    this.fieldCentric = true; this.headingHold = true;
    this.wheelBody = m.jnt_bodyid[this.shooter.joint.id];
    this.turretBody = m.body_parentid[this.wheelBody];
    this.nearWheel2 = (robot.ball_radius_m + 0.085) ** 2;
    this.window = { up: [...WIN.up], down: [...WIN.down] };
    this.reset();
  }

  // ---------- state helpers
  get time() { return this.d.time; }
  pose() {
    const d = this.d, b = this.chassis;
    const fx = d.xmat[9 * b + 1], fy = d.xmat[9 * b + 4];
    return [d.xpos[3 * b], d.xpos[3 * b + 1], Math.atan2(-fx, fy) / D2R];
  }
  velocity() {
    // chassis velocity in its own frame: (right, forward, turn-left deg/s)
    const d = this.d, b = this.chassis, m = this.m;
    const R = d.xmat, o = 9 * b;
    const v = [d.cvel[6 * b + 3], d.cvel[6 * b + 4], d.cvel[6 * b + 5]];
    // cvel is about the subtree com: move to the body origin
    const com = [d.subtree_com[3 * b], d.subtree_com[3 * b + 1], d.subtree_com[3 * b + 2]];
    const p = [d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]];
    const w = [d.cvel[6 * b], d.cvel[6 * b + 1], d.cvel[6 * b + 2]];
    const r = [p[0] - com[0], p[1] - com[1], p[2] - com[2]];
    const lin = [v[0] + (w[1] * r[2] - w[2] * r[1]), v[1] + (w[2] * r[0] - w[0] * r[2]), v[2] + (w[0] * r[1] - w[1] * r[0])];
    const local = (u) => [R[o] * u[0] + R[o + 3] * u[1] + R[o + 6] * u[2], R[o + 1] * u[0] + R[o + 4] * u[1] + R[o + 7] * u[2], R[o + 2] * u[0] + R[o + 5] * u[1] + R[o + 8] * u[2]];
    const lv = local(lin), lw = local(w);
    return [lv[0], lv[1], lw[2] / D2R];
  }
  toRobot(p) {
    const d = this.d, b = this.chassis, R = d.xmat, o = 9 * b;
    const u = [p[0] - d.xpos[3 * b], p[1] - d.xpos[3 * b + 1], p[2] - d.xpos[3 * b + 2]];
    return [R[o] * u[0] + R[o + 3] * u[1] + R[o + 6] * u[2], R[o + 1] * u[0] + R[o + 4] * u[1] + R[o + 7] * u[2], R[o + 2] * u[0] + R[o + 5] * u[1] + R[o + 8] * u[2]];
  }
  toWorld(p) {
    const d = this.d, b = this.chassis, R = d.xmat, o = 9 * b;
    return [d.xpos[3 * b] + R[o] * p[0] + R[o + 1] * p[1] + R[o + 2] * p[2], d.xpos[3 * b + 1] + R[o + 3] * p[0] + R[o + 4] * p[1] + R[o + 5] * p[2], d.xpos[3 * b + 2] + R[o + 6] * p[0] + R[o + 7] * p[1] + R[o + 8] * p[2]];
  }
  ballPos(i) { const d = this.d, b = this.allBalls[i]; return [d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]]; }
  setBall(b, pos) {
    const i = this.allBalls.indexOf(b), d = this.d, q = this.ballQ[i], v = this.ballV[i];
    d.qpos[q] = pos[0]; d.qpos[q + 1] = pos[1]; d.qpos[q + 2] = pos[2]; d.qpos[q + 3] = 1; d.qpos[q + 4] = 0; d.qpos[q + 5] = 0; d.qpos[q + 6] = 0;
    for (let k = 0; k < 6; k++) d.qvel[v + k] = 0;
  }
  shooterRpm() { return this.d.qvel[this.shooter.joint.vadr] * RPM; }
  turretDeg() { return this.d.qpos[this.turret.joint.qadr] / D2R; }
  wedgeDeg() { return this.d.qpos[this.servos.wedge.joint.qadr] / D2R; }

  // ---------- commands
  setDrive(fwd, strafe, turn) {
    const cmds = this.wheels.map(w => w.mix[0] * fwd + w.mix[1] * strafe + w.mix[2] * turn);
    const big = Math.max(1, ...cmds.map(Math.abs));
    this.wheels.forEach((w, i) => { w.command = cmds[i] / big; });
  }
  setTurret(deg) { const [lo, hi] = this.info.turret.range_deg; this.turretTarget = clamp(deg, lo, hi) * D2R; }
  setShooterRpm(r) { this.shooterTarget = Math.max(0, r); }
  setGate(where) { this.servos.gate.goal = this.info.gate_angles_deg[where] * D2R; }
  setWedge(where, snap = false) {
    const poses = this.info.wedge.poses_deg;
    const deg = typeof where === 'string' && where in poses ? poses[where] : Number(where);
    const s = this.servos.wedge;
    s.goal = deg * D2R;
    if (s.locked && Math.abs(s.goal - s.range0[1]) > 1e-6) { this.m.jnt_range[2 * s.joint.id] = s.range0[0]; s.locked = false; }
    if (snap) { s.target = s.goal; this.d.qpos[s.joint.qadr] = s.goal; this.d.qvel[s.joint.vadr] = 0; this.mj.mj_forward(this.m, this.d); }
  }
  setSpine(deg, snap = false) {
    const [lo, hi] = this.info.hood_spine.range_deg; const s = this.servos.hood_spine;
    s.goal = clamp(deg, lo, hi) * D2R;
    if (snap) { s.target = s.goal; this.d.qpos[s.joint.qadr] = s.goal; this.d.qvel[s.joint.vadr] = 0; this.mj.mj_forward(this.m, this.d); }
  }
  spineDeg() { return this.d.qpos[this.servos.hood_spine.joint.qadr] / D2R; }

  // ---------- one physics step (the app's Robot._apply_controls + mj_step + hive latch + air)
  // Battery: the motors pull the battery voltage down (V = resting V - current x resistance), so a flywheel spools slower
  // while the drive accelerates, like the real robot. goBILDA 5203 data: 9.2 A stall, 0.25 A free at 12 V (same motor in every
  // gearbox). Resistance (battery + wires + hub) is an ESTIMATE to fit from a real log (tuning battery_sag_ohm, 0 = off).
  busVolts() { return this.busV ?? this.P.battery_open_circuit_V; }
  applyDriven(dr, command) {
    const d = this.views || this.d, ms = d.qvel[dr.joint.vadr] / dr.ratio;
    const volts = this.busVolts() / 12, u = command * volts;
    // FLOAT at zero power: the winding is open, so no motor torque and no current. The gearbox friction stays.
    const open = dr.zeroPower === 'FLOAT' && command === 0;
    let tq = open ? 0 : dr.motor.torque(u, ms);
    if (open && !dr.drive) tq = -clamp(ms / this.P.drive_friction_smoothing_radps, -1, 1) * dr.motor.stall * this.P.motor_free_current_A / this.P.motor_stall_current_A;   // an unpowered gearmotor still has to turn its own gearbox: the torque its free current stands for (ESTIMATE)
    if (dr.drive) {   // drive gearboxes and chain: lose torque (efficiency) and need a little torque just to turn (friction). ESTIMATES until fitted from a SimMatchLogger log
      const P = this.P, eff = P.drive_gear_efficiency, fr = P.drive_friction_frac_of_stall * dr.motor.stall, band = P.drive_friction_smoothing_radps;
      tq = tq * eff - (Math.abs(ms) > band ? Math.sign(ms) * fr : clamp(ms / band, -1, 1) * fr);
    }
    d.ctrl[dr.act] = tq / dr.ratio;
    // Winding current against battery current: the hub switches the battery on for |command| of the time, so only that share comes from the battery.
    // At zero power with BRAKE the winding is shorted: the current goes round in the motor and none comes from the battery. (Current pushed back into the battery is left out.)
    const duty = clamp(command, -1, 1), wind = open ? 0 : clamp(clamp(u, -1, 1) - ms / dr.motor.free, -1, 1), free = duty !== 0 && Math.abs(ms) > 1e-3 ? this.P.motor_free_current_A : 0;
    this.ampsNow += Math.max(0, duty * wind) * this.P.motor_stall_current_A + Math.abs(duty) * free;
    if (dr.ampKey) this.amps[dr.ampKey] = duty === 0 ? 0 : this.P.motor_stall_current_A * Math.abs(wind) + free;
  }
  applyControls() {
    const d = this.views || this.d, m = this.views || this.m, t = this.tuning, dt = this.dt;
    if (this.amps === undefined) { this.amps = {}; this.wheels.forEach(w => { w.ampKey = w.name; }); this.shooter.ampKey = 'shooter'; this.turret.ampKey = 'turret'; this.transfer.ampKey = 'transfer'; this.intake.ampKey = 'intake'; this.busV = this.P.battery_open_circuit_V; this.ampsNow = 0; }
    { const P = this.P, R = P.battery_internal_resistance_ohm, target = P.battery_open_circuit_V - R * this.ampsNow; this.busV += (target - this.busV) * Math.min(1, dt / P.bus_voltage_filter_tau_s); this.ampsTotal = this.ampsNow; this.ampsNow = P.idle_current_A; }   // idle: Control Hub + Limelight (4 W) + servos idle (ESTIMATED, robot_profile.json)
    for (const w of this.wheels) {
      const a = -d.qpos[w.joint.qadr], s = Math.sin(a / 2), c = Math.cos(a / 2);
      const q = [c, w.axis[0] * s, w.axis[1] * s, w.axis[2] * s], p = w.q0;
      const o = 4 * w.roller;
      m.body_quat[o] = q[0] * p[0] - q[1] * p[1] - q[2] * p[2] - q[3] * p[3];
      m.body_quat[o + 1] = q[0] * p[1] + q[1] * p[0] + q[2] * p[3] - q[3] * p[2];
      m.body_quat[o + 2] = q[0] * p[2] - q[1] * p[3] + q[2] * p[0] + q[3] * p[1];
      m.body_quat[o + 3] = q[0] * p[3] + q[1] * p[2] - q[2] * p[1] + q[3] * p[0];
      w.drive = true; this.applyDriven(w, w.command);
    }
    const err = this.turretTarget - d.qpos[this.turret.joint.qadr];
    this.applyDriven(this.turret, t.turret_kp * err);
    if (this.shooterOpen === 'coast') { this.shooterI = 0; d.ctrl[this.shooter.act] = 0; this.amps.shooter = 0; }   // FLOAT at zero power: the wheel just coasts down
    else if (this.shooterOpen != null) { this.shooterI = 0; this.applyDriven(this.shooter, clamp(this.shooterOpen, -1, 1)); }   // setPower() with no encoder loop: plain voltage, real spool-up
    else if (this.shooterTarget > 0) {
      const e = this.shooterTarget - this.shooterRpm();
      const cmd = this.shooterTarget / (this.shooter.motor.free * RPM * this.shooter.ratio) + t.shooter_kp * e + (t.shooter_ki || 0) * this.shooterI;
      if (cmd > 0 && cmd < 1) this.shooterI += e * dt;
      this.applyDriven(this.shooter, clamp(cmd, 0, 1));
    } else { this.shooterI = 0; this.applyDriven(this.shooter, 0); }
    this.applyDriven(this.transfer, this.transferPower);
    this.applyDriven(this.intake, this.intakePower * this.info.jaw_rollers.intake_sign);
    for (const fd of this.feeders) {
      this.feederControl(fd);
      d.ctrl[fd.act] += fd.implicitC * d.qvel[fd.joint.vadr];
    }
    for (const [k, s] of (this.servoEntries ??= Object.entries(this.servos))) {
      const sp = this.P.positional_servo_speed_dps * D2R * dt;
      s.target += clamp(s.goal - s.target, -sp, sp);
      d.ctrl[s.act] = s.target;
      if (k === 'wedge' && t.wedge_stop_rigid !== false) {
        const top = s.range0[1], hold = Math.abs(s.goal - top) < 1e-6 && Math.abs(s.target - s.goal) < 1e-9;
        const jr = 2 * s.joint.id;
        if (hold && !s.locked) {
          const q = d.qpos[s.joint.qadr];
          if (q > top - 0.5 * D2R) { m.jnt_range[jr] = Math.min(q, top) - 0.1 * D2R; s.locked = true; }
        } else if (!hold && s.locked) { m.jnt_range[jr] = s.range0[0]; s.locked = false; }
      }
    }
    this.afterControls();
  }
  feederControl(fd) {
    const d = this.views || this.d, m = this.views || this.m, t = this.tuning;
    if (this.feederPower === 0 && t.feeder_stopped === 'lock') {
      if (fd.lockAt === null) fd.lockAt = d.qpos[fd.joint.qadr];
      const fm = fd.motor, body = m.jnt_bodyid[fd.joint.id];
      const inertia = Math.max(m.body_inertia[3 * body], m.body_inertia[3 * body + 1], m.body_inertia[3 * body + 2]) + m.dof_armature[fd.joint.vadr];
      const kp = Math.min(fm.stall / (1 * D2R), 0.3 * inertia / (this.dt * this.dt));
      const kd = Math.min(0.02 * kp, 0.15 * inertia / this.dt);
      d.ctrl[fd.act] = clamp(-kp * (d.qpos[fd.joint.qadr] - fd.lockAt) - kd * d.qvel[fd.joint.vadr], -fm.stall, fm.stall);
      return;
    }
    fd.lockAt = null;
    // a CR servo is not scaled by the battery voltage
    const V = this.P.battery_open_circuit_V, ms = d.qvel[fd.joint.vadr] / fd.ratio, cmd = this.feederPower * 12 / V;
    d.ctrl[fd.act] = fd.motor.torque(cmd * (V / 12) * 1, ms) / fd.ratio * 1;
  }
  restingCount(h, atHi) {
    const d = this.views || this.d; let s = 0;
    for (let i = 0; i < this.latchBodies.length; i++) {
      const lb = this.latchBodies[i], b = lb.b;
      const x = d.xpos[3 * b], y = d.xpos[3 * b + 1], z = d.xpos[3 * b + 2];
      const vx = d.qvel[lb.va], vy = d.qvel[lb.va + 1], vz = d.qvel[lb.va + 2];
      if (Math.abs(x - h.piv[0]) < 0.27 && Math.abs(y - h.piv[1]) < 0.64 && z > 0.85 && Math.hypot(vx, vy, vz) < 0.3) {
        const dy = y - h.piv[1];
        if (atHi ? dy > 0.05 : dy < -0.05) s += this.latchW[i];
      }
    }
    return s;
  }
  hiveLatch(decide = true) {
    // field_mjcf.hive_tip_torque (decide = true) and fast_physics._after_light's holding spring only (decide = false)
    const d = this.views || this.d;
    for (const h of (this.hiveList ??= Object.values(this.hives))) {
      if (decide) { if (d.time < h.t) h.released = false; h.t = d.time; }
      else if (d.time < h.t) continue;                     // the next tick sets it up (a reset is pending)
      const q = d.qpos[h.qa], qd = d.qvel[h.va];
      const atHi = h.hi - q < q - h.lo, end = atHi ? h.hi : h.lo;
      if (h.released) {
        if (Math.abs(q - (h.fromHi ? h.lo : h.hi)) < 3 * D2R) h.released = false;
        else { d.qfrc_applied[h.va] = 0; continue; }
      }
      if (decide && this.restingCount(h, atHi) >= 8) { h.released = true; h.fromHi = atHi; d.qfrc_applied[h.va] = 0; continue; }
      d.qfrc_applied[h.va] = clamp(-200 * (q - end) - 2 * qd, -20, 20);
    }
  }
  afterControls() {
    // fast_physics._after_light: air every step only while a POLLEN flies; the HIVE latch in full while it is busy
    if (this.flying) this.ballAir();
    this.hiveLatch(this.hiveBusy);
  }
  tick() {
    // fast_physics._tick (every 10 ms): the full HIVE latch and air on every POLLEN (simlib._after_controls), then
    // whether a POLLEN is flying (faster than 1 m/s over the field and relative to the robot) and whether the HIVE is busy
    const d = this.views || this.d, m = this.views || this.m;
    this.hiveLatch(true); this.ballAir();
    const c = this.cdof, vx = d.qvel[c], vy = d.qvel[c + 1], vz = d.qvel[c + 2];
    const R = d.xmat, k9 = 9 * this.chassis, wl = [d.qvel[c + 3], d.qvel[c + 4], d.qvel[c + 5]];
    const W = [R[k9] * wl[0] + R[k9 + 1] * wl[1] + R[k9 + 2] * wl[2], R[k9 + 3] * wl[0] + R[k9 + 4] * wl[1] + R[k9 + 5] * wl[2], R[k9 + 6] * wl[0] + R[k9 + 7] * wl[1] + R[k9 + 8] * wl[2]];
    const cx = d.xpos[3 * this.chassis], cy = d.xpos[3 * this.chassis + 1], cz = d.xpos[3 * this.chassis + 2];
    let flying = false, busy = false;
    for (const h of (this.hiveList ??= Object.values(this.hives))) if (Math.abs(d.qvel[h.va]) > 0.02) busy = true;
    for (let i = 0; i < this.allBalls.length; i++) {
      const b = this.allBalls[i], va = this.ballV[i];
      const bx = d.qvel[va], by = d.qvel[va + 1], bz = d.qvel[va + 2], s2 = bx * bx + by * by + bz * bz;
      const px = d.xpos[3 * b], py = d.xpos[3 * b + 1], pz = d.xpos[3 * b + 2];
      if (!flying && s2 > 1.0) {
        const rx = px - cx, ry = py - cy, rz = pz - cz;
        const ux = bx - vx - (W[1] * rz - W[2] * ry), uy = by - vy - (W[2] * rx - W[0] * rz), uz = bz - vz - (W[0] * ry - W[1] * rx);
        if (ux * ux + uy * uy + uz * uz > 1.0) flying = true;
      }
      if (!busy && s2 > 0.05 * 0.05) for (const h of (this.hiveList ??= Object.values(this.hives)))
        if (Math.abs(px - h.piv[0]) < 0.45 && Math.abs(py - h.piv[1]) < 0.90 && pz > 0.30) { busy = true; break; }
    }
    this.flying = flying; this.hiveBusy = busy;
  }
  atWheel() {
    // fast_physics._at_wheel (full physics only; Practice physics never takes the fine step): a POLLEN at the shooter
    // wheel while the feeders run, or moving there (relative to the robot while the robot drives)
    const d = this.views || this.d, wb = this.wheelBody, near = (this.nearby ??= []);
    near.length = 0;
    for (let i = 0; i < this.allBalls.length; i++) {
      const b = this.allBalls[i];
      const gx = d.xpos[3 * b] - d.xpos[3 * wb], gy = d.xpos[3 * b + 1] - d.xpos[3 * wb + 1], gz = d.xpos[3 * b + 2] - d.xpos[3 * wb + 2];
      if (gx * gx + gy * gy + gz * gz < this.nearWheel2) near.push(i);
    }
    if (!near.length) return false;
    if (this.feederPower > 0) return true;
    const c = this.cdof, vx = d.qvel[c], vy = d.qvel[c + 1], vz = d.qvel[c + 2];
    if (vx * vx + vy * vy > 0.15 * 0.15) {
      const R = d.xmat, k9 = 9 * this.chassis, wx = d.qvel[c + 3], wy = d.qvel[c + 4], wz = d.qvel[c + 5];
      const Wx = R[k9] * wx + R[k9 + 1] * wy + R[k9 + 2] * wz, Wy = R[k9 + 3] * wx + R[k9 + 4] * wy + R[k9 + 5] * wz, Wz = R[k9 + 6] * wx + R[k9 + 7] * wy + R[k9 + 8] * wz;
      const cx = d.xpos[3 * this.chassis], cy = d.xpos[3 * this.chassis + 1], cz = d.xpos[3 * this.chassis + 2];
      for (const i of near) {
        const b = this.allBalls[i], o = this.ballV[i];
        const px = d.xpos[3 * b] - cx, py = d.xpos[3 * b + 1] - cy, pz = d.xpos[3 * b + 2] - cz;
        const ux = d.qvel[o] - vx - (Wy * pz - Wz * py), uy = d.qvel[o + 1] - vy - (Wz * px - Wx * pz), uz = d.qvel[o + 2] - vz - (Wx * py - Wy * px);
        if (Math.max(Math.abs(ux), Math.abs(uy), Math.abs(uz)) > 0.3) return true;
      }
      return false;
    }
    for (const i of near) {                          // the ball's body velocity (cvel linear part, as the app)
      const b = this.allBalls[i];
      for (let k = 3; k < 6; k++) if (Math.abs(d.cvel[6 * b + k]) > 0.3) return true;
    }
    return false;
  }
  ballAir() {
    const d = this.views || this.d, t = this.tuning, r = this.info.ball_radius_m, rho = 1.2;
    const area = Math.PI * r * r, vol = 4 / 3 * Math.PI * r ** 3;
    for (let i = 0; i < this.allBalls.length; i++) {
      const b = this.allBalls[i], va = this.ballV[i], o = 6 * b;
      const vx = d.qvel[va], vy = d.qvel[va + 1], vz = d.qvel[va + 2];
      const sp = Math.hypot(vx, vy, vz);
      if (sp < 0.2) { d.xfrc_applied[o] = 0; d.xfrc_applied[o + 1] = 0; d.xfrc_applied[o + 2] = 0; continue; }
      const R = d.xmat, k = 9 * b, wl = [d.qvel[va + 3], d.qvel[va + 4], d.qvel[va + 5]];
      const w = [R[k] * wl[0] + R[k + 1] * wl[1] + R[k + 2] * wl[2], R[k + 3] * wl[0] + R[k + 4] * wl[1] + R[k + 5] * wl[2], R[k + 6] * wl[0] + R[k + 7] * wl[1] + R[k + 8] * wl[2]];
      const cr = [w[1] * vz - w[2] * vy, w[2] * vx - w[0] * vz, w[0] * vy - w[1] * vx];
      const kd = -0.5 * rho * t.ball_drag_cd * area * sp, km = t.ball_magnus_scale * rho * vol;
      d.xfrc_applied[o] = kd * vx + km * cr[0]; d.xfrc_applied[o + 1] = kd * vy + km * cr[1]; d.xfrc_applied[o + 2] = kd * vz + km * cr[2];
    }
  }
  // Reuse live WASM views instead of allocating an Embind wrapper per array
  // access. Reacquire them after a WASM memory growth detaches the buffer.
  step(n = 1) {
    const mj = this.mj, m = this.m, d = this.d, opt = m.opt;
    if (opt.timestep !== this.dt0) opt.timestep = this.dt0;
    for (let i = 0; i < n; i++) {
      if (!this.views?.qpos.byteLength) {
        const {qpos,qvel,ctrl,xpos,xmat,cvel,qfrc_applied,xfrc_applied} = d;
        const {body_quat,jnt_range,jnt_bodyid,body_inertia,dof_armature} = m;
        this.views = {qpos,qvel,ctrl,xpos,xmat,cvel,qfrc_applied,xfrc_applied,
          body_quat,jnt_range,jnt_bodyid,body_inertia,dof_armature, get time() { return d.time; }};
      }
      const now = d.time;
      if (now < this.nextTick - 0.0105) this.nextTick = -1;
      if (now >= this.nextTick - 1e-9) { this.tick(); this.nextTick = now + 0.010; }
      if (this.atWheel()) {
        this.flying = true;
        this.dt = opt.timestep = this.dt0 / 2;
        opt.noslip_iterations = 5;
        try {
          for (let k = 0; k < 2; k++) { this.applyControls(); mj.mj_step(m, d); }
        } finally {
          this.dt = opt.timestep = this.dt0;
          opt.noslip_iterations = this.ns0;
        }
      } else {
        this.applyControls();
        mj.mj_step(m, d);
      }
    }
  }

  frameState() {
    const d = this.d, b = this.turretBody;
    return { x: [d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]], R: Array.from(d.xmat.subarray(9 * b, 9 * b + 9)), v: [d.cvel[6 * b + 3], d.cvel[6 * b + 4], d.cvel[6 * b + 5]], w: [d.cvel[6 * b], d.cvel[6 * b + 1], d.cvel[6 * b + 2]] };
  }
  frameVel(fs, p) {
    // linear velocity of a point fixed in the frame (cvel is about the subtree com)
    // (MuJoCo's cvel is about the subtree centre of mass of the body's ROOT, not of the body itself)
    const d = this.d, rb = this.m.body_rootid[this.turretBody], com = [d.subtree_com[3 * rb], d.subtree_com[3 * rb + 1], d.subtree_com[3 * rb + 2]];
    const r = [p[0] - com[0], p[1] - com[1], p[2] - com[2]], w = fs.w, v = fs.v;
    return [v[0] + w[1] * r[2] - w[2] * r[1], v[1] + w[2] * r[0] - w[0] * r[2], v[2] + w[0] * r[1] - w[1] * r[0]];
  }
  setContacts(i, on) {
    const m = this.m, b = this.allBalls[i];
    const g0 = m.body_geomadr[b], gn = m.body_geomnum[b];
    for (let g = g0; g < g0 + gn; g++) {
      if (!this.ctype) this.ctype = {};
      if (!(g in this.ctype)) this.ctype[g] = [m.geom_contype[g], m.geom_conaffinity[g]];
      m.geom_contype[g] = on ? this.ctype[g][0] : 0; m.geom_conaffinity[g] = on ? this.ctype[g][1] : 0;
    }
  }
  pin(i, h) {
    const d = this.d, fs = this.frameState(), R = fs.R;
    const pr = h.pRel;
    const p = [fs.x[0] + R[0] * pr[0] + R[1] * pr[1] + R[2] * pr[2], fs.x[1] + R[3] * pr[0] + R[4] * pr[1] + R[5] * pr[2], fs.x[2] + R[6] * pr[0] + R[7] * pr[1] + R[8] * pr[2]];
    const qa = this.ballQ[i], va = this.ballV[i];
    d.qpos[qa] = p[0]; d.qpos[qa + 1] = p[1]; d.qpos[qa + 2] = p[2];
    for (let k = 0; k < 4; k++) d.qpos[qa + 3 + k] = h.q[k];
    const v = this.frameVel(fs, p);
    d.qvel[va] = v[0]; d.qvel[va + 1] = v[1]; d.qvel[va + 2] = v[2]; d.qvel[va + 3] = 0; d.qvel[va + 4] = 0; d.qvel[va + 5] = 0;
  }
  relPos(i) {
    const d = this.d, fs = this.frameState(), R = fs.R, b = this.allBalls[i];
    const u = [d.xpos[3 * b] - fs.x[0], d.xpos[3 * b + 1] - fs.x[1], d.xpos[3 * b + 2] - fs.x[2]];
    return [R[0] * u[0] + R[3] * u[1] + R[6] * u[2], R[1] * u[0] + R[4] * u[1] + R[7] * u[2], R[2] * u[0] + R[5] * u[1] + R[8] * u[2]];
  }
  // (Fri, Dec 4, 2026; "over time the robot drifts") a POLLEN held back at the wheel by the stopped feeders is pinned to the
  // turret every step; with its contacts still on, the spinning shooter wheel and the parts around it pushed on that pinned
  // POLLEN and so on the robot, which crept along the floor (about 0.3 m in 3 s with the pre-spin on, standing still). The
  // Mac/PC app does the same (its feature traces show it). While held back, the POLLEN's contacts are off (it is pinned in
  // place anyway); they are back on when the hold ends. (wheelPair below is kept for reference; not used.)
  // (Thu, Dec 24, 2026) How the robot's body meets the walls, the HIVE frame and the FLOWERS. MuJoCo's default 20 ms contact let a 1.5 m/s hit
  // go about 10 mm in. The body boxes now have BODY_TC (6 ms, an estimate: no real hit data), about 3 mm, and priority 2 with a high solmix, so
  // their stiffness is the one used. No POLLEN or NECTAR touches these boxes, so nothing about the game pieces changes.
  stiffBody() {
    const m = this.m, mj = this.mj, d = this.d, G = mj.mjtObj.mjOBJ_GEOM.value, id = n => mj.mj_name2id(m, G, n);
    const set = (arr, g, w, v) => { for (let k = 0; k < w; k++) arr[w * g + k] = v[k]; };
    const hull = ['chassis_hull', 'hull_corner_wedge_L', 'hull_corner_wedge_R', 'hull_corner_wedge_side_L', 'hull_corner_wedge_side_R'].map(id).filter(g => g >= 0);
    for (const g of hull) { set(m.geom_solref, g, 2, [BODY_TC, 1]); m.geom_priority[g] = 2; m.geom_solmix[g] = 1000; }
    // The wheels' contact shapes are 52 mm balls: they reach 248 mm from the centre, the CAD robot (and chassis_hull) only 222 mm. So the wheels
    // touch only the floor and parts low enough to roll over (top at most ROLL_OVER_M, the height of the body's underside). Everything else
    // that touches the field still touches the taller parts, through FIELD_BIT.
    const wheels = new Set(['contact_FL', 'contact_FR', 'contact_BL', 'contact_BR'].map(id)), ball = id('ball_0') >= 0 ? id('ball_0') : id('field_ball_0');
    for (let g = 0; g < m.ngeom; g++) {
      if ((m.geom_conaffinity[g] & 1) && !wheels.has(g)) m.geom_conaffinity[g] |= FIELD_BIT;
      if (m.geom_bodyid[g] !== 0 || !(m.geom_contype[g] & 1)) continue;
      const n = mj.mj_id2name(m, G, g) || '';
      if (/^wall_[NSEW]$/.test(n)) { m.geom_contype[g] = FIELD_BIT; continue; }
      if (!/^field_/.test(n)) continue;
      const R = d.geom_xmat, a = m.geom_aabb, z = [0, 1, 2].map(k => R[9 * g + 6 + k]);
      const top = d.geom_xpos[3 * g + 2] + z.reduce((t, r, k) => t + r * a[6 * g + k] + Math.abs(r) * a[6 * g + 3 + k], 0);
      if (top <= ROLL_OVER_M) continue;
      m.geom_contype[g] = FIELD_BIT;
      // the HIVE frame has no priority of its own: give it the body's priority so its own friction still counts, with the POLLEN's own contact
      // values written in, which is what a POLLEN on it used before
      if (m.geom_priority[g] === 0 && ball >= 0) {
        m.geom_priority[g] = 2; m.geom_condim[g] = Math.max(m.geom_condim[g], m.geom_condim[ball]);
        set(m.geom_solref, g, 2, m.geom_solref.slice(2 * ball, 2 * ball + 2)); set(m.geom_solimp, g, 5, m.geom_solimp.slice(5 * ball, 5 * ball + 5));
        for (let k = 0; k < 3; k++) m.geom_friction[3 * g + k] = Math.max(m.geom_friction[3 * g + k], m.geom_friction[3 * ball + k]);
      }
    }
  }
  wheelPair(i, on) {
    const m = this.m;
    if (!this.wheelPairs) {
      this.wheelPairs = new Map(); this.wheelPairMargin = new Map();
      const wb = this.wheelBody, wg = new Set();
      for (let g = m.body_geomadr[wb]; g < m.body_geomadr[wb] + m.body_geomnum[wb]; g++) wg.add(g);
      this.allBalls.forEach((b, k) => {
        const bg = new Set(); for (let g = m.body_geomadr[b]; g < m.body_geomadr[b] + m.body_geomnum[b]; g++) bg.add(g);
        const ps = [];
        for (let p = 0; p < m.npair; p++) { const a = m.pair_geom1[p], c = m.pair_geom2[p]; if ((wg.has(a) && bg.has(c)) || (wg.has(c) && bg.has(a))) { ps.push(p); this.wheelPairMargin.set(p, m.pair_margin[p]); } }
        this.wheelPairs.set(k, ps);
      });
    }
    for (const p of this.wheelPairs.get(i) || []) m.pair_margin[p] = on ? this.wheelPairMargin.get(p) : -10;
  }
  unblockAll() { if (this.blocked) for (const i of this.blocked.keys()) this.setContacts(i, true); }
  block(i) { this.setContacts(i, false); const d = this.d, qa = this.ballQ[i]; const h = { pRel: this.relPos(i), q: [d.qpos[qa + 3], d.qpos[qa + 4], d.qpos[qa + 5], d.qpos[qa + 6]] }; this.blocked.set(i, h); this.pin(i, h); }
  holdBlocked(i) { this.pin(i, this.blocked.get(i)); }
  pickShot(rpm, queued) {
    const shots = this.launch.shots;
    let pool = []; shots.forEach((s, j) => { if (!!s.queued === queued && (!queued || s.gap_s)) pool.push(j); });
    if (!pool.length) pool = shots.map((_, j) => j);
    const idx = pool.map(j => [Math.abs(shots[j].rpm_capture - rpm), j]).sort((a, b) => a[0] - b[0]).slice(0, Math.min(8, pool.length));
    return shots[idx[Math.floor(this.rng.next() * idx.length)][1]];
  }
  capture(i, t) {
    const d = this.d, rpm = d.qvel[this.shooter.joint.vadr] * RPM, queued = this.held.size > 0;
    const s = this.pickShot(rpm, queued);
    let release;
    if (queued && s.gap_s) { const gs = this.launch.gap_scale ?? 1; let mx = 0; for (const h of this.held.values()) mx = Math.max(mx, h.release); release = Math.max(t + 0.02, mx + s.gap_s * gs); }
    else release = t + s.dwell_s;
    const qa = this.ballQ[i];
    this.setContacts(i, false);
    const h = { t, release, shot: s, rpm, pRel: this.relPos(i), q: [d.qpos[qa + 3], d.qpos[qa + 4], d.qpos[qa + 5], d.qpos[qa + 6]] };
    this.held.set(i, h); this.pin(i, h);
  }
  updateHeld(t) { for (const [i, h] of [...this.held]) { if (t + 1e-9 >= h.release) this.release(i, t); else this.pin(i, h); } }
  release(i, t) {
    const d = this.d, h = this.held.get(i); this.held.delete(i);
    const s = h.shot, fs = this.frameState(), R = fs.R, ex = s.exit;
    const qa = this.ballQ[i], va = this.ballV[i];
    const sc = h.rpm / Math.max(1, s.rpm_capture);
    const mul = (u) => [R[0] * u[0] + R[1] * u[1] + R[2] * u[2], R[3] * u[0] + R[4] * u[1] + R[5] * u[2], R[6] * u[0] + R[7] * u[1] + R[8] * u[2]];
    const pr = mul(ex.p), p = [fs.x[0] + pr[0], fs.x[1] + pr[1], fs.x[2] + pr[2]];
    d.qpos[qa] = p[0]; d.qpos[qa + 1] = p[1]; d.qpos[qa + 2] = p[2]; d.qpos[qa + 3] = 1; d.qpos[qa + 4] = 0; d.qpos[qa + 5] = 0; d.qpos[qa + 6] = 0;
    const v0 = this.frameVel(fs, p), ev = mul(ex.v.map(x => x * sc)), ew = mul(ex.w.map(x => x * sc)), w = fs.w;
    d.qvel[va] = v0[0] + ev[0]; d.qvel[va + 1] = v0[1] + ev[1]; d.qvel[va + 2] = v0[2] + ev[2];
    d.qvel[va + 3] = w[0] + ew[0]; d.qvel[va + 4] = w[1] + ew[1]; d.qvel[va + 5] = w[2] + ew[2];
    this.setContacts(i, true);
    d.qvel[this.shooter.joint.vadr] -= (s.rpm_drop || 0) * sc / RPM;
    this.cool.set(i, t + 0.5);
  }

  // ---------- reset (Match.reset)
  reset() {
    const mj = this.mj, m = this.m, d = this.d;
    for (const i of this.held ? this.held.keys() : []) this.setContacts(i, true);
    this.unblockAll(); this.held = new Map(); this.blocked = new Map(); this.cool = new Map(); this.lastFeed = -1e9;
    this.views = null;
    mj.mj_resetData(m, d);
    this.nextTick = -1; this.flying = false; this.hiveBusy = true;
    for (const w of this.wheels) { w.command = 0; w.zeroPower = 'BRAKE'; }
    this.turretTarget = 0; this.shooterTarget = 0; this.shooterI = 0; this.transferPower = 0; this.intakePower = 0; this.feederPower = 0; this.shooterOpen = null; this.busV = this.P.battery_open_circuit_V;
    for (const fd of this.feeders) fd.lockAt = null;
    for (const s of Object.values(this.servos)) { s.goal = 0; s.target = 0; }
    this.setWedge(this.info.wedge.default_pose, true);
    this.setSpine(0, true);
    for (const h of Object.values(this.hives)) { h.released = false; h.t = -1; h.nextCheck = 0; }
    if (this.amps) { this.ampsNow = this.P.idle_current_A; for (const k in this.amps) this.amps[k] = 0; }   // (no current left over from the last run)
    this.applyControls(); mj.mj_forward(m, d);
    // robot placement
    this.balls.forEach((b, i) => this.setBall(b, [3 + 0.2 * i, 3, 0.05]));
    const back = this.footprintBack ?? (this.footprintBack = 0.2);   // set by measureFootprint()
    this.placeRobot(0.98, WALL_IN - (this.startBack ?? 0.186) - 0.002, 180);
    const pre = this.info.preloaded_positions_m;
    for (let i = 0; i < 4; i++) this.setBall(this.balls[i], this.toWorld(pre[i]));
    // FLOWER stacks (settled seeds) and the floor start
    const seed = this.resets % 8; this.resets++;
    const key = this.stacksData[String(seed)];
    FLOWERS.forEach((f, k) => {
      key.poses[f].forEach((q, j) => {
        const b = this.fieldBalls[4 * k + j], i = this.allBalls.indexOf(b), qa = this.ballQ[i];
        for (let a = 0; a < 7; a++) d.qpos[qa + a] = q[a];
        for (let a = 0; a < 6; a++) d.qvel[this.ballV[i] + a] = 0;
      });
    });
    const rad = this.info.ball_radius_m;
    if (this.floorStart) {
      const list = this.floorStart === 'teleop' ? FLOWERS.filter(f => !TELEOP_FULL.includes(f)) : FLOWERS;
      for (const f of list) {
        const c = flowerColumn(f), k = FLOWERS.indexOf(f);
        const towards = Math.abs(c[0]) > Math.abs(c[1]) ? [-Math.sign(c[0]), 0] : [0, -Math.sign(c[1])];
        const ni = towards;
        const side = [-ni[1], ni[0]];
        FLOOR_SPREAD.forEach(([a, s], j) => this.setBall(this.fieldBalls[4 * k + j], [c[0] + a * ni[0] + s * side[0], c[1] + a * ni[1] + s * side[1], rad + 0.0005]));
      }
    }
    // garden
    const N = 4;
    for (let k = 0; k < N; k++) {
      this.setBall(this.fieldBalls[16 + k], [-WALL_IN + rad + 2 * rad * k, -WALL_IN + rad, rad]);
      this.setBall(this.fieldBalls[20 + k], [WALL_IN - rad - 2 * rad * k, WALL_IN - rad, rad]);
    }
    this.balls.slice(4).forEach((b, j) => this.setBall(b, [2.4 + 0.12 * j, 2.4, 0.0355]));
    // the AI robots' spare POLLEN, parked off the field (the app's bots model)
    for (let k = 0; k < 12; k++) this.setBall(this.fieldBalls[24 + k], [-3.0 - 0.2 * (k % 4), -3.3 - 0.3 * Math.floor(k / 4), 0.03605]);
    mj.mj_forward(m, d);
    this.setGate('closed'); this.setShooterRpm(0);
    this.setWedge('folded', true);
    this.setSpine(this.spineSet, true);
    this.transferPower = 0; this.intakePower = 0;
    this.sideManual = null; this.sideLatch = null;
    this.tips = 0; this.tippedSide = 'home'; this.hiveHomeDeg = d.qpos[this.hq] / D2R;
    this.scored = new Set(); this.rest = new Map(); this.airborneShots = new Set(); this.shots = 0;
    // pieces already in the CELL when the field is set up (pre-placed NECTAR): the manual text available here does not say how they score, so
    // ASSUMED: only pieces that enter the CELL after the reset count; the pre-placed ones are listed on their own line (round 1, R9)
    this.prePlaced = new Set(); for (const b of this.cellBodies || []) { const p = [d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]]; if (inCellBox(p)) this.prePlaced.add(b); }
    this.sol = null; this.pre = null; this.gateOpen = false; this.loadingFirst = false;
    this.prespin = true; this.intakeOn = true; this.intakePaused = false;
    this.advanceEnd = null;
    this.nextLoop = 0; this.t0 = null; this.over = false; this.autoLimit = 0; this.autoEnd = null; this.disabled = false; this.autoCarry = null;
    this.events = []; this.auto = null; this.message = ''; this.hint = '';
    this.lastHeld = 0; this.holdDeg = null; this.holdT = -1; this.holdLast = 0;
    this.fieldCentric = true; this.headingHold = true;
    this.strayWatch = new Map(); this.heldPrev = null; this.shootSeenT = -99; this.lastIn = null;
  }
  placeRobot(x, y, headingDeg) {
    const d = this.d, m = this.m;
    const j = m.body_jntadr[this.chassis], adr = m.jnt_qposadr[j];
    const a = headingDeg * D2R, c = Math.cos(a), s = Math.sin(a);
    const dx = x - d.qpos[adr], dy = y - d.qpos[adr + 1];
    d.qpos[adr] = x; d.qpos[adr + 1] = y;
    d.qpos[adr + 3] = Math.cos(a / 2); d.qpos[adr + 4] = 0; d.qpos[adr + 5] = 0; d.qpos[adr + 6] = Math.sin(a / 2);
    for (const b of this.balls) {
      const bq = m.jnt_qposadr[m.body_jntadr[b]];
      const px = d.qpos[bq] + dx - x, py = d.qpos[bq + 1] + dy - y;
      d.qpos[bq] = x + c * px - s * py; d.qpos[bq + 1] = y + s * px + c * py;
    }
    this.mj.mj_forward(m, d);
    // a placement is a new start, not motion: the sensors start over there (Pinpoint set to the known start pose, IMU yaw 0 like a hub reset at the start line)
    this.startHeadingDeg = headingDeg;
    if (this.pinpoint) { this.pinpoint.rebase(); this.pinpoint.reset(x, y, headingDeg); }
    if (this.javaPinpoint) { if (this.d.time < this.javaPinpoint.prev.t - 1e-9) this.javaPinpoint.restart(); else this.javaPinpoint.rebase(); }   // (a new field: the Pinpoint is switched on again here, before a program sets its pose)
    if (this.hubImu) { this.hubImu.prevH = headingDeg; this.hubImu.h = 0; }
    if (this.onTeleport) this.onTeleport();
  }

  // ---------- the clock, scoring, aiming and the robot code (Match.*)
  endClock() { this.over = true; this.tOver = this.d.time; }   // the clock stands still from here
  clock() {
    const now = this.over && this.tOver != null ? this.tOver : this.d.time;
    if (this.t0 === null) return this.practice ? 0 : (this.autoLimit || MATCH_S);
    return this.practice ? now - this.t0 : Math.max(0, (this.autoLimit || MATCH_S) - (now - this.t0));
  }
  // the CELL the driver assist aims at: only the DRIVER's choice (T / Y on the keyboard, sideManual), 'up' until they switch. (It used to follow
  // the true HIVE tip count: the robot cannot sense that, so it no longer switches by itself.)
  side() { if (this.sideLatch) return this.sideLatch; if (this.sideManual) return this.sideManual; return 'up'; }
  hiveDeg() { return this.d.qpos[this.hq] / D2R; }
  heldCount() {
    let n = 0;
    for (let i = 0; i < this.allBalls.length; i++) if (heldAt(this.toRobot(this.ballPos(i)))) n++;
    return n;
  }
  matchTime() { return this.t0 !== null ? this.d.time - this.t0 : 0; }
  bookkeeping() {
    const d = this.d, t = d.time;
    // a POLLEN scores once it has rested in a CELL (cell_rest_update)
    for (let i = 0; i < this.allBalls.length; i++) {
      const b = this.allBalls[i], p = this.ballPos(i);
      let st = this.rest.get(b);
      if (!st || t <= st[0]) { this.rest.set(b, [t, p, null]); continue; }
      const v = Math.hypot(p[0] - st[1][0], p[1] - st[1][1], p[2] - st[1][2]) / (t - st[0]);
      let since = st[2];
      // a shot: a POLLEN flying up and away from close to the robot (counted for the Driving Review, whatever code runs)
      if (p[2] < 0.3) this.airborneShots.delete(b);   // (back down: it can be shot again)
      else if (v > 3 && p[2] > 0.35 && (p[2] - st[1][2]) / (t - st[0]) > 1 && !this.airborneShots.has(b) && Math.hypot(p[0] - d.xpos[3 * this.chassis], p[1] - d.xpos[3 * this.chassis + 1]) < 0.6) { this.airborneShots.add(b); this.shots++; }
      if (inCellBox(p) && v < 0.3) { since = since === null ? t : since; if (t - since >= 0.5 - 1e-9) this.scored.add(b); } else since = null;
      this.rest.set(b, [t, p, since]);
    }
    const off = Math.abs(this.hiveDeg() - this.hiveHomeDeg);
    const side = off < 15 ? 'home' : (off > 45 ? 'over' : null);
    if (side && side !== this.tippedSide) { this.tips++; this.tippedSide = side; this.events.push([+t.toFixed(2), 'HIVE tip']); }
    const h = this.heldCount();
    if (h !== this.lastHeld) { this.events.push([+t.toFixed(2), `POLLEN in the robot ${h}`]); this.lastHeld = h; }
  }
  // FTC BIOBUZZ 2026-27 Competition Manual, Table 10-2 (Section 10.5.5): LEAVE 3 (AUTO), PARK 5 (AUTO and TELEOP), HIVE TIP 20 (AUTO and TELEOP),
  // POLLEN/NECTAR remaining in the CELL 2 (TELEOP only), Bottom NECTAR Bonus 5, owned FLOWER 2, GARDEN 1 (TELEOP). LEAVE = no longer touching the perimeter wall.
  // Not scored here: PARK, GARDEN, FLOWER ownership and the bottom NECTAR bonus (their zone sizes are not in the manual text).
  judgeAuto() { const [x, y, hd] = this.pose(); this.autoEnd = { leave: !this.againstWall(x, y, hd), tips: this.tips }; }
  officialScore() {
    const cells = this.bluePoints()[1];
    let rows, phase, fin;
    if (this.autoLimit) {
      const e = this.autoEnd, [x, y, hd] = this.pose();
      const leave = e ? e.leave : !this.againstWall(x, y, hd), tips = e ? e.tips : this.tips;
      rows = [['LEAVE (off the perimeter wall)', leave ? 1 : 0, 3], ['HIVE TIP', tips, 20], ['PARK: zone size unknown, not scored', 0, 5]]; phase = 'AUTO'; fin = !!e;
    } else if (this.autoCarry) {   // a full match: AUTO's points (judged at 0:30) carried over; TELEOP counts only the tips after AUTO
      rows = [['AUTO (LEAVE + HIVE TIPs at 0:30)', 1, this.autoCarry.total], ['HIVE TIP in TELEOP', Math.max(0, this.tips - this.autoCarry.tips), 20], ['POLLEN/NECTAR in the CELL (entered after the start; assumed rule)', cells, 2], ['PARK: zone size unknown, not scored', 0, 5]]; phase = 'MATCH'; fin = this.over;
    } else { rows = [['HIVE TIP', this.tips, 20], ['POLLEN/NECTAR in the CELL (entered after the start; assumed rule)', cells, 2], ['NECTAR placed before the match: ' + this.bluePoints()[2] + ' still in the CELL (rule not in the manual text here: not counted)', 0, 2], ['PARK: zone size unknown, not scored', 0, 5]]; phase = 'TELEOP'; fin = this.over; }
    return { phase, rows, total: rows.reduce((a, r) => a + r[1] * r[2], 0), final: fin };
  }
  bluePoints() {
    const d = this.d; let n = 0, pre = 0;
    for (const b of this.cellBodies) {
      const p = [d.xpos[3 * b], d.xpos[3 * b + 1], d.xpos[3 * b + 2]];
      const v = Math.hypot(d.cvel[6 * b + 3], d.cvel[6 * b + 4], d.cvel[6 * b + 5]);
      if (p[2] > 0.85 && Math.abs(p[0] - 0.324) < 0.30 && Math.abs(p[1]) < 0.75 && v < 0.3) { if (this.prePlaced && this.prePlaced.has(b)) pre++; else n++; }
    }
    return [20 * this.tips + 2 * n, n, pre];
  }
  aimPose() { return this.visionPose && !this.codeMode ? this.visionPose() : null; }   // never the true pose: no Limelight + Pinpoint estimate (or a running OpMode) = no aim   // (main.js: the Limelight + Pinpoint estimate; null = the Limelight sees no tags)
  aim() {
    const w = this.window[this.side()], vp = this.aimPose();
    if (!vp) { this.sol.hasTarget = false; this.sol.turretTargetDeg = this.turretDeg(); return this.sol.distanceM || 0; }   // no target: hold the turret where it is
    const [x, y, h] = vp, hr = h * D2R;
    // the app's pose() heading is 0 = +y; auto_sim.pose() uses atan2(fwd) form: heading angle of the forward axis from +x
    const hf = hr + Math.PI / 2;
    const ax = x - 0.05 * Math.cos(hf), ay = y - 0.05 * Math.sin(hf);
    const D = Math.hypot(w[0] - ax, w[1] - ay);
    let bearing = Math.atan2(w[1] - ay, w[0] - ax) - hf;
    bearing = Math.atan2(Math.sin(bearing), Math.cos(bearing)) / D2R;
    this.sol.distanceM = D; this.sol.turretTargetDeg = bearing; this.sol.hasTarget = true;
    return D;
  }
  offSquare() {
    const vp = this.aimPose(); if (!vp) return [Infinity, 180];   // (no vision estimate: no shot)
    const w = this.window[this.side()], s = this.side() === 'up' ? 1 : -1, [x, y, h] = vp, hf = h * D2R + Math.PI / 2;
    const ax = x - 0.05 * Math.cos(hf), ay = y - 0.05 * Math.sin(hf);
    const D = Math.hypot(ax - w[0], ay - w[1]);
    return [D, Math.acos(clamp(s * (ay - w[1]) / Math.max(D, 1e-6), -1, 1)) / D2R];
  }
  waiting() {
    for (let i = 0; i < this.allBalls.length; i++) {
      const q = this.toRobot(this.ballPos(i));
      if (q[2] > 0.18 && q[1] < 0.02 && q[2] < 0.30 && Math.abs(q[0]) < 0.12) return true;
    }
    return false;
  }
  shootTick(shooting) {
    if (this.codeMode || this.disabled || this.over) return;   // the user's own Java OpMode is driving the shooter
    if (!shooting) {
      this.sideLatch = null;
      if (this.sol) { this.setGate('closed'); this.feederPower = 0; this.sol = null; }
      if (this.prespin && !this.over) {
        if (!this.pre) this.pre = new ShotSolverPort(this.K, 'MIDDLE');
        const keep = this.sol; this.sol = this.pre; this.aim(); this.sol = keep;
        this.setTurret(this.pre.turretTargetDeg);
        this.setShooterRpm(this.pre.targetRpm());
      } else this.setShooterRpm(0);
      return;
    }
    if (!this.sideLatch) this.sideLatch = this.side();
    if (!this.sol) { this.sol = new ShotSolverPort(this.K, 'MIDDLE'); this.aim(); this.sol.startUnload(this.d.time); this.gateOpen = this.loadingFirst = false; }
    this.aim();
    this.setTurret(this.sol.turretTargetDeg);
    const wheel = this.shooterRpm();
    this.setShooterRpm(this.sol.wheelCommandRpm(this.d.time, wheel));
    if (!this.sol.hasTarget) { this.hint = 'no target: the Limelight sees no AprilTag'; this.feederPower = 0; return; }
    const [D, off] = this.offSquare();
    const [lo, hi] = this.profile.shot.window_m;
    if (!(lo <= D && D <= hi && off <= this.profile.shot.max_off_square_deg)) {
      this.hint = D > hi ? 'move closer to the CELL' : D < lo ? 'move further from the CELL' : "move round towards the CELL's front";
      this.feederPower = 0; return;
    }
    if (Math.abs(this.spineDeg() - this.spineSet) > 0.5) { this.hint = 'hood moving'; this.feederPower = 0; return; }
    this.hint = '';
    let feeding = false;
    if (this.sol.shots === 0 && !(this.feedSensor ? this.feedSensor() : this.waiting())) {   // (is a POLLEN at the feeder? the colour sensor there says, as on the robot)
      this.setGate('open'); this.transferPower = 1; this.intakePower = 1; this.loadingFirst = true; }
    else {
      if (this.loadingFirst && this.sol.shots === 0) { this.setGate('closed'); this.transferPower = 0; this.intakePower = 0; this.loadingFirst = false; }
      feeding = this.sol.feedNow(this.d.time, wheel, this.turretDeg());
    }
    this.feederPower = feeding ? 1 : 0;
    if (feeding) this.transferPower = 1;
    if (this.sol.shots >= 1 && !this.gateOpen) { this.setGate('open'); this.gateOpen = true; }
    if (this.gateOpen) { this.transferPower = 1; this.intakePower = 1; }
  }
  againstWall(x, y, hd) {
    const a = hd * D2R, ca = Math.cos(a), sa = Math.sin(a), lim = HOLD_WALL_M - 0.05, f = this.P.robot_footprint_half_m;
    for (const [dx, dy] of [[f, f], [-f, f], [f, -f], [-f, -f]])
      if (Math.abs(x + dx * ca - dy * sa) > lim || Math.abs(y + dx * sa + dy * ca) > lim) return true;
    return false;      // (HIVE contact check omitted: the app lets go of the hold there; handled by the contact test below)
  }
  holdTurn(c) {
    const turn = c.turn, t = this.d.time, hd = (this.hubImu ||= new HubImuSim(this)).yaw();   // (heading hold steers by the hub IMU only)
    const gap = t - this.holdT > 0.1 || t < this.holdT;
    const jump = this.holdT >= 0 ? Math.abs(((hd - this.holdLast + 180) % 360 + 360) % 360 - 180) > 10 : true;
    this.holdT = t; this.holdLast = hd;
    if (turn !== 0 || gap || jump || !(this.headingHold && c.hold)) { this.holdDeg = null; return turn; }   // (no 'touching a wall or HIVE' release: the robot has no sensor for that)
    const rate = this.hubImu.rate();
    if (this.holdDeg === null) { if (Math.abs(rate) > HOLD_CAPTURE_DPS) return 0; this.holdDeg = hd; }
    const err = ((this.holdDeg - hd + 180) % 360 + 360) % 360 - 180;
    return clamp(-HOLD_KP * err + HOLD_KD * rate, -HOLD_MAX, HOLD_MAX);
  }
  touchingHive() {
    // the app's against_wall: the robot touching a HIVE lets go of the heading hold.
    // d.contact returns a NEW copy of the contact list (an MjContactVec in the WebAssembly heap) and each .get(i) a new
    // MjContact: both must be .delete()d, or every call leaks memory (this leak used to fill the 2 GB heap in ~15 s).
    const d = this.d, m = this.m, root = m.body_rootid[this.chassis];
    if (!this.hiveBodies) { this.hiveBodies = new Set(); for (let b = 0; b < m.nbody; b++) { const n = this.mj.mj_id2name(m, this.mj.mjtObj.mjOBJ_BODY.value, b) || ''; if (n.startsWith('hive_')) this.hiveBodies.add(b); } }
    if (d.ncon === 0) return false;
    const con = d.contact;
    try {
      const n = Math.min(d.ncon, con.size());
      for (let i = 0; i < n; i++) {
        const ci = con.get(i);
        const g1 = ci.geom1, g2 = ci.geom2;
        ci.delete();
        const b1 = m.geom_bodyid[g1], b2 = m.geom_bodyid[g2];
        if ((this.hiveBodies.has(b1) && m.body_rootid[b2] === root) || (this.hiveBodies.has(b2) && m.body_rootid[b1] === root)) return true;
      }
    } finally { con.delete(); }
    return false;
  }
  control(c, dt) {
    if (this.over || this.disabled) { this.setDrive(0, 0, 0); this.transferPower = this.intakePower = 0; this.feederPower = 0; this.setShooterRpm(0); this.setGate('closed'); return; }
    let fwd = c.forward, side = c.strafe;
    if (this.fieldCentric) {
      // Field-centric like a real TeleOp that resets the hub IMU at the start: "forward" is the way the robot faced when the IMU was
      // reset (yaw 0), whatever way it has turned since. th = IMU yaw (deg, counter-clockwise +), drift and all.
      // (Fixed 2026-12-15: the old formula was 90 deg off, so W strafed the robot left and A drove it forward.)
      const th = (this.hubImu ||= new HubImuSim(this)).yaw() * D2R, F = c.forward, S = c.strafe;
      fwd = F * Math.cos(th) - S * Math.sin(th);
      side = F * Math.sin(th) + S * Math.cos(th);
    }
    this.setDrive(fwd, side, this.holdTurn(c));
    if (c.events && c.events.has('jaws')) this.buttonA();
    if (!c.shoot) {
      let intake = c.intake; this.intakePaused = false;
      {   // (no automatic 'intake paused at 4 POLLEN': the real robot cannot count what it holds, so you watch the G407 limit yourself)
        if (this.hint.startsWith('4 POLLEN held')) this.hint = '';
        if (intake && this.wedgeDeg() < 45) this.hint = 'wedge blade down: loose POLLEN need it folded (J / A)';
        else if (this.hint.startsWith('wedge blade down')) this.hint = '';
      }
      this.intakePower = intake ? 1 : 0; this.transferPower = intake ? 1 : 0;
    }
  }
  buttonA() {
    const cyc = this.profile.wedge_cycle, presets = { down: 0, up: 90, ...this.profile.wedge_presets };
    const goal = this.servos.wedge.goal / D2R;
    const now = Object.entries(presets).reduce((a, b) => Math.abs(b[1] - goal) < Math.abs(a[1] - goal) ? b : a)[0];
    const nxt = cyc.includes(now) ? cyc[(cyc.indexOf(now) + 1) % cyc.length] : cyc[0];
    this.setWedge(presets[nxt]);
  }
  wedgePresetNow() {
    const presets = { down: 0, up: 90, ...this.profile.wedge_presets }, goal = this.servos.wedge.goal / D2R;
    return Object.entries(presets).reduce((a, b) => Math.abs(b[1] - goal) < Math.abs(a[1] - goal) ? b : a)[0];
  }
  // Yield between solver steps without polling sensors or changing inputs
  // until the entire control interval is complete. Headless calls run to completion.
  advance(seconds, c, maxSteps = Infinity) {
    const end = this.advanceEnd ?? (this.d.time + seconds);
    while (this.d.time < end - 1e-9) {
      if (this.advanceEnd == null && this.d.time >= this.nextLoop) { this.nextLoop = this.d.time + this.P.control_tick_s; this.shootTick(!!c.shoot && !this.over); }
      const n = Math.max(1, Math.round(Math.min(this.P.control_tick_s, end - this.d.time) / (this.dt0 ?? this.dt)));
      const tb = this.d.time;
      const count = Math.min(n, maxSteps);
      this.step(count);
      if (count < n && this.d.time >= tb) {
        this.advanceEnd = end;
        return false;
      }
      this.advanceEnd = null;
      (this.pinpoint ||= new PinpointSim(this)).tick(); if (this.javaPinpoint) this.javaPinpoint.tick(); (this.hubImu ||= new HubImuSim(this)).tick();   // (the robot's own sensors, on sim time)
      if (this.d.time < tb - 1e-9) { this.reset(); this.message = 'The physics went unstable for a moment: the match was restarted.'; return; }
    }
    this.bookkeeping();
    if (this.t0 !== null && !this.practice && this.clock() <= 1e-9 && !this.over) {
      this.endClock();
      if (this.autoLimit) this.judgeAuto();   // (LEAVE and HIVE TIPs are judged at the end of AUTO)
    }
  }
  setPractice(on) { this.practice = on; }

}

function inCellBox(p) { return p[2] > 0.85 && Math.abs(p[0] - 0.324) < 0.30 && Math.abs(p[1]) < 0.75; }
export class Mulberry { constructor(a) { this.s = a; } next() { let a = this.s | 0; a = a + 0x6D2B79F5 | 0; this.s = a; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; } }   // (explicit random state for repeatable runs)
function mulberry(a) { return new Mulberry(a); }
