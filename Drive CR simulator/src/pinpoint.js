// goBILDA Pinpoint Odometry Computer (and the Control Hub IMU) for the Drive CR sim.
// The Pinpoint reads two dead-wheel odometry pods and its own IMU about 1500 times a second and works out where the robot is
// by adding up small moves (dead reckoning). This model does the same thing from simulated pod counts and a simulated gyro,
// so it drifts the way the real one does instead of knowing the truth.
// Sources (goBILDA Pinpoint user guide and GoBildaPinpointDriver.java, checked 2026-12-14): 1500 Hz update, I2C 0x31,
// 4-bar pod 19.89436789 ticks/mm, swingarm pod 13.26291192 ticks/mm, X pod offset = how far LEFT of the tracking centre the
// forward-measuring pod is, Y pod offset = how far FORWARD the sideways-measuring pod is, robot frame X forward / Y left,
// heading + = counter-clockwise, about 0.25 s IMU calibration after reset, "within 6 mm" normal tracking error.
// ESTIMATES (est): where the pods sit on YOUR robot (POD_X_LEFT_MM, POD_Y_FWD_MM: measure them), gyro noise / bias drift /
// scale error, pod scrub. Every number here is a guess to replace with your robot's.
const D2R = Math.PI / 180;
export const PINPOINT = {
  hz: 1500,
  POD_X_LEFT_MM: -84.0,    // est (goBILDA example value): forward pod sits 84 mm RIGHT of centre. MEASURE yours.
  POD_Y_FWD_MM: -168.0,    // est (goBILDA example value): sideways pod sits 168 mm BEHIND centre. MEASURE yours.
  ticksPerMm: 19.89436789, // goBILDA 4-bar pod (13.26291192 for the swingarm pod)
  gyroNoiseDegPerS: 0.02,  // est: random wobble of the measured turn rate
  gyroBiasDegPerMin: 0.15, // est: slow heading drift when still (goBILDA: over 1 deg/min is abnormal)
  gyroScale: 1.0015,       // est: the gyro reads 0.15 % too much turn
  podScrub: 0.002,         // est: pods read 0.2 % short (wheel scrub / compression)
};
export class PRng {   // (explicit random state for repeatable runs)
  constructor(seed) { this.s = seed >>> 0; }
  u() { const s = this.s = (this.s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }
  g() { let a = 0; while (a === 0) a = this.u(); return Math.sqrt(-2 * Math.log(a)) * Math.cos(2 * Math.PI * this.u()); }
}
function rng(seed) { return new PRng(seed); }
const wrap = (a) => ((a + 180) % 360 + 360) % 360 - 180;

// The sim's convention: field metres, heading deg, 0 = robot facing +y, + = turn left. Robot forward = (-sin h, cos h), left = (-cos h, -sin h).
export class PinpointSim {
  // opts.java: the Pinpoint YOUR OpMode talks to (its own instance, round 1 R5). It starts with the device's power-on configuration (offsets 0 / 0,
  // directions FORWARD; the goBILDA user guide says the configuration is lost at every power cycle and must be sent by the code; it does not
  // document a default encoder resolution: the sim ASSUMES the 4-bar pod value until setEncoderResolution is called) and keeps what your code
  // set until the page is reloaded (the device stays powered between OpModes). Without opts.java: the sim's own driver assist / AI, which stands
  // in for a correctly configured robot (it uses the pods' true geometry).
  constructor(mt, seed = 7177, opts = {}) { this.mt = mt; this.seed = seed; this.java = !!opts.java; this.restart(); }
  restart() {
    const [x, y, h] = this.mt.pose();
    this.r = rng(this.seed); this.bias = (this.r.u() < 0.5 ? -1 : 1) * PINPOINT.gyroBiasDegPerMin / 60;   // deg/s
    this.prev = { x, y, h, t: this.mt.d.time };
    this.encX = 0; this.encY = 0; this.lastQX = this.lastQY = undefined;                  // what the pods' encoders count (continuous; reads are rounded down)
    this.est = { x, y, h };                        // where the Pinpoint thinks the robot is (sim field frame; the Java side maps to its own frame)
    this.gyroH = h;                                // the Pinpoint IMU's own heading (deg)
    this.vel = [0, 0, 0]; this.lastT = this.mt.d.time; this.calUntil = -1;
    // what the Java code has told the device (FTC GoBildaPinpointDriver); defaults as the driver ships
    if (!this.cfg) this.cfg = { xOff: 0, yOff: 0, res: PINPOINT.ticksPerMm, dirX: 1, dirY: 1 };   // (kept over a field reset: the device stays powered)
    this.origin = { x, y, h };                     // the Pinpoint's (0,0,0): where it was powered on / last reset
    this.useCfg = this.java;                       // the Java device always uses what it was told; the sim's own AI the pods' true geometry
  }
  // called after every physics chunk (sim time); integrates at the Pinpoint's 1500 Hz rate inside the chunk
  tick() {
    const mt = this.mt, t = mt.d.time;
    if (t < this.prev.t - 1e-9) { this.restart(); return; }
    const dt = t - this.prev.t; if (dt <= 0) return;
    const [x, y, h] = mt.pose(), p = this.prev, n = Math.max(1, Math.round(dt * PINPOINT.hz));
    const dh = wrap(h - p.h);
    const cfg = this.useCfg ? this.cfg : { xOff: PINPOINT.POD_X_LEFT_MM, yOff: PINPOINT.POD_Y_FWD_MM, res: PINPOINT.ticksPerMm, dirX: 1, dirY: 1 };
    for (let i = 0; i < n; i++) {
      // the true motion in this 1/1500 s slice (straight-line between the chunk's ends, which is exact enough at 1 ms physics)
      const f0 = i / n, f1 = (i + 1) / n, ha = p.h + dh * f0, hb = p.h + dh * f1, hm = (ha + hb) / 2 * D2R;
      const dx = (x - p.x) / n, dy = (y - p.y) / n, dth = (hb - ha) * D2R;
      const fwd = -Math.sin(hm) * dx + Math.cos(hm) * dy, left = -Math.cos(hm) * dx - Math.sin(hm) * dy;   // metres, robot frame
      // the pods: forward pod at (0, POD_X_LEFT), sideways pod at (POD_Y_FWD, 0); a turn moves them too
      const podX = (fwd * 1000 - dth * PINPOINT.POD_X_LEFT_MM) * (1 - PINPOINT.podScrub), podY = (left * 1000 + dth * PINPOINT.POD_Y_FWD_MM) * (1 - PINPOINT.podScrub);
      this.encX += podX * PINPOINT.ticksPerMm; this.encY += podY * PINPOINT.ticksPerMm;
      // the gyro
      const sl = 1 / PINPOINT.hz, gd = (hb - ha) * PINPOINT.gyroScale * (cfg.yaw ?? 1) + (this.bias + PINPOINT.gyroNoiseDegPerS * this.r.g() * Math.sqrt(PINPOINT.hz)) * sl * (mt.d.time >= this.calUntil ? 1 : 0);
      const gh0 = this.gyroH; this.gyroH += gd;
      // the Pinpoint's own maths: pod counts -> mm with the resolution you set, take out the turn with the offsets you set
      const cx = this.qX(), cy = this.qY(), ddX = (cx - (this.lastQX ?? cx)) * cfg.dirX / cfg.res, ddY = (cy - (this.lastQY ?? cy)) * cfg.dirY / cfg.res;
      this.lastQX = cx; this.lastQY = cy;
      const gth = gd * D2R, ef = ddX + gth * cfg.xOff, el = ddY - gth * cfg.yOff, em = (gh0 + gd / 2) * D2R;
      this.est.x += (-Math.sin(em) * ef - Math.cos(em) * el) / 1000; this.est.y += (Math.cos(em) * ef - Math.sin(em) * el) / 1000; this.est.h = this.gyroH;
    }
    if (t - this.lastT > 0) { const k = 1 / (t - this.lastT), hh = this.est.h * D2R, vx = (this.est.x - (this.pv?.x ?? this.est.x)) * k, vy = (this.est.y - (this.pv?.y ?? this.est.y)) * k;
      this.vel = [(-Math.sin(hh) * vx + Math.cos(hh) * vy), (-Math.cos(hh) * vx - Math.sin(hh) * vy), wrap(this.est.h - (this.pv?.h ?? this.est.h)) * k]; }
    this.pv = { ...this.est }; this.lastT = t;
    this.prev = { x, y, h, t };
  }
  qX() { return this.encX < 0 ? -Math.floor(-this.encX) : Math.floor(this.encX); }   // (whole ticks)
  qY() { return this.encY < 0 ? -Math.floor(-this.encY) : Math.floor(this.encY); }
  // ---- for the sim's own AI (the API promised to the "AI that plays the whole game" thread)
  pose() { return [this.est.x, this.est.y, wrap(this.est.h)]; }                     // [x m, y m, heading deg] sim field frame
  velocity() { return this.vel.slice(); }                                             // [forward m/s, left m/s, turn deg/s] robot frame
  rebase() { const [x, y, h] = this.mt.pose(); this.prev = { x, y, h, t: this.mt.d.time }; this.lastT = this.mt.d.time; this.pv = null; }   // the robot was picked up and put down: that is not driving
  reset(x, y, headingDeg) { this.est = { x, y, h: headingDeg }; this.gyroH = headingDeg; this.pv = null; }
  error() { const [x, y, h] = this.mt.pose(); return { dx: this.est.x - x, dy: this.est.y - y, dh: wrap(this.est.h - h) }; }

  // ---- FTC SDK side: hardwareMap.get(GoBildaPinpointDriver.class, "odometry") (method names from GoBildaPinpointDriver.java, FTC SDK 10.x)
  javaDevice(name, Pose2D) {
    const self = this, mm = (u) => ({ MM: 1, CM: 10, METER: 1000, INCH: 25.4 })[String(u)] ?? 1;
    // the device's own frame: origin and axes where it was last reset (X forward, Y left, heading CCW)
    const local = () => { const o = self.origin, a = (o.h + 90) * D2R, dx = (self.est.x - o.x) * 1000, dy = (self.est.y - o.y) * 1000;
      return { X: Math.cos(a) * dx + Math.sin(a) * dy, Y: -Math.sin(a) * dx + Math.cos(a) * dy, H: (self.est.h - o.h) * D2R }; };   // mm, mm, rad (unnormalised)
    const setLocal = (X, Y, H) => { const o = self.origin, a = (o.h + 90) * D2R; self.est.x = o.x + (Math.cos(a) * X - Math.sin(a) * Y) / 1000; self.est.y = o.y + (Math.sin(a) * X + Math.cos(a) * Y) / 1000; self.est.h = o.h + H / D2R; self.gyroH = self.est.h; self.pv = null; };
    let status = 'NOT_READY', snap = { X: 0, Y: 0, H: 0, vX: 0, vY: 0, vH: 0, eX: 0, eY: 0 };
    const read = () => { const L = local(), [vf, vl, vh] = self.vel; snap = { ...L, vX: vf * 1000, vY: vl * 1000, vH: vh * D2R, eX: self.qX(), eY: self.qY() }; status = self.mt.d.time < self.calUntil ? 'CALIBRATING' : 'READY'; };   // (everything the program reads is from the last update())
    const norm = (a) => Math.atan2(Math.sin(a), Math.cos(a));   // (AngleUnit.toRadians() gives -180 to 180 degrees)
    const cal = () => { self.calUntil = self.mt.d.time + 0.25; };
    const dev = {
      name, getDeviceName: () => 'goBILDA Pinpoint Odometry Computer', getManufacturer: () => 'Other', getDeviceID: () => 1, getDeviceVersion: () => 2,
      update(what) { const old = snap, was = status; read(); if (what !== undefined) { snap = { ...old, H: snap.H }; status = was; } }, initialize: () => true,
      setOffsets(xOff, yOff, unit) { self.cfg.xOff = xOff * (unit !== undefined ? mm(unit) : 1); self.cfg.yOff = yOff * (unit !== undefined ? mm(unit) : 1); },
      setEncoderResolution(r, unit) { if (typeof r === 'string') self.cfg.res = /SWINGARM/i.test(r) ? 13.26291192 : 19.89436789; else self.cfg.res = r * (unit !== undefined ? mm(unit) : 1);   // (the SDK really multiplies here: ticks per inch come out wrong on the robot too, so give ticks per mm)
        },
      setEncoderDirections(x, y) { self.cfg.dirX = /REVERSE/.test(String(x)) ? -1 : 1; self.cfg.dirY = /REVERSE/.test(String(y)) ? -1 : 1; },
      setYawScalar(k) { self.cfg.yaw = +k || 1; }, getYawScalar: () => self.cfg.yaw ?? 1, recalibrateIMU() { cal(); },
      resetPosAndIMU() { self.origin = { ...self.est }; cal(); },   // (position and heading go to 0 where the robot is now)
      setPosition(p) { const u = p.__unit || 'MM', au = p.__aunit || 'DEGREES'; setLocal(p.x * mm(u), p.y * mm(u), norm(String(au) === 'RADIANS' ? p.h : p.h * D2R)); },
      setPosX(v, u) { const L = local(); setLocal(v * mm(u), L.Y, L.H); }, setPosY(v, u) { const L = local(); setLocal(L.X, v * mm(u), L.H); }, setHeading(v, u) { const L = local(); setLocal(L.X, L.Y, norm(String(u) === 'RADIANS' ? v : v * D2R)); },
      getPosition() { const h = Math.atan2(Math.sin(snap.H), Math.cos(snap.H)); return new Pose2D('MM', snap.X, snap.Y, 'RADIANS', h); },
      getVelocity() { return new Pose2D('MM', snap.vX, snap.vY, 'RADIANS', snap.vH); },
      getPosX: (u) => snap.X / (u !== undefined ? mm(u) : 1), getPosY: (u) => snap.Y / (u !== undefined ? mm(u) : 1),
      getHeading: (u) => { if (u === undefined) return snap.H; const h = Math.atan2(Math.sin(snap.H), Math.cos(snap.H)); return String(u) === 'DEGREES' ? h / D2R : h; }, getHeadingU: (u) => String(u) === 'DEGREES' ? snap.H / D2R : snap.H,   // (AngleUnit: -180 to 180. UnnormalizedAngleUnit: the full count of turns)
      getVelX: (u) => snap.vX / (u !== undefined ? mm(u) : 1), getVelY: (u) => snap.vY / (u !== undefined ? mm(u) : 1), getHeadingVelocity: (u) => String(u) === 'DEGREES' ? snap.vH / D2R : snap.vH, getHeadingVelocityU: (u) => String(u) === 'DEGREES' ? snap.vH / D2R : snap.vH, getVelH: () => snap.vH,
      getEncoderX: () => snap.eX, getEncoderY: () => snap.eY,
      getDeviceStatus: () => status, getLoopTime: () => Math.round(1e6 / PINPOINT.hz), getFrequency: () => PINPOINT.hz,
      getXOffset: (u) => self.cfg.xOff / (u !== undefined ? mm(u) : 1), getYOffset: (u) => self.cfg.yOff / (u !== undefined ? mm(u) : 1),
      setErrorDetectionType() {}, setBulkReadScope() {}, getPitch: () => 0, getRoll: () => 0, getQuaternion: () => ({ w: Math.fround(Math.cos(snap.H / 2)), x: 0, y: 0, z: Math.fround(Math.sin(snap.H / 2)), acquisitionTime: 0 }), close() {}, resetDeviceConfigurationForOpMode() {}, getConnectionInfo: () => 'I2C (sim)', getVersion: () => 1,
    };
    return new Proxy(dev, { get: (t, k) => { if (k in t) return t[k]; if (typeof k !== 'string' || k === 'then' || k === 'toJSON' || k.startsWith('__')) return undefined; throw new Error('GoBildaPinpointDriver.' + k + '() is not in the simulated Pinpoint yet'); } });
  }
}

// The Control Hub's own IMU (BHI260AP): its own gyro drift, separate from the Pinpoint's
export class HubImuSim {
  constructor(mt, seed = 9091) { this.mt = mt; this.seed = seed; this.restart(); }
  restart() { const h = this.mt.pose()[2]; this.r = rng(this.seed); this.bias = (this.r.u() < 0.5 ? -1 : 1) * this.mt.P.imu_bias_deg_per_min / 60; this.h = 0; this.prevH = h; this.t = this.mt.d.time; this.w = 0; }   // a real hub reads yaw 0 where it powered up (here: the match start), never the field heading (prevH is only the physics' starting point for measuring turns)
  tick() {
    const t = this.mt.d.time; if (t < this.t - 1e-9) { this.restart(); return; }
    const dt = t - this.t; if (dt <= 0) return;
    const h = this.mt.pose()[2], dh = wrap(h - this.prevH), P = this.mt.P, d = dh * P.imu_yaw_scale + this.bias * dt + P.imu_noise_deg_per_sqrt_s * this.r.g() * Math.sqrt(dt);   // ESTIMATED scale error, drift, noise (robot_profile.json imu_*)
    this.h += d; this.w = d / dt; this.prevH = h; this.t = t;
  }
  yaw() { return this.h; } rate() { return this.w; }
}
