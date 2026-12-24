// Drive CR browser copy: runs a simple FTC Java OpMode (LinearOpMode or iterative OpMode) against the simulated robot.
import { PinpointSim, HubImuSim } from './pinpoint.js';
import { compileJava, sdkEnums } from './javac.js';
import { makeLib, dummy, raise, toJava, EX, ArrayList, HashMap, HashSet, Dbl } from './javalib.js';
import { CONFIGS, DEFAULT_CONFIG, WHAT_TEXT, typeFits } from './robotconfig.js';
// ---- hub time (round 1): opModeIsActive() / idle() / isStopRequested() / opModeInInit() cost no sim time (on the robot they are
// !isStopRequested() && isStarted() plus Thread.yield()). What sets a real loop's rate is hardware I/O: each Lynx hub transaction takes time.
// Every hardware call below adds its cost to the OpMode's hub clock; when that passes the 10 ms physics step the OpMode yields to physics.
// ALL VALUES ARE ESTIMATES (not measured on this team's hubs). Sources for the order of magnitude: gm0 "Loop time optimization" / bulk reads
// (https://gm0.org/en/latest/docs/software/tutorials/bulk-reads.html: a read without bulk caching is its own hub transaction of a few ms;
// one bulk read returns all encoders/velocities of a hub at once). The SDK skips a motor power write whose value has not changed
// (LynxDcMotorController keeps the last power: believed from the SDK source, NOT confirmed here).
export const HUB_COST_MS = {
  motorWrite: 1.5,     // setPower / setVelocity / setMode / setTargetPosition / setDirection-free (ESTIMATE)
  servoWrite: 1.5,     // Servo.setPosition / CRServo.setPower (ESTIMATE)
  motorRead: 1.5,      // getCurrentPosition / getVelocity / isBusy / getCurrent with bulk caching OFF (ESTIMATE)
  bulkRead: 2.5,       // one bulk read of a hub (bulk caching AUTO / MANUAL) (ESTIMATE)
  imuRead: 2.5,        // Control Hub IMU yaw read over I2C (ESTIMATE)
  pinpointUpdate: 1.5, // goBILDA Pinpoint update() over I2C (ESTIMATE)
  llWeb: 4,            // one web request to the Limelight over USB (ESTIMATE)
  colorRead: 2.5,      // REV Color Sensor V3 read over I2C (ESTIMATE)
  forIter: 0.0005,     // CPU per for-loop pass (ESTIMATE: ~0.5 us)
  loopIter: 0.01,      // CPU per while-loop pass with no hardware calls (ESTIMATE: ~10 us on the Control Hub)
};
let HUB = null;   // the runner whose OpMode is executing (one at a time)
const hub = (k) => { if (HUB) HUB.hubCost(k); };
const hubRead = (m, field) => HUB ? HUB.hubRead(m, field) : m[field];
const clsName = c => c && c.n !== undefined ? c.n : String(c);   // DcMotor.class -> 'DcMotor'
const enumOf = (...n) => Object.fromEntries(n.map(k => [k, k]));
// encoder ticks per turn of the output shaft (goBILDA 5203 series: bare motor 28, 1150 rpm 145.1, 435 rpm 384.5)
const TICKS = { shooter: 28, transfer: 145.1, intake: 384.5 };
const SHORT = { METER: 'm', CM: 'cm', MM: 'mm', INCH: 'in' };   // DistanceUnit.toString()
const PART = { getDeviceName() { return this.name || 'device'; }, getConnectionInfo: () => 'simulated', getVersion: () => 1, getManufacturer: () => 'Other', close() {}, resetDeviceConfigurationForOpMode() {} };   // what every HardwareDevice has
const part = o => { for (const k in PART) if (!(k in o)) Object.defineProperty(o, k, { value: PART[k], configurable: true, writable: true }); return o; };
const MAX_SPEED = 0.85;   // setPower(1) in RUN_USING_ENCODER asks for 85% of the motor type's top speed (achieveableMaxRPMFraction in the SDK)
// what getMotorType() gives: a copy of the motor's numbers; only the speed share does something when it is set again
class MotorType {
  constructor(tpr = 28, rpm = 6000, frac = MAX_SPEED) { this.tpr = tpr; this.rpm = rpm; this.frac = frac; } clone() { return new MotorType(this.tpr, this.rpm, this.frac); }
  getTicksPerRev() { return this.tpr; } setTicksPerRev(v) { this.tpr = +v; } getGearing() { return this.tpr / 28; } setGearing() {} getMaxRPM() { return this.rpm; } setMaxRPM(v) { this.rpm = +v; } getAchieveableMaxRPMFraction() { return this.frac; } setAchieveableMaxRPMFraction(v) { this.frac = +v; }
  getAchieveableMaxTicksPerSecond() { return this.tpr * this.rpm / 60 * this.frac; } getAchieveableMaxTicksPerSecondRounded() { return Math.round(this.getAchieveableMaxTicksPerSecond()); }
}
const MODE_OLD = { RUN_WITHOUT_ENCODERS: 'RUN_WITHOUT_ENCODER', RUN_USING_ENCODERS: 'RUN_USING_ENCODER', RESET_ENCODERS: 'STOP_AND_RESET_ENCODER' };
class Motor {
  constructor(name, kind) { this.name = name; this.kind = kind; this.on = true; this.tpr = 28; this.power = 0; this.dir = 'FORWARD'; this.mode = 'RUN_WITHOUT_ENCODER'; this.vel = null; this.pos = 0; this.target = 0; this.zero = 'BRAKE'; }
  // (as LynxDcMotorController does it: the power last sent is remembered for 500 ms and the same value is not sent again in that time)
  setPower(p) { let v = Math.max(-1, Math.min(1, +p || 0)); if (/RUN_TO_POSITION/.test(this.mode)) v = Math.abs(v); const t = simMs(); if (v === this.power && this.sent !== undefined && t - this.sent <= 500 && t >= this.sent) return; hub('motorWrite'); this.power = v; this.sent = t; if (!/STOP_AND_RESET/.test(this.mode)) { this.vel = null; this.on = true; } }
  getPower() { return this.vel !== null && this.freeTps && !(simMs() - (this.sent ?? -1e9) <= 500) ? Math.max(-1, Math.min(1, this.vel / (this.share * this.freeTps))) : this.power; }
  getMotorType() { return (this.type ||= new MotorType(this.tpr, 6000 * 28 / this.tpr)); } setMotorType(t) { this.type = t; } get share() { return this.type ? this.type.frac : MAX_SPEED; }
  setDirection(d) { d = String(d); if (d !== this.dir) { if (this.power && !/RUN_TO_POSITION/.test(this.mode)) this.power = -this.power; if (this.target) this.target = -this.target; if (this.vel) this.vel = -this.vel; } /* (the hub keeps what it was told: only the signs you read change) */ this.dir = d; if (HUB) HUB.syncDrive(this); } getDirection() { return this.dir; }
  setMode(m) { if (/RUN_TO_POSITION/.test(String(m)) && this.noTarget !== false) raise('TargetPositionNotSetException', 'Failed to enable motor. You must set a target position before switching to RUN_TO_POSITION mode'); m = MODE_OLD[m] || String(m); if (m === this.mode) return; hub('motorWrite'); this.mode = m; this.vel = null; this.sent = simMs(); /* (a new mode gets the last setPower() again, also after STOP_AND_RESET_ENCODER) */ if (/STOP_AND_RESET/.test(m)) { this.pos = 0; this.rebase = true; } else this.on = true; } getMode() { return this.mode; }
  setVelocity(v, unit) { const n = (+v || 0) * (unit === undefined ? 1 : this.tpr / (String(unit) === 'RADIANS' ? 2 * Math.PI : 360)); if (!/RUN_USING|RUN_TO/.test(this.mode)) this.setMode('RUN_USING_ENCODER'); hub('motorWrite'); this.vel = Math.max(-32767, Math.min(32767, Math.round(n))); this.on = true; } getVelocity(unit) { const v = hubRead(this, 'tps') || 0; return unit === undefined ? v : v / this.tpr * (String(unit) === 'RADIANS' ? 2 * Math.PI : 360); }
  setTargetPosition(p) { hub('motorWrite'); this.noTarget = false; this.target = Math.trunc(+p || 0); } getTargetPosition() { return this.target; }
  getCurrentPosition() { return Math.trunc(hubRead(this, 'pos')); }
  setZeroPowerBehavior(z) { this.zero = String(z); } getZeroPowerBehavior() { return this.zero; }
  setPIDFCoefficients(mode, c) { if (/RUN_TO_POSITION/.test(String(mode))) { if (c.algorithm !== 'LegacyPID' && (c.i || c.d || c.f)) raise('UnsupportedOperationException', 'setting of pidf coefficients not supported in RUN_TO_POSITION: only p can be given (i, d and f must be 0)'); hub('motorWrite'); this.kpos = +c.p || 0; } else this.setVelocityPIDFCoefficients(c.p, c.i, c.d, c.f); } getPIDFCoefficients(mode) { const [p, i, d, f] = /RUN_TO_POSITION/.test(String(mode)) ? [this.kpos ?? 10, 0, 0, 0] : this.pidf || [10, 3, 0, 0]; const C = HUB && HUB.$R && HUB.$R.PIDFCoefficients; return C ? new C(p, i, d, f) : { p, i, d, f }; }
  setVelocityPIDFCoefficients(p, i, d, f) { hub('motorWrite'); this.pidf = [+p || 0, +i || 0, +d || 0, +f || 0]; this.iv = 0; this.le = undefined; }
  setTargetPositionTolerance(t) { this.tol = +t || 0; } getTargetPositionTolerance() { return this.tol ?? 5; } setPositionPIDFCoefficients(p) { hub('motorWrite'); this.kpos = +p || 0; }
  setPIDCoefficients(mode, c) { this.setPIDFCoefficients(mode, { algorithm: 'LegacyPID', p: c.p, i: c.i, d: c.d, f: /RUN_TO_POSITION/.test(String(mode)) ? 0 : this.pidf ? this.pidf[3] : 0 }); } getPIDCoefficients(mode) { return this.getPIDFCoefficients(mode); }
  setMotorEnable() { hub('motorWrite'); this.on = true; } setMotorDisable() { hub('motorWrite'); this.on = false; } isMotorEnabled() { return this.on; }
  setCurrentAlert(a, unit) { this.alert = (+a || 0) / (String(unit) === 'MILLIAMPS' ? 1000 : 1); } getCurrentAlert(unit) { return (this.alert ?? 99) * (String(unit) === 'MILLIAMPS' ? 1000 : 1); } isOverCurrent() { return this.getCurrent() > (this.alert ?? 99); }
  isBusy() { return /RUN_TO_POSITION/.test(this.mode) && Math.abs(this.target - Math.trunc(hubRead(this, 'pos'))) > (this.tol ?? 5); } setPowerFloat() { this.setZeroPowerBehavior('FLOAT'); this.setPower(0); } getPowerFloat() { return this.zero === 'FLOAT' && this.power === 0; } getDeviceName() { return this.name; } getCurrent(unit) { const mt = HUB && HUB.mt, a = mt && mt.amps ? mt.amps[this.what] : 0; const mA = Math.round(Math.abs(a || 0) * 1000); return String(unit) === 'MILLIAMPS' ? mA : mA / 1000; } getPortNumber() { return this.port || 0; }
}
class Servo {
  getPortNumber() { return this.port || 0; }
  constructor(name, cr) { this.name = name; this.cr = cr; this.pos = 0.5; this.power = 0; this.dir = 'FORWARD'; this.lo = 0; this.hi = 1; this.pwm = true; this.range = { usPulseLower: 600, usPulseUpper: 2400, usFrame: 20000 }; }
  setPosition(p) { let v = Math.max(0, Math.min(1, +p || 0)); if (this.dir === 'REVERSE') v = 1 - v; v = this.lo + v * (this.hi - this.lo); if (v !== this.pos || !this.pwm) hub('servoWrite'); this.pos = v; this.pwm = true; }   // (pos = what the servo itself is told: direction and scaleRange are already in it)
  getPosition() { let v = (this.pos - this.lo) / (this.hi - this.lo); if (this.dir === 'REVERSE') v = 1 - v; return Math.max(0, Math.min(1, v)); }
  setPower(p) { const v = Math.max(-1, Math.min(1, +p || 0)); if (v !== this.power) hub('servoWrite'); this.power = v; } getPower() { return this.power; }
  setDirection(d) { d = String(d); if (this.cr && d !== this.dir && this.power) this.power = -this.power; this.dir = d; } getDirection() { return this.dir; } scaleRange(a, b) { a = Math.max(0, Math.min(1, a)); b = Math.max(0, Math.min(1, b)); if (a >= b) raise('IllegalArgumentException', 'min must be less than max'); this.lo = a; this.hi = b; } getDeviceName() { return this.name; }
  setPwmEnable() { this.pwm = true; } setPwmDisable() { this.pwm = false; this.power = 0; } isPwmEnabled() { return this.pwm; } setPwmRange(r) { this.range = r; } setPulseWidth(us) { hub('servoWrite'); const g = this.range, v = (Math.trunc(us) - g.usPulseLower) / (g.usPulseUpper - g.usPulseLower); this.pwm = true; if (this.cr) this.power = Math.max(-1, Math.min(1, v * 2 - 1)); else this.pos = v; } getPulseWidth() { const g = this.range, v = this.cr ? (this.power + 1) / 2 : this.pos; return Math.trunc(g.usPulseLower + v * (g.usPulseUpper - g.usPulseLower)); } getPwmRange() { return this.range; } getController() { return dummy('ServoController'); }
}
// ElapsedTime runs on SIMULATED time (ms), so timed autos behave the same on a slow computer. simMs() never goes backwards, even after a field reset.
let simMs = () => performance.now();
const PER_MS = { NANOSECONDS: 1e6, MICROSECONDS: 1e3, MILLISECONDS: 1, SECONDS: 1e-3, MINUTES: 1 / 6e4, HOURS: 1 / 36e5, DAYS: 1 / 864e5 };
const nsNow = () => Math.round(simMs() * 1e6);   // whole nanoseconds, like System.nanoTime()
class ElapsedTime {
  static Resolution = { SECONDS: 'SECONDS', MILLISECONDS: 'MILLISECONDS' }; static SECOND_IN_NANO = 1e9; static MILLIS_IN_NANO = 1e6;
  constructor(a) { this.ms = a === 'MILLISECONDS'; this.t0 = typeof a === 'number' ? a : nsNow(); }   // () | (Resolution) | (start time in ns)
  reset() { this.t0 = nsNow(); } seconds() { return (nsNow() - this.t0) / 1e9; }
  time(unit) { const ns = nsNow() - this.t0; return unit === undefined ? ns / (this.ms ? 1e6 : 1e9) : Math.trunc(ns / Math.round(1e6 / PER_MS[String(unit)])); } now(u) { return Math.trunc(nsNow() / Math.round(1e6 / PER_MS[String(u)])); } log() {} getResolution() { return this.ms ? 'MILLISECONDS' : 'SECONDS'; }
  milliseconds() { return this.seconds() * 1000; } nanoseconds() { return nsNow() - this.t0; } startTime() { return this.t0 / (this.ms ? 1e6 : 1e9); } startTimeNanoseconds() { return this.t0; } toString() { return this.time().toFixed(4) + (this.ms ? ' milliseconds' : ' seconds'); }
}
// The SDK's Gamepad: fields, the PlayStation names, copy() (for `previous.copy(gamepad1)`) and the edge methods (aWasPressed() ...: true once per press)
const PAD_BTN = { a: 'a', b: 'b', x: 'x', y: 'y', dpad_up: 'dpadUp', dpad_down: 'dpadDown', dpad_left: 'dpadLeft', dpad_right: 'dpadRight', left_bumper: 'leftBumper', right_bumper: 'rightBumper',
  left_stick_button: 'leftStickButton', right_stick_button: 'rightStickButton', start: 'start', back: 'back', guide: 'guide', left_trigger_pressed: 'leftTrigger', right_trigger_pressed: 'rightTrigger' };   // (trigger buttons: FTC SDK 11.1 and later, pressed from 0.5 up)
const PAD_PS = { cross: 'a', circle: 'b', square: 'x', triangle: 'y', options: 'start', share: 'back', ps: 'guide' };
const PAD_AXES = ['left_stick_x', 'left_stick_y', 'right_stick_x', 'right_stick_y', 'left_trigger', 'right_trigger'];
const PAD_MORE = ['id', 'timestamp', 'touchpad', 'touchpad_finger_1', 'touchpad_finger_2', 'touchpad_finger_1_x', 'touchpad_finger_1_y', 'touchpad_finger_2_x', 'touchpad_finger_2_y'];
class Gamepad {
  constructor() { Object.defineProperty(this, '__e', { value: {}, enumerable: false }); Object.defineProperty(this, '__ps', { value: {}, enumerable: false }); Object.defineProperty(this, '__th', { value: 0.5, writable: true, enumerable: false }); Object.defineProperty(this, '__r', { value: 0, writable: true, enumerable: false }); Object.assign(this, { id: -1, timestamp: 0, touchpad: false, touchpad_finger_1: false, touchpad_finger_2: false, touchpad_finger_1_x: 0, touchpad_finger_1_y: 0, touchpad_finger_2_x: 0, touchpad_finger_2_y: 0 }); this.__clear(); }
  __clear() { for (const k of PAD_AXES) this[k] = 0; for (const k of Object.keys(PAD_BTN)) this[k] = false; } reset() { this.copy(new Gamepad()); }
  // like the SDK: everything the Driver Station sends is copied, the trigger buttons use this gamepad's own threshold, and a change counts as a press or release here
  copy(o) { const v = {}; for (const k of [...PAD_AXES, ...Object.keys(PAD_BTN), ...PAD_MORE]) v[k] = o[k]; this.__set(v); }
  atRest() { return PAD_AXES.every(k => this[k] === 0); }
  __set(v) { v.left_trigger_pressed = v.left_trigger >= this.__th; v.right_trigger_pressed = v.right_trigger >= this.__th; for (const [k, x] of Object.entries(v)) { if (k in PAD_BTN) { if (x && !this[k]) this.__e[k + '+'] = true; if (!x && this[k]) this.__e[k + '-'] = true; } this[k] = x; } for (const p in PAD_PS) { const x = !!this[PAD_PS[p]]; if (x !== !!this.__ps[p]) this.__e[p + (x ? '+' : '-')] = true; this.__ps[p] = x; } }
  __take(k) { const v = !!this.__e[k]; this.__e[k] = false; return v; }
  rumble(a, b, ms) { const one = ms === undefined, t = one ? a : ms; this.__r = t === -1 ? (one || Math.round(a * 255) > 0 || Math.round(b * 255) > 0 ? Infinity : 0) : simMs() + Math.max(0, t) + 95; } rumbleBlips(n) { this.__r = simMs() + n * 350 + 95; } stopRumble() { this.__r = 0; } isRumbling() { return simMs() < this.__r; } runRumbleEffect(e) { this.__r = simMs() + (e && e.ms || 0) + 95; } setLedColor() {} runLedEffect() {}
  type() { return 'XBOX_360'; } getGamepadId() { return this.id; } resetEdgeDetection() { for (const k in this.__e) this.__e[k] = false; } touchpadWasPressed() { return false; } touchpadWasReleased() { return false; } setTriggerThreshold(t) { this.__th = t; } getTriggerThreshold() { return this.__th; } toString() { return `ID: ${this.id} user: 0 lx: ${this.left_stick_x.toFixed(2)} ly: ${this.left_stick_y.toFixed(2)} rx: ${this.right_stick_x.toFixed(2)} ry: ${this.right_stick_y.toFixed(2)} lt: ${this.left_trigger.toFixed(2)} rt: ${this.right_trigger.toFixed(2)}`; }
}
for (const [k, n] of [...Object.entries(PAD_BTN), ...Object.keys(PAD_PS).map(ps => [ps, ps])]   /* (crossWasPressed() and aWasPressed() each remember the press on their own) */) {
  Gamepad.prototype[n + 'WasPressed'] = function () { return this.__take(k + '+'); };
  Gamepad.prototype[n + 'WasReleased'] = function () { return this.__take(k + '-'); };
}
for (const [ps, k] of Object.entries(PAD_PS)) Object.defineProperty(Gamepad.prototype, ps, { get() { return this[k]; }, set(v) { this[k] = v; } });
// motor / servo names -> what they drive on the simulated robot
import { ColorSensors } from './colorsens.js';
export function classify(name) {
  const n = name.toLowerCase();
  const left = /left|(^|[_\s])l([_\s]|$)/.test(n), right = /right|(^|[_\s])r([_\s]|$)/.test(n), front = /front|forward/.test(n), back = /back|rear/.test(n);
  if (/turret|susan/.test(n)) return 'turret';
  if (/angle|flap|hood/.test(n)) return 'angle';
  if (/intake.*servo|servo.*intake|feed.*servo/.test(n) && !/feed_servo_1/.test(n)) return 'feeder';
  if (/launch|shoot|fly/.test(n)) return 'shooter';
  if (/intake|collect|sweep/.test(n) && !/servo/.test(n)) return 'intake';
  if (/ramp|transfer|feed|index|conveyor|belt|windmill/.test(n)) return 'transfer';
  if (/gate/.test(n)) return 'gate';
  if (/(^|[_\s])(lf|fl)([_\s]|$)|^(lf|fl)/.test(n) || (left && front)) return 'FL';
  if (/(^|[_\s])(rf|fr)([_\s]|$)|^(rf|fr)/.test(n) || (right && front)) return 'FR';
  if (/(^|[_\s])(lb|bl|lr|rl)([_\s]|$)|^(lb|bl)/.test(n) || (left && back)) return 'BL';
  if (/(^|[_\s])(rb|br|rr)([_\s]|$)|^(rb|br)/.test(n) || (right && back)) return 'BR';
  if (/drive/.test(n) && left) return 'FL';
  if (/drive/.test(n) && right) return 'FR';
  return null;
}

export class JavaRunner {
  constructor(mt) { this.mt = mt; this.running = false; this.error = null; this.info = null; this.pending = []; this.devices = new Map(); this.guard = 0; this.files = new Map(); this.configName = DEFAULT_CONFIG; this.guessNames = false; this.extra = []; this.hubT = 0; this.state = 'STOPPED'; }
  setExtraFiles(files) { this.extra = (files || []).filter(f => f && f.src); }
  // the program: the OpMode and the other files of its package, compiled by javac.js. Nothing else runs.
  load(src) {
    this.stop(); this.error = null; this.info = null; this.tr = null; this.shown = [];   // (a program that does not load must not leave the old one's name on the screen)
    const own = (/\bpublic\s+(?:final\s+)?class\s+(\w+)/.exec(src) || /\bclass\s+(\w+)/.exec(src) || [])[1], pkg = s => (/^[ \t]*package\s+([\w.]+)\s*;/m.exec(s) || [])[1] || '';
    const extra = this.extra.filter(f => f.src !== src && !(f.name === own + '.java' && pkg(f.src) === pkg(src)));   // (an older copy of this same class among the other files: the one you start is used)
    if (!own) { this.error = 'No "class ... {" found: is this a whole OpMode .java file?'; return false; }
    try { this.tr = compileJava([{ name: own + '.java', src }, ...extra.map(f => ({ name: f.name, src: f.src }))]); } catch (e) { this.error = e.message; return false; }
    this.src = src; this.srcOf = new Map([[own + '.java', src], ...extra.map(f => [f.name, f.src])]);
    try { this.fn = new Function('$', '$R', '$S', '"use strict";' + this.tr.code); } catch (e) { this.error = 'The simulator could not run this program (' + e.message + '). Please report it with Q.'; this.tr = null; return false; }
    return true;
  }
  // static variables stay between two runs, like on the robot (its app keeps running), as long as the file is the same. A pose saved in AUTO is there in TeleOp.
  keepStatics() { this.kept ||= new Map(); if (this.prog) for (const c of this.prog.classes) if (c.$d && c.$s.length) this.kept.set(c.$p + '\0' + this.progSrc.get(c.$f), Object.fromEntries(c.$s.map(k => [k, c[k]]))); }
  giveStatics(c) {
    if (!this.prog || !this.prog.classes.includes(c)) return; const v = this.kept && this.kept.get(c.$p + '\0' + this.progSrc.get(c.$f)); if (!v) return; const seen = new Set(), P = this.prog.classes;
    const move = x => {   // objects of your own classes belong to the new copy of the program
      if (x === null || typeof x !== 'object' || seen.has(x) && x.$k === undefined) return x; seen.add(x); const p = x.constructor && x.constructor.$p, n = p && P.find(k => k.$p === p && this.progSrc.get(k.$f) !== undefined);
      if (x.$k !== undefined && n) { this.$.st(n); return n.$v.find(e => e.$k === x.$k) ?? x; } if (n) Object.setPrototypeOf(x, n.prototype);
      if (Array.isArray(x)) x.forEach((y, i) => { x[i] = move(y); }); else if (Array.isArray(x.a)) x.a.forEach((y, i) => { x.a[i] = move(y); }); else if (x.m instanceof Map) { const l = [...x.m.values()]; x.m.clear(); x.b = null; x.ord = null; x.mod++; for (const e of l) { e.k = move(e.k); e.v = move(e.v); x.m.set(x.key(e.k), e); } } else if (x.m && x.m.m instanceof Map) move(x.m); else if (x.cls && x.cls.$p) { const q = P.find(k => k.$p === x.cls.$p); if (q) x.cls = q; } else if (!n && 'v' in x) x.v = move(x.v); else if (n) for (const k of Object.keys(x)) x[k] = move(x[k]); return x; };
    // a final lambda (or a list or map of them) belongs to the new copy of the program: the old one would still use the old copy's variables
    const fun = x => typeof x === 'function' || !!x && (Array.isArray(x) ? x.some(fun) : Array.isArray(x.a) ? x.a.some(fun) : x.m instanceof Map ? [...x.m.values()].some(e => fun(e.v)) : x.constructor && x.constructor.$p === 'Lambda');
    for (const k of Object.keys(v)) if (!(c.$z.includes(k) && fun(v[k]))) c[k] = move(v[k]);
  }
  build() {
    const self = this, mt = this.mt; if (Error.stackTraceLimit < 60) Error.stackTraceLimit = 60;
    const volt = () => part({ getVoltage: () => Math.round(mt.busVolts() * 1000) / 1000, getDeviceName: () => 'Control Hub' }), group = cls => ({ entrySet() { const m = new HashMap(); for (const [n, t] of self.configMap()) if (typeFits(t, cls)) m.put(n, self.device(cls, n, true)); return m.entrySet(); }, iterator() { return new ArrayList([...this]).iterator(); }, get: n => self.device(cls, n, true), tryGet: n => self.device(cls, n, false), contains: n => self.device(cls, n, false) !== null, size: () => [...self.configMap()].filter(([, t]) => typeFits(t, cls)).length, *[Symbol.iterator]() { for (const [n, t] of self.configMap()) if (typeFits(t, cls)) yield self.device(cls, n, true); } });
    const hw = { get: (cls, name) => { if (name === undefined) { name = cls; cls = 'HardwareDevice'; } return self.device(cls, name, true); }, tryGet: (cls, name) => self.device(cls, name, false), dcMotor: group('DcMotor'), servo: group('Servo'), crservo: group('CRServo'),
      getAll: cls => /LynxModule/.test(clsName(cls)) ? self.lynxModules() : /VoltageSensor/.test(clsName(cls)) ? [volt()] : [...self.configMap()].filter(([, t]) => typeFits(t, clsName(cls))).map(([n]) => self.device(cls, n, true)), voltageSensor: { iterator: () => new ArrayList([volt()]).iterator(), *[Symbol.iterator]() { yield volt(); }, get: n => /\bhub\b/i.test(n) ? volt() : raise('IllegalArgumentException', `Unable to find a hardware device with the name "${n}"`), size: () => 1, contains: n => /\bhub\b/i.test(n) }, appContext: dummy('appContext'), getAllNames: c => { const h = new HashSet(); for (const [n, t] of self.configMap()) if (typeFits(t, clsName(c))) h.add(n); return h; }, getNamesOf: d => { const h = new HashSet(); if (d && d.name) h.add(d.name); return h; }, size: () => self.configNames().length, logDevices() {}, iterator() { return new ArrayList([...self.configMap()].map(([n]) => self.device('HardwareDevice', n, true))).iterator(); }, *[Symbol.iterator]() { for (const [n] of self.configMap()) yield self.device('HardwareDevice', n, true); } };
    this.g1 = new Gamepad(); this.g2 = new Gamepad(); this.g1.id = 1; this.g2.id = 2;
    this.extraMs = 0; const nowSim = () => mt.d.time + ((self.hubT || 0) + self.extraMs) / 1000;   // (code time = the physics step's start + the hub time spent in it so far)
    { let last = mt.d.time, acc = 0; simMs = () => { const t = mt.d.time; if (t < last) acc += last; last = t; return (acc + t) * 1000 + (self.hubT || 0) + self.extraMs; }; }
    // time: a loop hands over to the physics when its CPU and hardware time fill the 10 ms step (see HUB_COST_MS)
    const H = { tick(w) { self.hubT += w ? HUB_COST_MS.loopIter : HUB_COST_MS.forIter; return self.hubT >= 10; }, *gy() { while (self.hubT >= 10 && !self.killed) { if (!self.frameHw) self.busyWaits = (self.busyWaits || 0) + 1; self.hubT -= 10; yield 'frame'; } }, note(n) { if (self.unknown) self.unknown.add(n); }, now: () => Math.round(simMs()), statics: c => self.giveStatics(c) };
    // sleep(ms): the OpMode wakes up ms later on the sim clock (inside a 10 ms step when it ends there)
    const sleep = function* (ms) { const end = nowSim() + Math.max(0, ms) / 1000; for (;;) { if (self.stopFlag) return; const rem = (end - mt.d.time) * 1000; if (rem < 10 - 1e-6) { self.hubT = Math.max(0, rem); return; } self.hubT = 0; yield 'frame'; } };
    const lib = makeLib(H, ($, $R, fmt) => {
      const isF = f => typeof f === 'function' && !$.dum(f) || !!f && typeof f === 'object' && typeof f.value === 'function' && !!f.constructor.$lib && f.constructor.$lib.has('Func'), ask = f => typeof f === 'function' ? f() : f.value();
      const str = $.s, val = (f, c) => isF(f) ? () => str(ask(f)) : c && c.length === 1 && isF(c[0]) ? () => fmt(f, [ask(c[0])]) : c === undefined ? (t => () => t)(str(f)) : (t => () => t)(fmt(f, c));   // (a Func is asked again at every update)
      const T0 = self.telState = { items: [], log: [], acts: [], cap: 9, newest: false, auto: true, sep: ' | ', kv: ': ', next: false };
      const kept = x => x.keep === null ? !!x.prod : x.keep, wipe = () => { for (const p of T0.items) { const l = p.filter(kept); p.length = 0; p.push(...l); } T0.items = T0.items.filter(p => p.length); T0.next = false; };   // (a value worked out by a Func stays, like in the SDK)
      const add = x => { if (T0.next) wipe(); T0.items.push(x); return x; };
      const pr = (a, c) => isF(a) || !!c && c.length === 1 && isF(c[0]); const mk = (cap, v, parts, prod) => { const x = { cap, v, keep: null, prod: prod }; const it = { $n: 'Item', $x: x, $p: parts, addData: (a, b, ...c) => { const y = mk(a, val(b, c.length ? c : undefined), parts, pr(b, c)); parts.push(y.x); return y.it; }, setValue: (b, ...c) => { x.v = val(b, c.length ? c : undefined); x.prod = pr(b, c); return it; }, setCaption: c => { x.cap = str(c); return it; }, getCaption: () => str(x.cap), setRetained: b => { x.keep = b === null ? null : !!b; return it; }, isRetained: () => kept(x) }; return { x, it }; };
      const tel = {
        addData: (a, b, ...c) => { const parts = [], y = mk(str(a), val(b, c.length ? c : undefined), parts, pr(b, c)); parts.push(y.x); add(parts); return y.it; },
        addLine: a => { const parts = []; parts.head = a === undefined ? '' : str(a); add(parts); return { $p: parts, addData: (k, b, ...c) => { const y = mk(str(k), val(b, c.length ? c : undefined), parts, pr(b, c)); parts.push(y.x); return y.it; } }; },
        update: () => { for (const r of [...T0.acts]) typeof r === 'function' ? r() : r.run(); self.shown = T0.items.map(p => (p.head || '') + p.map(x => x.cap + T0.kv + x.v()).join(T0.sep)); self.shown.push(...(T0.newest ? [...T0.log].reverse() : T0.log)); if (T0.auto) T0.next = true; self.telNew = false; return true; },
        clear: wipe, clearAll: () => { T0.items = []; T0.acts.length = 0; T0.next = false; }, removeItem: i => { const p = i && i.$p, k = p ? p.indexOf(i.$x) : -1; if (k < 0) return false; p.splice(k, 1); if (!p.length && p.head === undefined) T0.items = T0.items.filter(x => x !== p); return true; }, removeLine: l => { const n = T0.items.length; T0.items = T0.items.filter(x => x !== (l && l.$p)); return T0.items.length < n; }, addAction: r => { T0.acts.push(r); return r; }, removeAction: r => { const k = T0.acts.indexOf(r); if (k >= 0) T0.acts.splice(k, 1); return k >= 0; },
        log: () => ({ add: (a, ...c) => { T0.log.push(c.length ? fmt(a, c) : str(a)); while (T0.log.length > T0.cap) T0.log.shift(); }, clear() { T0.log.length = 0; }, setCapacity(n) { T0.cap = n; while (T0.log.length > n) T0.log.shift(); }, getCapacity: () => T0.cap, setDisplayOrder(o) { T0.newest = String(o) === 'NEWEST_FIRST'; }, getDisplayOrder: () => T0.newest ? 'NEWEST_FIRST' : 'OLDEST_FIRST' }),
        setMsTransmissionInterval() {}, getMsTransmissionInterval: () => 250, setNumDecimalPlaces() {}, setAutoClear(b) { T0.auto = !!b; }, isAutoClear: () => T0.auto, speak() {}, setItemSeparator(x) { T0.sep = str(x); }, getItemSeparator: () => T0.sep, setCaptionValueSeparator(x) { T0.kv = str(x); }, getCaptionValueSeparator: () => T0.kv, setDisplayFormat() {} };
      this.telObj = tel; const joined = class { constructor(...t) { const real = t.find(x => typeof x === 'object' && x) || t[0]; if (typeof real === 'object') real.addTelemetry = () => {}; return real; } };
      class OpMode extends $.Obj { constructor() { super(); this.hardwareMap = null; this.telemetry = tel; this.gamepad1 = self.g1; this.gamepad2 = self.g2; } $init() {} get time() { return this.getRuntime(); } getRuntime() { return nowSim() - self.rt0; } resetRuntime() { self.rt0 = nowSim(); } requestOpModeStop() { self.stopFlag = true; if (self.tr.isLinear) self.intr = true; } terminateOpModeNow() { self.stopFlag = true; throw new EX.OpModeStopException(); } updateTelemetry(t) { t.update(); } }
      class LinearOpMode extends OpMode {
        sleep(ms) { return sleep(ms); } *waitForStart() { while (!self.started && !self.stopFlag) { self.hubT = 0; yield 'frame'; } } *idle() { if (self.hubT >= 10) yield* H.gy(); } *opModeIsActive() { if (self.hubT >= 10) yield* H.gy(); return self.started && !self.stopFlag; } *opModeInInit() { if (self.hubT >= 10) yield* H.gy(); return !self.started && !self.stopFlag; }
        isStopRequested() { return !!self.stopFlag; } isStarted() { return !!self.started || !!self.intr; } }
      OpMode.blackboard = self.blackboard ||= new HashMap(); const R = { OpMode, LinearOpMode, ElapsedTime, Gamepad, MultipleTelemetry: joined, JoinedTelemetry: joined, MotorConfigurationType: MotorType, FtcDashboard: { getInstance() { H.note('FtcDashboard'); return { getTelemetry: () => dummy('FtcDashboard.telemetry') }; } } }; Object.assign(R.Gamepad, { LED_DURATION_CONTINUOUS: -1, RUMBLE_DURATION_CONTINUOUS: -1, ID_UNASSOCIATED: -1, ID_SYNTHETIC: -2, RumbleEffect: { Builder: class { constructor() { this.ms = 0; } addStep(a, b, ms) { this.ms += Math.max(0, ms); return this; } build() { return this; } } }, LedEffect: { Builder: class { addStep() { return this; } setRepeating() { return this; } build() { return this; } } } }); for (const [path, names, st] of sdkEnums()) { const p = path.split('.'); let o = R; for (const k of p.slice(0, -1)) o = o[k] ||= {}; o[p.at(-1)] = Object.assign(o[p.at(-1)] || {}, enumOf(...names)); void st; }
      const T = { interrupt() { self.intr = true; }, isInterrupted: () => !!self.intr, getName: () => 'OpMode', getId: () => 1 }; R.Thread = { *sleep(ms, ns) { if (!self.intr) yield* sleep(ms + (ns || 0) / 1e6); if (self.intr) { self.intr = false; throw new EX.InterruptedException(); } }, yield() {}, currentThread: () => T, interrupted: () => { const v = !!self.intr; self.intr = false; return v; } };
      const lines = (put) => ({ println: x => put(x === undefined ? '' : str(x), true), printlnC: x => put(Array.isArray(x) ? String.fromCharCode(...x) : String.fromCharCode(x), true), print: x => put(str(x)), printC: x => put(String.fromCharCode(x)), printf(f, a, b) { put(typeof f === 'string' ? fmt(f, a) : fmt(a, b)); return this; }, format(f, a) { put(fmt(f, a)); return this; }, flush() {}, close() {}, checkError: () => false });
      const out = lines(() => {}); R.System = { currentTimeMillis: () => Math.round(simMs()), nanoTime: () => Math.round(simMs() * 1e6), out, err: out, identityHashCode: o => $.Obj$.hashCode(o), lineSeparator: () => '\n', gc() {}, getProperty: () => null, exit(n) { raise('RuntimeException', `System.exit(${n}) closes the whole Robot Controller app on the robot: use requestOpModeStop() or return`); },
        arraycopy(a, i, b, j, n) { if (!a || !b) raise('NullPointerException', 'arraycopy: an array is null'); if (i < 0 || j < 0 || n < 0 || i + n > a.length || j + n > b.length) raise('ArrayIndexOutOfBoundsException', `arraycopy: last index ${i + n > a.length ? i + n : j + n} out of bounds for length ${i + n > a.length ? a.length : b.length}`); const t = a.slice(i, i + n); for (let k = 0; k < n; k++) b[j + k] = t[k]; } };
      R.Range = { clip: (v, a, b) => v < a ? a : v > b ? b : v, scale: (n, a, b, c, d) => c + (n - a) * (d - c) / (b - a), throwIfRangeIsInvalid: (v, a, b) => { if (v < a || v > b) raise('IllegalArgumentException', `number ${v} is not between ${a} and ${b}`); } };
      R.PIDCoefficients = class PIDCoefficients { constructor(p = 0, i = 0, d = 0) { this.p = p; this.i = i; this.d = d; } toString() { return `PIDCoefficients(p=${this.p.toFixed(6)} i=${this.i.toFixed(6)} d=${this.d.toFixed(6)})`; } };
      R.PIDFCoefficients = class PIDFCoefficients { constructor(p = 0, i = 0, d = 0, f = 0, a = 'PIDF') { if (p && typeof p === 'object') Object.assign(this, { p: p.p, i: p.i, d: p.d, f: p.f ?? 0, algorithm: p.algorithm ?? 'LegacyPID' }); else Object.assign(this, { p, i, d, f, algorithm: a }); } toString() { return `PIDFCoefficients(p=${this.p.toFixed(6)} i=${this.i.toFixed(6)} d=${this.d.toFixed(6)} f=${this.f.toFixed(6)} alg=${this.algorithm})`; } };
      // units
      const DEG = Math.PI / 180, MM = { MM: 1, CM: 10, METER: 1000, INCH: 25.4 }, mmOf = u => MM[u] ?? 1, rad = u => u === 'RADIANS', nD = a => { let x = a; while (x >= 180) x -= 360; while (x < -180) x += 360; return x; }, nR = a => { let x = a; while (x >= Math.PI) x -= 2 * Math.PI; while (x < -Math.PI) x += 2 * Math.PI; return x; };
      const ang = (d, r) => ({ fromDegrees: (u, a) => rad(u) ? r(a * DEG) : d(a), fromRadians: (u, a) => rad(u) ? r(a) : d(a / DEG), toDegrees: (u, a) => rad(u) ? d(a / DEG) : d(a), toRadians: (u, a) => rad(u) ? r(a) : r(a * DEG), fromUnit: (u, o, a) => u === o ? (rad(u) ? r(a) : d(a)) : rad(u) ? r(a * DEG) : d(a / DEG), getUnnormalized: u => u, getNormalized: u => u, normalize: (u, a) => rad(u) ? nR(a) : nD(a) }), sec = { NANOSECONDS: 1e-9, MICROSECONDS: 1e-6, MILLISECONDS: 1e-3, SECONDS: 1, MINUTES: 60, HOURS: 3600, DAYS: 86400 }, tc = (n, a, b) => { const k = Math.round(sec[a] / sec[b]); return k >= 1 ? n * k : Math.trunc(n / Math.round(sec[b] / sec[a])); };
      Object.assign(R.AngleUnit, { normalizeDegrees: nD, normalizeRadians: nR }); Object.assign(R.DistanceUnit, { infinity: Number.MAX_VALUE, mmPerInch: 25.4, mPerInch: 0.0254 });
      R.$E = { AngleUnit: ang(nD, nR), UnnormalizedAngleUnit: ang(x => x, x => x), Direction: { inverted: d => d === 'FORWARD' ? 'REVERSE' : 'FORWARD' }, DistanceUnit: { toMm: (u, v) => v * mmOf(u), toCm: (u, v) => v * mmOf(u) / 10, toMeters: (u, v) => v * mmOf(u) / 1000, toInches: (u, v) => v * mmOf(u) / 25.4, fromMm: (u, v) => v / mmOf(u), fromCm: (u, v) => v * 10 / mmOf(u), fromMeters: (u, v) => v * 1000 / mmOf(u), fromInches: (u, v) => v * 25.4 / mmOf(u), fromUnit: (u, o, v) => v * mmOf(o) / mmOf(u) },
        VoltageUnit: { convert: (u, v, o) => u === o ? v : u === 'VOLTS' ? v / 1000 : v * 1000, toVolts: (u, v) => u === 'VOLTS' ? v : v / 1000, toMilliVolts: (u, v) => u === 'VOLTS' ? v * 1000 : v }, CurrentUnit: { convert: (u, v, o) => u === o ? v : u === 'AMPS' ? v / 1000 : v * 1000, toAmps: (u, v) => u === 'AMPS' ? v : v / 1000, toMilliAmps: (u, v) => u === 'AMPS' ? v * 1000 : v }, TimeUnit: { sleep: (u, n) => R.Thread.sleep(tc(n, u, 'NANOSECONDS') / 1e6), toNanos: (u, n) => tc(n, u, 'NANOSECONDS'), toMicros: (u, n) => tc(n, u, 'MICROSECONDS'), toMillis: (u, n) => tc(n, u, 'MILLISECONDS'), toSeconds: (u, n) => tc(n, u, 'SECONDS'), toMinutes: (u, n) => tc(n, u, 'MINUTES'), convert: (u, n, o) => tc(n, o, u) } };
      // FTC navigation classes. Pose2D is also what the simulated goBILDA Pinpoint hands back.
      R.Pose2D = class Pose2D { constructor(du, x, y, au, h) { this.__unit = String(du); this.__aunit = String(au); this.x = x; this.y = y; this.h = h; } getX(u) { return this.x * mmOf(this.__unit) / mmOf(u ?? this.__unit); } getY(u) { return this.y * mmOf(this.__unit) / mmOf(u ?? this.__unit); } getHeading(u) { if (u === undefined) return this.h; return R.$E.AngleUnit.fromUnit(u, this.__aunit, this.h); } toString() { return `(Pose2D) x=${str($.D(this.x))}, y=${str($.D(this.y))} ${SHORT[this.__unit] || this.__unit}, heading=${str($.D(this.h))} ${this.__aunit}`; } };
      R.Position = class Position { constructor(u = 'MM', x = 0, y = 0, z = 0, t = 0) { Object.assign(this, { unit: u, x, y, z, acquisitionTime: t }); } toUnit(u) { const k = mmOf(this.unit) / mmOf(u); return new R.Position(u, this.x * k, this.y * k, this.z * k, this.acquisitionTime); } toString() { return `(${this.x.toFixed(3)} ${this.y.toFixed(3)} ${this.z.toFixed(3)})${SHORT[this.unit] || this.unit}`; } }; R.YawPitchRollAngles = class { constructor(u, y, p, r, t) { Object.assign(this, { u, y, p, r, t }); } $c(v, u) { return u === undefined ? v : R.$E.AngleUnit.fromUnit(u, this.u, v); } getYaw(u) { return this.$c(this.y, u); } getPitch(u) { return this.$c(this.p, u); } getRoll(u) { return this.$c(this.r, u); } getAcquisitionTime() { return this.t; } toString() { return `{yaw=${this.$c(this.y, 'DEGREES').toFixed(3)}, pitch=${this.$c(this.p, 'DEGREES').toFixed(3)}, roll=${this.$c(this.r, 'DEGREES').toFixed(3)}}`; } }; R.Pose3D = class { constructor(p, a) { this.p = p; this.o = a; } getPosition() { return this.p; } getOrientation() { return this.o; } toString() { return `position=${this.p}, orientation=${this.o}`; } };
      R.Orientation = class Orientation { constructor(r = 'EXTRINSIC', o = 'XYZ', u = 'RADIANS', a = 0, b = 0, c = 0, t = 0) { const f = Math.fround; Object.assign(this, { axesReference: r, axesOrder: o, angleUnit: u, firstAngle: f(a), secondAngle: f(b), thirdAngle: f(c), acquisitionTime: t }); }
        toAngleUnit(v) { const q = rad(v) === rad(this.angleUnit) ? 1 : rad(v) ? DEG : 1 / DEG; return new R.Orientation(this.axesReference, this.axesOrder, v, this.firstAngle * q, this.secondAngle * q, this.thirdAngle * q, this.acquisitionTime); }
        toString() { const d = this.toAngleUnit('DEGREES'); return `{${d.axesReference} ${d.axesOrder} ${[d.firstAngle, d.secondAngle, d.thirdAngle].map(x => x.toFixed(0)).join(' ')}}`; } };
      R.NormalizedRGBA = class NormalizedRGBA { constructor() { this.red = this.green = this.blue = this.alpha = 0; } toColor() { const c = v => Math.max(0, Math.min(255, Math.trunc(v * 256))); return (c(this.alpha) << 24) | (c(this.red) << 16) | (c(this.green) << 8) | c(this.blue); } };
      R.Quaternion = class Quaternion { constructor(w = 1, x = 0, y = 0, z = 0, t = 0) { Object.assign(this, { w, x, y, z, acquisitionTime: t }); } static identityQuaternion() { return new R.Quaternion(); } toString() { return `{w=${this.w.toFixed(3)}, x=${this.x.toFixed(3)}, y=${this.y.toFixed(3)}, z=${this.z.toFixed(3)}}`; } };
      R.RevHubOrientationOnRobot = Object.assign(class RevHubOrientationOnRobot { static xyzOrientation(x, y, z) { return new R.Orientation('INTRINSIC', 'XYZ', 'DEGREES', x, y, z, 0); } static zyxOrientation(z, y, x) { return new R.Orientation('INTRINSIC', 'ZYX', 'DEGREES', z, y, x, 0); } constructor(logo, usb) { if (usb === undefined) { this.rotation = logo; return; } this.logo = logo; this.usb = usb; const ax = { UP: 'z', DOWN: 'z', LEFT: 'y', RIGHT: 'y', FORWARD: 'x', BACKWARD: 'x' }; if (ax[logo] === ax[usb]) raise('IllegalArgumentException', `the hub cannot have its logo ${logo} and its USB port ${usb}: they point along the same line`); } }, R.RevHubOrientationOnRobot); R.IMU = { Parameters: class Parameters { constructor(o) { this.imuOrientationOnRobot = o; } } }; R.PwmControl = { PwmRange: class { constructor(a, b, c = 20000) { this.usPulseLower = a; this.usPulseUpper = b; this.usFrame = c; } } }; Object.assign(R.PwmControl.PwmRange, { usFrameDefault: 20000, usPulseUpperDefault: 2400, usPulseLowerDefault: 600, defaultRange: new R.PwmControl.PwmRange(600, 2400) }); R.DistanceSensor = { distanceOutOfRange: Number.MAX_VALUE };
      const hsv = (r, g, b) => { r /= 255; g /= 255; b /= 255; const M = Math.max(r, g, b), m = Math.min(r, g, b), d = M - m; return [d === 0 ? 0 : M === r ? 60 * (((g - b) / d + 6) % 6) : M === g ? 60 * ((b - r) / d + 2) : 60 * ((r - g) / d + 4), M === 0 ? 0 : d / M, M].map(Math.fround); }, argb = (a, r, g, b) => (a << 24) | ((r & 255) << 16) | ((g & 255) << 8) | (b & 255);
      R.Color = { rgb: (r, g, b) => argb(255, r, g, b), argb, alpha: c => c >>> 24, red: c => c >> 16 & 255, green: c => c >> 8 & 255, blue: c => c & 255, RGBToHSV: (r, g, b, o) => { hsv(r, g, b).forEach((x, i) => { o[i] = x; }); }, colorToHSV: (c, o) => { hsv(c >> 16 & 255, c >> 8 & 255, c & 255).forEach((x, i) => { o[i] = x; }); }, HSVToColor: (al, o) => { const [h, s, v] = o || al; if (!o) al = 255; const f = n => { const k = (n + h / 60) % 6; return Math.round(255 * (v - v * s * Math.max(0, Math.min(k, 4 - k, 1)))); }; return argb(al, f(5), f(3), f(1)); }, BLACK: argb(255, 0, 0, 0), WHITE: -1, RED: argb(255, 255, 0, 0), GREEN: argb(255, 0, 255, 0), BLUE: argb(255, 0, 0, 255), YELLOW: argb(255, 255, 255, 0), CYAN: argb(255, 0, 255, 255), MAGENTA: argb(255, 255, 0, 255), GRAY: argb(255, 136, 136, 136) };
      // java.io for loggers: files are kept in memory; the last one can be downloaded from the sim
      const file = f => f instanceof R.File ? f : f && f.f ? f.f : new R.File(String(f)); R.File = class { constructor(a, b) { this.p = b !== undefined ? (a && a.p ? a.p : String(a)) + '/' + b : String(a); } mkdirs() { return true; } mkdir() { return true; } exists() { return self.files.has(this.getName()); } delete() { return self.files.delete(this.getName()); } createNewFile() { return true; } isDirectory() { return !/\.\w+$/.test(this.p); } getPath() { return this.p; } getName() { return this.p.split('/').pop(); } getAbsolutePath() { return this.p; } toString() { return this.p; } }; R.File.separator = '/';
      class Writer { constructor(f, app) { if (f && f.text !== undefined) { this.to = f; return; } this.f = f === undefined ? null : file(f); this.text = ''; if (this.f) { const n = this.f.getName(), l = app === true && self.files.get(n) || []; self.files.set(n, l); self.lastFile = n; this.l = l; } } put(s, nl) { const w = this.root(); w.text += s + (nl ? '\n' : ''); if (w.l) { const p = (s + (nl ? '\n' : '')).split('\n'); if (w.open === undefined) { w.l.push(''); w.open = 1; } p.forEach((x, i) => { if (i) w.l.push(''); w.l[w.l.length - 1] += x; }); } } root() { return this.to ? this.to.root() : this; } write(s) { this.put(str(s)); } append(s) { this.put(str(s)); return this; } newLine() { this.put('', true); } flush() {} close() { const w = this.root(); if (w.l && w.l.at(-1) === '') { w.l.pop(); w.open = undefined; } } toString() { return this.root().text; } }
      Object.assign(R, { Writer, FileWriter: class extends Writer {}, BufferedWriter: class extends Writer {}, StringWriter: class extends Writer {}, PrintWriter: class extends Writer { constructor(f) { super(f); const p = lines((s, nl) => this.put(s, nl)); for (const k of ['println', 'printlnC', 'print', 'printC', 'printf', 'format', 'checkError']) this[k] = p[k]; } } });
      R.$is = (v, c) => v instanceof Motor ? /^(DcMotor|HardwareDevice)/.test(c) : v instanceof Servo ? (c === 'HardwareDevice' || (v.cr ? /^(CRServo|DcMotorSimple)/.test(c) : /^(Servo|PwmControl)/.test(c))) : typeof R[c] === 'function' ? v instanceof R[c] : !/^(DcMotor|Servo|CRServo|SwitchableLight$|Light$)/.test(c);
      return R;
    });
    this.$ = lib.$; this.$R = lib.$R; this.hw = hw; this.keepStatics(); this.progSrc = this.srcOf; this.prog = null; this.prog = this.fn(lib.$, lib.$R, lib.$S); this.devices.clear();
  }
  // a new object of the OpMode's class (its variables get their values here, hardwareMap comes after), and its methods
  make() {
    const o = this.prog.make(); this.$.drain(o[this.prog.ctor]()); o.hardwareMap = this.hw; const f = n => typeof o[n + '$0'] === 'function' ? () => o[n + '$0']() : null;
    return { runOpMode: f('runOpMode'), init: f('init'), init_loop: f('init_loop'), start: f('start'), loop: f('loop'), stop: f('stop') };
  }
  // the active robot configuration (Driver Hub "Configure Robot"): name -> type. See robotconfig.js.
  configMap() { return new Map((CONFIGS[this.configName] || CONFIGS[DEFAULT_CONFIG]).devices); }
  configNames() { return [...this.configMap()].map(([n, t]) => n + ' (' + t + ')'); }
  // hardwareMap.get(Class, name): like the SDK, an unknown name or a wrong type throws (tryGet returns null). With guessNames on (opt-in,
  // NOT like the real robot) any name is accepted and matched by its words (classify), and each guess is listed on the HUD.
  device(cls, name, strict = true) {
    cls = clsName(cls).replace(/^.*\./, ''); name = String(name).trim();
    const type = this.configMap().get(name);
    if (!this.guessNames && (type === undefined || !typeFits(type, cls))) {
      if (!strict) return null;
      const e = new EX.IllegalArgumentException('Unable to find a hardware device with name "' + name + '" and type ' + cls + (type ? ' (in the active configuration "' + name + '" is a ' + type + ')' : ' (not in the active configuration "' + this.configName + '")'));
      throw e;
    }
    if (this.devices.has(name)) return this.devices.get(name);
    const k = type || (/CRServo/.test(cls) ? 'crservo' : /Servo/.test(cls) ? 'servo' : /DcMotor/.test(cls) ? 'motor' : /Pinpoint/.test(cls) ? 'pinpoint' : /Limelight/.test(cls) ? 'limelight' : /^IMU$|BHI|BNO/.test(cls) ? 'imu' : /Color|Distance/.test(cls) ? 'color' : null);
    let d;
    if (k === 'servo') d = new Servo(name, false);
    else if (k === 'crservo') d = new Servo(name, true);
    else if (k === 'motor') { d = new Motor(name, 'motor'); }
    else if (k === 'pinpoint') d = this.makePinpoint(name);
    else if (k === 'limelight') d = this.ll ? this.makeLimelight(name) : dummy(name);
    else if (k === 'imu') d = this.makeImu();
    else if (k === 'color') d = this.makeColor(name);
    else d = dummy(name);
    if (k && k !== 'pinpoint' && k !== 'limelight') part(d);
    if (k !== undefined) { const same = [...this.configMap()].filter(([, t]) => k === 'motor' ? t === 'motor' : /servo/.test(t)).map(([n]) => n); d.port = Math.max(0, same.indexOf(name)) % (k === 'motor' ? 4 : 6); }   // (ports in the order of the configuration: an assumption)
    d.what = this.configName === 'v15' && name === 'feed_servo_1' ? 'angle' : this.configName === 'newwiring' && name === 'feed_servo_1' ? 'feeder' : classify(name);   // (V15: feed_servo_1 is the launch-angle flap, not a feed servo; NewWiring: a handoff servo)
    if (d instanceof Motor) d.tpr = TICKS[d.what] || (/^[FB][LR]$/.test(d.what || '') ? this.mt.P.drive_encoder_ticks_per_rev : 28); if (d instanceof Motor && this.mt.d.qvel) this.syncDrive(d);
    this.devices.set(name, d);
    if (!type) (this.guessed ||= []).push(name + ' -> ' + (d.what ? WHAT_TEXT[d.what] || d.what : 'nothing') + ' (guessed)');
    return d;
  }
  // Limelight3A.java sends these as web requests and waits for the answer; getLatestResult() only reads what a second thread fetched, so it costs nothing
  makeLimelight(name) { const d = this.ll.device(name, this.$R), web = new Set(['updateRobotOrientation', 'pipelineSwitch', 'getStatus', 'reloadPipeline', 'updatePythonInputs', 'captureSnapshot']); return new Proxy(d, { get: (t, k) => { const f = t[k]; return web.has(k) ? (...a) => { hub('llWeb'); return f(...a); } : f; } }); }
  makePinpoint(name) {   // see R5 / pinpoint.js: the Java device has its own PinpointSim
    const d = (this.mt.javaPinpoint ||= new PinpointSim(this.mt, 9001, { java: true })).javaDevice(name, this.$R.Pose2D);   // (its own instance: configuring it never changes the assist's Pinpoint)
    if (d && typeof d.update === 'function') { const u = d.update.bind(d); d.update = (...a) => { hub('pinpointUpdate'); return u(...a); }; }
    return d;
  }
  hubCost(k) { this.hubT += HUB_COST_MS[k] || 0; this.frameHw = true; }
  // motor reads: bulk caching OFF = one hub transaction per read; AUTO = one bulk read, then cached until the same value is read again;
  // MANUAL = cached (stale!) until clearBulkCache(). Each hub has its own setting and its own bulk read.
  // The ports are not known here (they are set on the Driver Hub): the first 4 motors of the configuration count as ports 0 to 3 of the Control Hub, the next 4 as those of the Expansion Hub.
  hubRead(m, field) {
    const h = this.hubs[this.motorNames().indexOf(m.name) > 3 ? 1 : 0];
    if (h.mode === 'OFF') { this.hubCost('motorRead'); return m[field]; }
    const key = m.name + '.' + field;
    if (h.mode === 'AUTO') { if (!h.bulk || h.bulk.read.has(key)) this.bulkRead(h); h.bulk.read.add(key); }
    else if (!h.bulk) this.bulkRead(h);
    const v = h.bulk.vals.get(m); return v ? v[field] * (m.dir === v.dir ? 1 : -1) : m[field];   // (the hub keeps raw counts: the direction is put on when you read)
  }
  motorNames() { return [...this.configMap()].filter(([, t]) => t === 'motor').map(([n]) => n); }
  bulkByPort(h) {   // what getBulkData() hands back: it does not change afterwards
    const l = this.motorNames().slice(h * 4, h * 4 + 4).map(n => this.device('DcMotorEx', n, true)).map(d => ({ pos: Math.trunc(d.pos) * (d.dir === 'REVERSE' ? -1 : 1) || 0, vel: (d.tps || 0) * (d.dir === 'REVERSE' ? -1 : 1) || 0, busy: /RUN_TO_POSITION/.test(d.mode) && Math.abs(d.target - Math.trunc(d.pos)) > (d.tol ?? 5), over: d.isOverCurrent() }));
    const at = (i, k, no) => { if (!(i >= 0 && i <= 3)) raise('IllegalArgumentException', `motor port ${i}: a hub has ports 0 to 3`); return l[i] ? l[i][k] : no; };
    return { getMotorCurrentPosition: i => at(i, 'pos', 0), getMotorVelocity: i => at(i, 'vel', 0), isMotorBusy: i => at(i, 'busy', false), isMotorOverCurrent: i => at(i, 'over', false), getDigitalChannelState: () => false, getAnalogInputVoltage: () => 0, isFake: () => false };
  }
  bulkRead(h) { this.hubCost('bulkRead'); const vals = new Map(); for (const d of this.devices.values()) if (d instanceof Motor) vals.set(d, { pos: d.pos, tps: d.tps, dir: d.dir }); h.bulk = { read: new Set(), vals }; }
  lynxModules() {
    const self = this, volts = (v, u) => String(u) === 'MILLIVOLTS' ? Math.round(v * 1000) : Math.round(v * 1000) / 1000, mk = (n, addr, k, h = self.hubs[k]) => part({ setBulkCachingMode(m) { h.mode = String(m); h.bulk = null; }, getBulkCachingMode: () => h.mode, clearBulkCache() { h.bulk = null; },
      getSerialNumber: () => n, getDeviceName: () => n, getModuleAddress: () => addr, isParent: () => addr === 173, getInputVoltage: u => volts(self.mt.busVolts(), u), getCurrent: u => (n === 'Control Hub' && self.mt.amps ? Object.values(self.mt.amps).reduce((a, x) => a + (Number.isFinite(+x) ? Math.abs(x) : 0), 0) : 0) * (String(u) === 'MILLIAMPS' ? 1000 : 1), getAuxiliaryVoltage: u => String(u) === 'MILLIVOLTS' ? 5000 : 5, getTemperature: u => ({ CELSIUS: 30, FARENHEIT: 86, KELVIN: 303.15 })[String(u)] ?? 30, getGpioBusCurrent: () => 0, getI2cBusCurrent: () => 0, getFirmwareVersionString: () => 'HW: 20, Maj: 1, Min: 8, Eng: 2', getBulkData() { self.bulkRead(h); return self.bulkByPort(k); }, setConstant() {}, getConnectionInfo: () => n + ' (sim)' });
    return this.lynx ||= new ArrayList([mk('Control Hub', 173, 0), mk('Expansion Hub 2', 2, 1)]);
  }
  // REV Color Sensor V3: 'feeder' (POLLEN waiting at the wheel) or 'ramp' (next POLLEN). Picked by its config name (feed/shoot/launch/top = feeder,
  // ramp/intake/bottom = ramp), otherwise the first one in the robot configuration is the feeder one and the second the ramp one. See colorsens.js for positions and ESTIMATES.
  makeColor(name) {
    const mt = this.mt; this.cs ||= new ColorSensors(mt);
    const order = [...this.configMap()].filter(([, t]) => t === 'color').map(([n]) => n); let gain = 1;   // (color_sensor_1 is always the feeder one, whatever the order your code asks in)
    const slot = /feed|shoot|launch|top/i.test(name) ? 'feeder' : /ramp|intake|bottom/i.test(name) ? 'ramp' : order.indexOf(name) > 0 ? 'ramp' : 'feeder';
    const cs = this.cs, NC = this.$R.NormalizedRGBA.prototype, R = () => { hub('colorRead'); return cs.read(slot); }, unit = u => ({ MM: 10, CM: 1, METER: 0.01, INCH: 1 / 2.54 })[String(u)] ?? 1;
    // the SDK's own sums (BroadcomColorSensorImpl): colours over 65535 times the gain; alpha is a brightness that does not use the gain
    const colors = { red: 0, green: 0, blue: 0, alpha: 0, __proto__: NC }, norm = () => { const r = R(), n = v => Math.fround(Math.max(0, Math.min(1, v * gain / 65535))), avg = (r.red + r.green + r.blue) / 3; return Object.assign(colors, { red: n(r.red), green: n(r.green), blue: n(r.blue), alpha: Math.fround(1 - 65535 / (avg * avg + 65535)) }); };
    const d = { name, slot, red: () => R().red, green: () => R().green, blue: () => R().blue, alpha: () => R().alpha,
      argb: () => norm().toColor(),
      getDistance: (u) => R().cm * unit(u), getNormalizedColors: norm,
      getLightDetected: () => Math.min(1, R().prox / 2047), getRawLightDetected: () => R().prox, getRawLightDetectedMax: () => 2047, setGain: (g) => { gain = Math.fround(g); }, getGain: () => gain,
      enableLed() {}, getI2cAddress: () => 0x52, setI2cAddress() {}, getDeviceName: () => 'Rev Color Sensor v3', getConnectionInfo: () => 'I2C (sim)', getVersion: () => 3, resetDeviceConfigurationForOpMode() {}, close() {} };
    return d;
  }
  makeImu() {   // the Control Hub IMU: its own gyro (small drift and noise, see pinpoint.js HubImuSim), not the true heading
    const self = this, imu = () => (self.mt.hubImu ||= new HubImuSim(self.mt)); let off = 0;
    const yaw = () => { hub('imuRead'); const a = imu().yaw() - off; return ((a + 180) % 360 + 360) % 360 - 180; },  /* a real IMU yaw wraps to -180..180 */ rad = u => String(u) === 'RADIANS';
    return { initialize() { return true; }, resetYaw() { off = imu().yaw(); },
      getRobotYawPitchRollAngles: () => { const y = yaw(); return new self.$R.YawPitchRollAngles('DEGREES', y, 0, 0, 0); },   // (one reading: it does not change afterwards)
      getRobotOrientationAsQuaternion: () => { const h = yaw() * Math.PI / 360; return new self.$R.Quaternion(Math.cos(h), 0, 0, Math.sin(h), 0); },
      getRobotOrientation: (ref, order, u) => { const y = yaw() * (rad(u) ? Math.PI / 180 : 1), k = String(order).indexOf('Z'); return new self.$R.Orientation(ref, order, u, k === 0 ? y : 0, k === 1 ? y : 0, k === 2 ? y : 0, 0); },
      getRobotAngularVelocity: u => { const w = imu().rate(); return { zRotationRate: rad(u) ? w * Math.PI / 180 : w, xRotationRate: 0, yRotationRate: 0, unit: u, angleUnit: u, acquisitionTime: 0, toAngleUnit(v) { const k = rad(v) === rad(u) ? 1 : rad(v) ? Math.PI / 180 : 180 / Math.PI; return { ...this, zRotationRate: this.zRotationRate * k, unit: v, angleUnit: v }; } }; } };
  }
  start() {
    if (!this.tr) return false;
    this.turretDeg = undefined; this.lastApply = undefined; this.hasGate = undefined; this.error = null; this.stopFlag = false; this.intr = false; this.gen = null; this.killed = false; this.done = false; this.guard = 0; this.t0 = this.rt0 = this.mt.d.time; this.shown = []; this.tel = [];
    this.started = false; this.backwards = false; this.noFeed = false; this.busyWaits = 0; this.unknown = new Set(); this.guessed = []; this.hubT = 0; this.hubs = [{ mode: 'OFF', bulk: null }, { mode: 'OFF', bulk: null }]; this.lynx = null; this.cur = null; this.calls = { init: 0, init_loop: 0, start: 0, loop: 0, stop: 0 };   // INIT until START is pressed (Enter, gamepad START, the button, or autoStartAfter seconds)
    HUB = this;
    this.build();
    try { this.ops = this.make(); } catch (e) { this.error = 'Your code stopped while its variables were being created: ' + this.textOf(e); return false; }
    this.mt.codeMode = true; this.running = true; this.state = 'INIT'; this.last = null; this.initT = this.mt.d.time;
    { const mt = this.mt; this.turretDeg = undefined; mt.prespin = false; mt.sol = null; mt.pre = null; mt.setTurret(mt.turretDeg()); mt.setShooterRpm(0); mt.setGate && mt.setGate('closed'); mt.feederPower = mt.transferPower = mt.intakePower = 0; mt.setDrive(0, 0, 0); if (this.onCodeStart) this.onCodeStart(); }   // nothing left over from the built-in driver assist: only your code moves the robot
    try {
      if (this.tr.isLinear) { this.gen = this.ops.runOpMode(); }
      else { this.needInit = true; this.startPending = false; }   // iterative: init() runs on the first tick, then init_loop() every tick until START
    } catch (e) { this.fail(e); return false; }
    return true;
  }
  // after STOP: opModeIsActive() is false, and the program runs on to its end (code after the loop, finally, stop()). The physics stands still here. The robot
  // gives it 0.9 s (msStuckDetectStop in OpMode.java), then restarts its app.
  drain(g) { this.stopFlag = true; let r; for (let n = 0; n < 90; n++) { r = g.next(); if (r.done) return; this.extraMs += 10; } this.error = 'Your code did not end within 0.9 s after STOP: on the robot the app restarts now. A loop there never checks opModeIsActive().'; }
  // the driver presses START (Driver Station): INIT ends, the OpMode's clock starts; an iterative OpMode's start() runs next, before the first loop()
  pressStart() {
    if (!this.running || this.started) return false;
    this.startLock = new Set([this.g1, this.g2]);   // the press that means START is not also a press of gamepad.start
    this.started = true; this.state = 'RUNNING'; this.t0 = this.rt0 = this.mt.d.time; this.startPending = true;
    if (this.onStart) this.onStart();
    return true;
  }
  fail(e) { if (e instanceof EX.OpModeStopException || (e instanceof EX.InterruptedException && this.tr.isLinear)) { this.stop(false); return; } this.error = 'Your code stopped: ' + this.textOf(e); this.stop(false); }
  textOf(e) { const l = this.lineOf(e); e = toJava(e); const n = e && (e.constructor && e.constructor.$n || e.name), m = e && (e.getMessage ? e.getMessage() : e.message); return (n && n !== 'Error' ? n + (m ? ': ' : '') : '') + (m || (n ? '' : e)) + l; }
  // the Java line an error comes from: the first line of the program in the JavaScript stack
  lineOf(e) { const m = /<anonymous>:(\d+):\d+|> Function:(\d+):\d+/.exec(e && e.stack || ''), at = m && this.tr && this.tr.map[(m[1] || m[2]) - 3]; return at ? ` (${at[0] === this.tr.main ? '' : at[0] + ' '}line ${at[1]})` : ''; }
  stop(keepErr = true) {
    HUB = this;
    if (this.running && this.ops && !this.stopping && (this.tr.isLinear ? this.gen : this.ops.stop)) { this.stopping = true; try { if (this.tr.isLinear) { this.intr = true; this.drain(this.gen); } else { this.calls.stop++; this.drain(this.ops.stop()); } } catch (e) { if (!(e instanceof EX.OpModeStopException || e instanceof EX.InterruptedException) && !this.error) this.error = 'Your code stopped: ' + this.textOf(e); } this.stopping = false; }
    if (this.running) this.state = 'STOPPED';
    this.running = false; this.stopFlag = true; this.killed = true; this.cur = null; const mt = this.mt;
    if (mt && mt.codeMode) { mt.codeMode = false; for (const w of [...mt.wheels, mt.intake, mt.transfer]) if (w) w.zeroPower = 'BRAKE'; mt.setDrive(0, 0, 0); mt.setShooterRpm(0); mt.shooterOpen = null; mt.intakePower = mt.transferPower = mt.feederPower = 0; }
  }
  fillPad(pad, p, keys) {
    const g = {}, k = c => (keys && keys.has(c)) ? 1 : 0;
    if (p) {
      const ax = i => p.axes[i] || 0, bt = i => p.buttons[i] ? Math.max(p.buttons[i].value || 0, p.buttons[i].pressed ? 1 : 0) : 0, tr = i => { const b = p.buttons[i]; return b ? b.value ?? (b.pressed ? 1 : 0) : 0; };   // (a trigger gives how far it is pulled, also when the browser already calls it pressed)
      Object.assign(g, { left_stick_x: ax(0), left_stick_y: ax(1), right_stick_x: ax(2), right_stick_y: ax(3), left_trigger: tr(6), right_trigger: tr(7), a: bt(0) > .5, b: bt(1) > .5, x: bt(2) > .5, y: bt(3) > .5,
        left_bumper: bt(4) > .5, right_bumper: bt(5) > .5, back: bt(8) > .5, start: bt(9) > .5, left_stick_button: bt(10) > .5, right_stick_button: bt(11) > .5,
        dpad_up: bt(12) > .5, dpad_down: bt(13) > .5, dpad_left: bt(14) > .5, dpad_right: bt(15) > .5 });
    }
    const half = k('ShiftLeft') || k('ShiftRight') ? .5 : 1;
    const kx = k('KeyD') - k('KeyA') + k('ArrowRight') - k('ArrowLeft'), ky = k('KeyS') - k('KeyW') + k('ArrowDown') - k('ArrowUp'), rx = k('KeyE') - k('KeyQ');
    if (!p || (!g.left_stick_x && !g.left_stick_y && !g.right_stick_x)) { g.left_stick_x = kx * half; g.left_stick_y = ky * half; g.right_stick_x = rx; }
    if (!p) Object.assign(g, { right_trigger: k('Space'), left_trigger: k('KeyI'), a: !!k('KeyJ'), y: !!k('KeyT'), left_bumper: !!k('KeyO'), x: !!k('KeyX'), b: !!k('KeyV'), right_bumper: !!k('KeyZ') });
    if (!p) Object.assign(g, { left_stick_button: false, right_stick_button: false, start: !!(this.started && (k('Enter') || k('NumpadEnter'))), back: !!k('Backspace'),   // (Enter is START while in INIT, then gamepad.start)
      dpad_up: !!(k('KeyR') || k('Numpad8')), dpad_down: !!(k('KeyF') || k('Numpad2')), dpad_left: !!(k('KeyG') || k('Numpad4')), dpad_right: !!(k('KeyH') || k('Numpad6')) });
    if (this.startLock && this.startLock.has(pad)) { if (g.start) g.start = false; else this.startLock.delete(pad); }
    pad.__set(g);
  }
  tick(now, keys, pad, pad2) {   // pad2: a second controller = gamepad2, like the Driver Station's second gamepad; pad2Mode: the keyboard/first controller drive gamepad2 instead (F6)
    if (!this.running) return;
    HUB = this;
    if (this.mt.over && this.mt.autoLimit) { this.stop(); this.mt.message = 'AUTONOMOUS over (30 s after START): the OpMode was stopped.'; return; }   // (the Driver Station stops an autonomous at the end of the 30 s)
    const none = new Set();
    if (this.pad2Mode) { this.fillPad(this.g1, null, none); this.fillPad(this.g2, pad, keys); }
    else { this.fillPad(this.g1, pad, keys); this.fillPad(this.g2, pad2 || null, none); }
    this.guard = 0; this.frameHw = false;
    try {
      if (!this.started && this.autoStartAfter != null && this.mt.d.time - this.initT >= this.autoStartAfter - 1e-9) this.pressStart();
      if (this.tr.isLinear) { const r = this.gen.next(); if (r.done) { this.running = false; this.finished = true; this.mt.message = 'Your OpMode finished (runOpMode returned).'; this.stop(); return; } }
      else { this.tickIterative(); if (this.stopFlag && !this.cur) { this.mt.message = 'Your OpMode stopped itself (requestOpModeStop).'; this.stop(); return; } }
    } catch (e) { this.fail(e); return; }
    if (!this.mt.disabled && !this.mt.over) this.apply();   // (also in INIT: the real hub moves a motor or servo as soon as the program says so)
    else {
      this.lastApply = this.mt.d.time;
      this.mt.setDrive(0, 0, 0);
      this.mt.setShooterRpm(0);
      this.mt.shooterOpen = null;
      this.mt.intakePower = this.mt.transferPower = this.mt.feederPower = 0;
    }
  }
  // iterative OpMode: init() once, init_loop() each 10 ms step until START, start() once, then loop() each step. Each call runs to its end like on
  // the robot; a call that spends more than 10 ms of hub time (or sleeps) carries on over the next steps before the next call starts.
  // There is no time limit for init(), init_loop(), start() and loop() (OpMode.java, SDK 12), only for stop().
  tickIterative() {
    if (!this.cur) {
      if (this.hubT >= 10) { this.hubT -= 10; return; }   // the last call spent more than one step of hub time: the next one waits
      let nm;
      if (this.needInit) { nm = 'init'; this.needInit = false; }
      else if (this.started && this.startPending) { nm = 'start'; this.startPending = false; }
      else nm = this.started ? 'loop' : 'init_loop';
      this.calls[nm]++;
      const f = this.ops[nm]; if (!f) return;
      this.curName = nm; this.cur = f(); this.callT = this.mt.d.time; this.hubT = 0;
    }
    const r = this.cur.next();
    if (r.done) { this.cur = null; if (this.telState.items.length || this.telState.log.length) this.telObj.update(); }   // (an OpMode's telemetry is sent after every call)
  }
  apply() {
    const mt = this.mt, V = mt.P.battery_open_circuit_V / 12; mt.setGate && 0;
    const dt = this.lastApply !== undefined ? Math.max(0, Math.min(0.1, mt.d.time - this.lastApply)) : 0; this.lastApply = mt.d.time;   // real sim time since the last call: 0 when no physics ran in between (a 144 Hz screen used to add phantom encoder ticks)   // real sim time since the last call (encoders were off when the page ran slower or faster than 60 fps)
    const speedLoop = (m, want = m.vel) => {   // setVelocity(), or setPower() in RUN_USING_ENCODER: feedforward plus the hub's P and I on the encoder speed (gains are an ESTIMATE)
      if (m.pidf) {   // the program's own gains: REV Hub units, 32767 = full power per tick/s; the I and D time step (50 ms) is an ESTIMATE
        const [p, i, dd, ff] = m.pidf, err = want - (m.curVel || 0), de = m.le === undefined || !dt ? 0 : (err - m.le) / dt; m.le = err;
        const out = (ff * want + p * err + i * ((m.iv || 0) + err * dt) / 0.05 + dd * de * 0.05) / 32767;
        if (Math.abs(out) < 1) m.iv = (m.iv || 0) + err * dt;
        return Math.max(-1, Math.min(1, out));
      }
      const f = m.freeTps, e = (want - (m.curVel || 0)) / f, u = want / f + 10 / 32767 * f * e + (m.iv || 0);   // (the hub's default P is 10; the feedforward and the I are an ESTIMATE)
      if (Math.abs(u) < 1) m.iv = (m.iv || 0) + 4 * e * dt;
      return Math.max(-1, Math.min(1, u));
    };
    for (const d of this.devices.values()) if (d instanceof Motor) { this.syncDrive(d); if (d.vel === null && !(/RUN_USING_ENCODER|RUN_TO_POSITION/.test(d.mode) && d.power)) { d.iv = 0; d.le = undefined; } }
    const goTo = m => {   // RUN_TO_POSITION: the distance to the target asks for a speed, up to setPower() or setVelocity(), and the speed loop drives it (kP 10 = 10 ticks/s for each tick away: an ESTIMATE)
      const away = m.target - m.pos, k = m.kpos ?? 10;
      if (!m.freeTps) return Math.abs(away) > (m.tol ?? 5) ? Math.sign(away) * Math.min(Math.abs(m.power), Math.abs(away) * 0.0005 * k) : 0;
      const top = m.vel !== null ? Math.abs(m.vel) : Math.abs(m.power) * m.share * m.freeTps; return speedLoop(m, Math.max(-top, Math.min(top, away * k)));
    };
    const pw = m => /STOP_AND_RESET/.test(m.mode) || !m.on ? 0 : m.vel !== null && m.freeTps && !/RUN_TO_POSITION/.test(m.mode) ? speedLoop(m) : /RUN_TO_POSITION/.test(m.mode) ? goTo(m) : /RUN_USING_ENCODER/.test(m.mode) && m.power && m.freeTps ? speedLoop(m, m.power * m.share * m.freeTps) : m.power;
    const sgn = (m, left) => pw(m) * (m.dir === 'REVERSE' ? -1 : 1) * (left ? -1 : 1);   // sim wheel command: +1 on all four = robot forward (the robot starts with its back on the wall)
    const wheel = {}, zero = {}; let shooter = null, intake = 0, transfer = 0, un = [], feed = [], hasFeeder = false; let servoTransfer = 0; const turn = [];
    for (const d of this.devices.values()) {
      if (!(d instanceof Motor) && !(d instanceof Servo)) continue;
      const w = d.what;
      if (d instanceof Servo) { if (w === 'turret' && d.cr) { if (d.power) turn.push(d.power * (d.dir === 'REVERSE' ? -1 : 1)); continue; } if (w === 'gate') mt.setGate(d.cr ? (d.power > 0 ? 'open' : 'closed') : (d.pos > 0.5 ? 'open' : 'closed')); else if (w === 'transfer' && d.cr) servoTransfer = d.power * (d.dir === 'REVERSE' ? -1 : 1) || servoTransfer; else if (w === 'feeder' && d.cr) { feed.push(d.power * this.mount(d)); hasFeeder = true; } else if (w === 'intake' && d.cr) intake = d.power * this.mount(d); else if (!w) un.push(d.name); continue; }
      if (w === 'FL' || w === 'FR' || w === 'BL' || w === 'BR') zero[w] = !d.on || /FLOAT/.test(d.zero) ? 'FLOAT' : 'BRAKE';   // (a disabled motor's winding is open)
      else if ((w === 'intake' || w === 'transfer') && mt[w]) mt[w].zeroPower = !d.on || /FLOAT/.test(d.zero) ? 'FLOAT' : 'BRAKE';
      if (w === 'FL' || w === 'BL') wheel[w] = sgn(d, true); else if (w === 'FR' || w === 'BR') wheel[w] = sgn(d, false);
      else if (w === 'shooter') shooter = d; else if (w === 'intake') intake = pw(d) * this.mount(d);
      else if (w === 'transfer') transfer = pw(d) * this.mount(d);   // (the team's ramp motor moves POLLEN UP with REVERSE + positive power, TeleOp V87)
      else if (!w) un.push(d.name);
    }
    if (servoTransfer) transfer = servoTransfer;   // (an idle transfer servo never switches off a running ramp motor)
    const turretPow = turn.length ? turn.reduce((a, b) => a + b, 0) / turn.length : 0;   // (two servos on one ring: the ones with power turn it together; which way the left one is mounted is not known)
    if (turretPow !== 0 || this.turretDeg !== undefined) { this.turretDeg = Math.max(-170, Math.min(170, (this.turretDeg ?? mt.turretDeg()) + turretPow * mt.P.lazy_susan_crservo_dps * dt)); mt.setTurret(this.turretDeg); }   // a CR servo has no angle sensor: its angle is its power x time (90 deg/s at full power, as your V15 code assumes)
    for (const wh of mt.wheels) { const c = wheel[wh.name]; wh.zeroPower = zero[wh.name] || 'BRAKE'; wh.command = c === undefined ? 0 : Math.max(-1, Math.min(1, c)); }
    if (shooter) {
      // setVelocity() or RUN_USING_ENCODER = the hub's own speed loop; setPower() in RUN_WITHOUT_ENCODER = plain voltage (real spool-up and sag)
      const side = this.mount(shooter), rpm = side * (shooter.vel !== null ? shooter.vel / 28 * 60 : shooter.power * 6000 * (/RUN_USING_ENCODER/.test(shooter.mode) ? shooter.share : 1)), loop = shooter.vel !== null || /RUN_USING_ENCODER/.test(shooter.mode);
      if (!shooter.on) { mt.setShooterRpm(0); mt.shooterOpen = 'coast'; }
      else if (/RUN_TO_POSITION|STOP_AND_RESET/.test(shooter.mode)) { mt.setShooterRpm(0); mt.shooterOpen = side * pw(shooter); }
      else if (loop && shooter.pidf && rpm) { mt.setShooterRpm(0); mt.shooterOpen = side * speedLoop(shooter, side * rpm / 60 * 28); }   // (the program's own gains)
      else if (loop && rpm >= 0) { mt.shooterOpen = null; mt.setShooterRpm(rpm); }
      else if (loop) { mt.setShooterRpm(0); mt.shooterOpen = Math.max(-1, rpm / 6000); }   // (backwards: plain voltage)
      else { mt.setShooterRpm(0); mt.shooterOpen = shooter.power === 0 && /FLOAT/.test(shooter.zero) ? 'coast' : side * shooter.power; }
      if (mt.shooterOpen === null ? rpm < 0 : mt.shooterOpen < 0) this.backwards = !/RUN_TO_POSITION/.test(shooter.mode);
    } else { mt.setShooterRpm(0); mt.shooterOpen = null; }
    mt.intakePower = Math.max(-1, Math.min(1, intake)); mt.transferPower = Math.max(-1, Math.min(1, transfer)); mt.feederPower = hasFeeder ? Math.max(-1, Math.min(1, feed.reduce((a, x) => a + x, 0) / feed.length)) : 0;   // (only your program turns the feed servos)
    this.noFeed = !hasFeeder && transfer > 0 && (mt.shooterOpen > 0 || mt.shooterTarget > 0);
    // no gate on the real robot: the path is shut only by the stopped ramp. Ramp on = open (POLLEN move up); feeders alone = one POLLEN into the wheel
    if (this.hasGate === undefined) this.hasGate = [...this.devices.values()].some(d => d.what === 'gate');
    if (!this.hasGate) mt.setGate(mt.transferPower > 0 ? 'open' : 'closed');
    for (const d of this.devices.values()) if (d instanceof Motor && !this.syncDrive(d)) d.pos += d.power * 1000 * dt;   // (a motor that is not on the simulated robot)
    this.unmapped = un;
  }
  // +1 when positive power turns the part the way it normally works (in, up, shooting). From the team's TeleOp: launcher and ramp are REVERSE, the intake is FORWARD,
  // and the two feed servos face each other, so the right one is REVERSE. Read from the code, not checked on the robot (open check 29).
  mount(d) { const rev = d.dir === 'REVERSE' ? -1 : 1; return d.what === 'shooter' || (d.what === 'transfer' && /ramp/i.test(d.name)) || (d.what === 'feeder' && /right/i.test(d.name)) ? -rev : rev; }
  // getVelocity(): the hub samples the encoder count every 10 ms and gives the ticks counted over the last 50 ms, so whole numbers in steps of 20 ticks/s,
  // about 25 ms late (REV Hub: a buffer of 5 samples; the count is sent as a 16 bit whole number, LynxGetBulkInputDataResponse)
  hubSpeed(name, q, w, t, k) {
    const all = (this.mt.speedRing ||= new Map()); let r = all.get(name);
    if (!r || t < r.t - 1e-9 || t - r.t > 0.05) all.set(name, r = { t, q: [5, 4, 3, 2, 1, 0].map(i => q - w * 0.01 * i) });   // (nothing sampled lately: as if the shaft had kept this speed)
    else if (t - r.t > 0.0095) { const n = Math.max(1, Math.round((t - r.t) / 0.01)), a = r.q[5]; for (let i = 1; i <= n; i++) { r.q.push(a + (q - a) * i / n); r.q.shift(); } r.t = t; }   // (one sample for every 10 ms gone by)
    const c = x => Math.floor(x * Math.abs(k) + 1e-6), v = (c(r.q[5]) - c(r.q[0])) * 20 * Math.sign(k);
    return ((v + 32768) % 65536 + 65536) % 65536 - 32768 || 0;
  }
  // a drive motor's encoder: the wheel's real angle and speed in this motor's own direction (no adding up of speed x time, so no drift)
  syncDrive(d) {
    const mt = this.mt, wheel = d.what && mt.wheels && mt.wheels.find(x => x.name === d.what), wh = wheel || (TICKS[d.what] && mt[d.what]); if (!wh || !wh.joint) return false;
    const md = mt.d, q = md.qpos[wh.joint.qadr], k = (wheel ? mt.P.drive_encoder_ticks_per_rev * (/L/.test(d.what) ? -1 : 1) * (d.dir === 'REVERSE' ? -1 : 1) : TICKS[d.what] * this.mount(d) * (d.what === 'intake' ? mt.info.jaw_rollers.intake_sign : 1)) / (2 * Math.PI);
    const kept = (mt.encoders ||= new Map());   // the hub keeps counting between OpModes: only STOP_AND_RESET_ENCODER (or a new power-on) makes it 0
    if (d.rebase || (d.origin === undefined && !(kept.get(d.name)?.t <= md.time))) { d.origin = q; d.rebase = false; } else if (d.origin === undefined) d.origin = kept.get(d.name).q;
    else if (md.time < d.tref) d.origin = q - (d.pos || 0) / k;   // (the field was reset: count on from here)
    d.tref = md.time; kept.set(d.name, { q: d.origin, t: md.time }); d.pos = (q - d.origin) * k; d.curVel = md.qvel[wh.joint.vadr] * k; d.tps = this.hubSpeed(d.name, q, md.qvel[wh.joint.vadr], md.time, k); d.freeTps = wh.motor && wh.motor.free ? Math.abs(wh.motor.free * wh.ratio * k) : 0;
    return true;
  }
  mapping() {
    return [...this.devices.values()].filter(d => d instanceof Motor || d instanceof Servo).map(d => `${d.name} -> ${d.what ? ({ FL: 'front-left wheel', FR: 'front-right wheel', BL: 'back-left wheel', BR: 'back-right wheel', shooter: 'shooter wheel', intake: 'intake', transfer: 'transfer / ramp', feeder: 'feeder (into the shooter wheel)', gate: 'gate', turret: 'turret (CR servo, 90 deg/s at full power)', angle: '(launch-angle flap: not simulated)' }[d.what]) : 'on the robot config, not simulated (read as 0 / does nothing)'}`);
  }
}

export const EXAMPLE = `package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Example Mecanum")
public class ExampleTeleOp extends LinearOpMode {
    private DcMotor leftFront, rightFront, leftBack, rightBack, launcher, intake;

    @Override
    public void runOpMode() {
        leftFront  = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFront = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBack   = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBack  = hardwareMap.get(DcMotor.class, "right_back_drive");
        launcher   = hardwareMap.get(DcMotor.class, "launcher");
        intake     = hardwareMap.get(DcMotor.class, "intake");
        leftFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.REVERSE);

        waitForStart();
        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            leftFront.setPower((y + x + rx) / denom);
            leftBack.setPower((y - x + rx) / denom);
            rightFront.setPower((y - x - rx) / denom);
            rightBack.setPower((y + x - rx) / denom);

            launcher.setPower(gamepad1.right_trigger > 0.5 ? 0.8 : 0);
            intake.setPower(gamepad1.left_bumper ? 1 : 0);

            telemetry.addData("Launcher power", "%.2f", launcher.getPower());
            telemetry.addData("Drive y/x/turn", "%.2f %.2f %.2f", y, x, rx);
            telemetry.update();
        }
    }
}
`;
