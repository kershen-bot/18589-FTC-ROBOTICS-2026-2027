// WP2.3: units and coordinate frames (src/units.js, src/frames.js). Pure math, no simulator.
import * as U from '../src/units.js';
import * as F from '../src/frames.js';
import { check, finish } from './lib/check.mjs';
let seed = 12345; const rnd = () => { seed = (Math.imul(seed, 1103515245) + 12345) >>> 0; return seed / 4294967296; };
const R = (lo, hi) => lo + (hi - lo) * rnd();
let worst = 0; const upd = (e) => { worst = Math.max(worst, e); return e; };

// conversions
check('inch / foot / mm exact', U.inToM(1) === 0.0254 && U.ftToM(1) === 0.3048 && U.mmToM(1000) === 1 && U.DISTANCE_UNIT_MM.INCH === 25.4, `1 in = ${U.inToM(1)} m, 1 ft = ${U.ftToM(1)} m`);
check('rpm <-> rad/s', Math.abs(U.rpmToRadps(60) - 2 * Math.PI) < 1e-15 && Math.abs(U.radpsToRpm(U.rpmToRadps(312)) - 312) < 1e-12, `312 rpm = ${U.rpmToRadps(312).toFixed(6)} rad/s`);
check('encoder ticks: 537.7 ticks = 1 rev; 104 mm wheel rolls pi*0.104 m', Math.abs(U.ticksToRad(537.7, 537.7) - 2 * Math.PI) < 1e-15 && Math.abs(U.ticksToWheelM(537.7, 537.7, 0.052) - Math.PI * 0.104) < 1e-15,
  `1 rev = ${U.ticksToWheelM(537.7, 537.7, 0.052).toFixed(6)} m`);
check('ticks/s <-> rpm (launcher 28 t/rev: 2520 t/s = 5400 rpm)', Math.abs(U.tpsToRpm(2520, 28) - 5400) < 1e-9 && Math.abs(U.rpmToTps(5400, 28) - 2520) < 1e-9, `${U.tpsToRpm(2520, 28)} rpm`);
// 100 random round trips each, worst error
let e1 = 0; for (let i = 0; i < 100; i++) {
  const v = R(-1e3, 1e3), tp = R(1, 4000), r = R(0.01, 0.2);
  e1 = Math.max(e1, Math.abs(U.mToIn(U.inToM(v)) - v) / Math.max(1, Math.abs(v)), Math.abs(U.radToDeg(U.degToRad(v)) - v) / Math.max(1, Math.abs(v)),
    Math.abs(U.radToTicks(U.ticksToRad(v, tp), tp) - v) / Math.max(1, Math.abs(v)), Math.abs(U.wheelMToTicks(U.ticksToWheelM(v, tp, r), tp, r) - v) / Math.max(1, Math.abs(v)));
}
check('100 random unit round trips < 1e-12 (relative)', upd(e1) < 1e-12, `worst ${e1.toExponential(2)}`);
// angle wrapping
const W = [[180, 180], [-180, 180], [360, 0], [-720, 0], [540, 180], [-540, 180], [179.5, 179.5], [-179.5, -179.5], [721, 1], [-361, -1]];
const wbad = W.filter(([a, b]) => Math.abs(U.wrap180(a) - b) > 1e-12);
check('wrap180 at +-180, 360, -720, 540, 721, -361', wbad.length === 0, wbad.length ? 'bad: ' + JSON.stringify(wbad.map(([a]) => [a, U.wrap180(a)])) : W.map(([a]) => a + '->' + U.wrap180(a)).join(' '));
const P = [[Math.PI, Math.PI], [-Math.PI, Math.PI], [2 * Math.PI, 0], [-4 * Math.PI, 0], [3 * Math.PI, Math.PI]];
const pbad = P.filter(([a, b]) => Math.abs(U.wrapPi(a) - b) > 1e-12);
check('wrapPi at +-pi, 2pi, -4pi, 3pi', pbad.length === 0, pbad.length ? JSON.stringify(pbad) : 'ok');
check('angleDiffDeg shortest way (10 - 350 = 20; 350 - 10 = -20)', U.angleDiffDeg(10, 350) === 20 && U.angleDiffDeg(350, 10) === -20, `${U.angleDiffDeg(10, 350)}, ${U.angleDiffDeg(350, 10)}`);
// dead zone (V87 form)
check('deadzoneRescale (V87 0.25): 0.24 -> 0, 0.25 -> 0, 1 -> 1, -0.625 -> -0.5', U.deadzoneRescale(0.24, 0.25) === 0 && U.deadzoneRescale(0.25, 0.25) === 0 && U.deadzoneRescale(1, 0.25) === 1 && U.deadzoneRescale(-0.625, 0.25) === -0.5,
  `${U.deadzoneRescale(0.3, 0.25).toFixed(4)} at 0.3`);
// frames
check('sim heading 0 (facing +y) = theta pi/2; 180 = -pi/2 (wrapped); -90 = 0', Math.abs(F.simHeadingDegToTheta(0) - Math.PI / 2) < 1e-15 && Math.abs(Math.abs(F.simHeadingDegToTheta(180)) - Math.PI / 2) < 1e-15 && Math.abs(F.simHeadingDegToTheta(-90)) < 1e-15, 'ok');
check('robot forward at heading 0 = +y, at 90 = -x; right at 0 = +x', (() => { const a = F.robotToFieldVec([0, 1], 0), b = F.robotToFieldVec([0, 1], 90), c = F.robotToFieldVec([1, 0], 0); return Math.abs(a[1] - 1) < 1e-15 && Math.abs(b[0] + 1) < 1e-15 && Math.abs(c[0] - 1) < 1e-15; })(), 'matches Match.pose() convention (forward = (-sin h, cos h))');
let e2 = 0, e3 = 0, e4 = 0;
for (let i = 0; i < 100; i++) {
  const pose = [R(-1.8, 1.8), R(-1.8, 1.8), R(-720, 720)], p = [R(-1, 1), R(-1, 1)];
  const q = F.fieldToRobotPoint(F.robotToFieldPoint(p, pose), pose); e2 = Math.max(e2, Math.hypot(q[0] - p[0], q[1] - p[1]));
  const f = F.ftcPoseToSim(F.simPoseToFtc(pose)); e3 = Math.max(e3, Math.hypot(f[0] - pose[0], f[1] - pose[1]), Math.abs(U.angleDiffDeg(f[2], pose[2])) * U.D2R);
  const fr = F.ftcRobotToSimRobot(F.simRobotToFtcRobot(p)); e4 = Math.max(e4, Math.hypot(fr[0] - p[0], fr[1] - p[1]));
  const h = F.thetaToSimHeadingDeg(F.simHeadingDegToTheta(pose[2])); e4 = Math.max(e4, Math.abs(U.angleDiffDeg(h, pose[2])) * U.D2R);
}
check('100 random robot<->field point round trips < 1e-12 m', upd(e2) < 1e-12, `worst ${e2.toExponential(2)} m`);
check('100 random sim<->FTC field pose round trips < 1e-12 (m, rad)', upd(e3) < 1e-12, `worst ${e3.toExponential(2)}`);
check('100 random sim<->FTC robot frame and heading round trips < 1e-12', upd(e4) < 1e-12, `worst ${e4.toExponential(2)}`);
const ftc = F.simPoseToFtc([0.0254, 0, 0]);
check('sim (0.0254 m, 0, heading 0) = FTC (1 in, 0, pi/2 rad) with FTC_FIELD_ROTATION_DEG = 0 (UNVERIFIED alignment)', Math.abs(ftc.x - 1) < 1e-12 && Math.abs(ftc.heading - Math.PI / 2) < 1e-15, JSON.stringify(ftc));
finish('units+frames');
