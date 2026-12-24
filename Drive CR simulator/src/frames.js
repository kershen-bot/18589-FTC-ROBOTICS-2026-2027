// Coordinate frames for the Drive CR simulator (spec 6.3 / 14.3, Phase 2 WP2.3). All lengths metres, angles radians unless the name says Deg.
//
// SIM FIELD frame (MuJoCo world; also the RENDER frame: three.js draws MuJoCo coordinates directly with camera up = +z, scene.js):
//   origin = centre of the field floor, z up, walls at x, y = +-1.8288 m (12 ft field). Which alliance / wall +x and +y point at is the
//   app's own layout: the blue HIVE is at +x (0.32, 0), the robot's default start is near +y. The alignment with the official BIOBUZZ FTC
//   field frame is UNVERIFIED (no manual drawing available): FTC_FIELD_ROTATION_DEG below is 0 until it is checked.
// SIM HEADING (Match.pose()[2], degrees): 0 = robot facing +y, + = turned left (counter-clockwise seen from above).
//   robot forward = (-sin h, cos h), robot left = (-cos h, -sin h), robot right = (cos h, sin h).
// MATH HEADING theta (radians): 0 = facing +x, CCW +. theta = h_rad + pi/2. FTC SDK / Pinpoint / Pose2D use this convention.
// ROBOT frame (sim, Match.velocity()/toRobot()): x = right, y = forward, z = up (chassis body frame of the MJCF).
// FTC ROBOT frame (Pinpoint, SDK): X = forward, Y = left, heading CCW +.
import { D2R, R2D, wrapPi, wrap180, M_PER_IN } from './units.js';

export const FTC_FIELD_ROTATION_DEG = 0;   // UNVERIFIED: rotation from sim field to the official FTC field frame (needs the BIOBUZZ manual figure)

export const simHeadingDegToTheta = (hDeg) => wrapPi(hDeg * D2R + Math.PI / 2);
export const thetaToSimHeadingDeg = (theta) => wrap180(theta * R2D - 90);

// sim robot frame (right, forward) <-> FTC robot frame (forward X, left Y)
export const simRobotToFtcRobot = ([right, fwd]) => [fwd, -right];
export const ftcRobotToSimRobot = ([X, Y]) => [-Y, X];

// robot-frame (right, forward) vector <-> sim field vector, robot at sim heading hDeg
export function robotToFieldVec([right, fwd], hDeg) {
  const h = hDeg * D2R, c = Math.cos(h), s = Math.sin(h);
  return [right * c - fwd * s, right * s + fwd * c];
}
export function fieldToRobotVec([x, y], hDeg) {
  const h = hDeg * D2R, c = Math.cos(h), s = Math.sin(h);
  return [x * c + y * s, -x * s + y * c];
}
// point in the robot frame (right, forward) of a robot at pose [x, y, hDeg] -> sim field point, and back
export const robotToFieldPoint = (p, [x, y, hDeg]) => { const v = robotToFieldVec(p, hDeg); return [x + v[0], y + v[1]]; };
export const fieldToRobotPoint = ([px, py], [x, y, hDeg]) => fieldToRobotVec([px - x, py - y], hDeg);

// sim field pose [x m, y m, hDeg] <-> FTC field pose {x, y (inches), heading (radians, CCW, 0 = +x)}
export function simPoseToFtc([x, y, hDeg], rotDeg = FTC_FIELD_ROTATION_DEG) {
  const r = rotDeg * D2R, c = Math.cos(r), s = Math.sin(r);
  return { x: (x * c - y * s) / M_PER_IN, y: (x * s + y * c) / M_PER_IN, heading: wrapPi(simHeadingDegToTheta(hDeg) + r) };
}
export function ftcPoseToSim({ x, y, heading }, rotDeg = FTC_FIELD_ROTATION_DEG) {
  const r = -rotDeg * D2R, c = Math.cos(r), s = Math.sin(r), X = x * M_PER_IN, Y = y * M_PER_IN;
  return [X * c - Y * s, X * s + Y * c, thetaToSimHeadingDeg(heading + r)];
}
// render frame = sim field frame (identity; listed so code that converts says so)
export const simToRender = (p) => p, renderToSim = (p) => p;
