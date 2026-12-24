// Two REV Color Sensor V3s (APDS-9151) in the POLLEN path, as the real robot would have them:
//   'feeder' looks sideways at the slot where a POLLEN waits in front of the shooter wheel,
//   'ramp'   looks at the next slot down the ramp (is another POLLEN queued?).
// Specs (docs.revrobotics.com color-sensor specs): proximity 1 to 10 cm, I2C 0x52.
// ESTIMATES (not on the spec page): a new reading every 50 ms, distance noise 0.15 cm, readings saturate below 1 cm / above 10 cm,
// a view cone of +-30 deg, colour = the POLLEN's own colour times how close it is (the sensor's white LED lights it).
// Positions are in the robot frame (x right, y forward, z up, metres) from where the sim parks POLLEN (measured: staged ball at
// y -5.0 cm z 21.3 cm, next one y -2.7 cm z 14.6 cm). Move them in SENSORS below if yours sit elsewhere.
import { seeded } from './ll3a.js';

export const COLOR_SPEC = { coneDeg: 30, periodS: 0.050, noiseCm: 0.15, minCm: 1, maxCm: 10, presentCm: 2.5 };
export const SENSORS = {
  feeder: { pos: [0.050, -0.050, 0.213], dir: [-1, 0, 0] },
  ramp:   { pos: [0.050, -0.027, 0.146], dir: [-1, 0, 0] },
};

export class ColorSensors {
  constructor(mt) { this.mt = mt; this.rng = seeded(7); this.last = {}; this.color = {}; }
  reset() { this.last = {}; this.rng = seeded(7); }
  ballRgb(i) {
    const mt = this.mt, m = mt.m, b = mt.allBalls[i], g = m.body_geomadr[b];
    if (g < 0) return [1, 1, 0];
    // a part without its own colour (0.5 grey) has the colour of its material, as in the picture (scene.js)
    const c = [m.geom_rgba[4 * g], m.geom_rgba[4 * g + 1], m.geom_rgba[4 * g + 2]], k = m.geom_matid[g];
    return k >= 0 && c.every(v => Math.abs(v - 0.5) < 1e-4) ? [m.mat_rgba[4 * k], m.mat_rgba[4 * k + 1], m.mat_rgba[4 * k + 2]] : c;
  }
  // the true reading right now (no sample-and-hold)
  sense(name) {
    const mt = this.mt, s = SENSORS[name], r = mt.info.ball_radius_m;
    let best = 1e9, bi = -1;
    for (let i = 0; i < mt.allBalls.length; i++) {
      const q = mt.toRobot(mt.ballPos(i)), v = [q[0] - s.pos[0], q[1] - s.pos[1], q[2] - s.pos[2]];
      const along = v[0] * s.dir[0] + v[1] * s.dir[1] + v[2] * s.dir[2];
      if (along <= 0) continue;
      const off = Math.hypot(v[0] - along * s.dir[0], v[1] - along * s.dir[1], v[2] - along * s.dir[2]);
      const ang = Math.atan2(Math.max(0, off - r), along) * 180 / Math.PI;
      if (ang > COLOR_SPEC.coneDeg) continue;                        // some of the ball has to be inside the sensor's view cone
      const dist = Math.max(0, Math.hypot(...v) - r);
      if (dist < best) { best = dist; bi = i; }
    }
    return { cm: best * 100, ball: bi };
  }
  // what the robot's code reads: updated every 50 ms of sim time, with noise, clamped to the sensor's range
  read(name) {
    const mt = this.mt, t = mt.d.time, L = this.last[name];
    if (L && t >= L.t && t - L.t < COLOR_SPEC.periodS) return L;
    const s = this.sense(name);
    let cm = s.cm + this.rng.g() * COLOR_SPEC.noiseCm;
    // the driver turns the proximity count into a distance (RevColorSensorV3.inFromOptical): 6 in (15.24 cm) when nothing is close
    const prox = s.ball < 0 ? 0 : Math.min(2047, Math.trunc(26.98 + 325.961 * (Math.max(COLOR_SPEC.minCm, cm) / 2.54) ** (-1 / 0.75934)));
    cm = 2.54 * (prox <= 26.98 ? 6 : Math.min(6, ((prox - 26.98) / 325.961) ** -0.75934));
    const lit = s.ball >= 0 && cm < COLOR_SPEC.maxCm ? Math.max(0, 1 - (cm - 1) / 9) : 0;
    const rgb = s.ball >= 0 ? this.ballRgb(s.ball) : [0, 0, 0];
    const R = { t, cm, prox, present: cm < COLOR_SPEC.presentCm, red: Math.round(40 + 900 * lit * rgb[0]), green: Math.round(40 + 900 * lit * rgb[1]), blue: Math.round(40 + 900 * lit * rgb[2]) };
    R.alpha = Math.trunc((R.red + R.green + R.blue) / 3);
    this.last[name] = R; return R;
  }
}
