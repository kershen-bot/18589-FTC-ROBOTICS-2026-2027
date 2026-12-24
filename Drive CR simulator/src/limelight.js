// Drive CR browser copy: AprilTag clusters on the HIVE CELLs, a simulated Limelight 3A camera, its picture-in-picture view and its AprilTag results.
// UNVERIFIED for real-robot use. What is exact and what is assumed is listed in ASSUMPTIONS below and shown on screen (F7 opens the Limelight panel).
import * as THREE from '../vendor/three/three.module.js';
import { LL3A, frameTiming, seeded, neuralLatencyMs } from './ll3a.js';

// 36h11 tags 30..45 as 8x8 cells (1 = white), generated from the 36h11 family: ring of black cells around a 6x6 code.
const BITS = {
  30: '0000000000110110010000000110001000111010001010000100111000000000', 31: '0000000000101100011110000010101001001110010111000110100000000000',
  32: '0000000000001110010011000001100000000100010111100000010000000000', 33: '0000000001000100010110000011111000100000001000100101010000000000',
  34: '0000000001010010010010100111111001000100000110000100110000000000', 35: '0000000000101010000000000000011001010110001100000010110000000000',
  36: '0000000001111010011101000000001001001100010000000110110000000000', 37: '0000000000010110001110100000010001011110011011100110110000000000',
  38: '0000000000011100011100100110010001101100000001000110001000000000', 39: '0000000001010110001011000101000000111000010101100111001000000000',
  40: '0000000001001000011101100011000001011100011111000110101000000000', 41: '0000000001011100011001000000100000011010010010000111101000000000',
  42: '0000000001101110010111000010101000100000010010100001011000000000', 43: '0000000001010000000110000110100000101000001111000011011000000000',
  44: '0000000000010100010001000001110001010110010110000100111000000000', 45: '0000000000100110011011000011111001101000010110100011111000000000',
};
export const ASSUMPTIONS = [
  'FIRST manual 9.9 and Field Acceptance Checklist figure 4: 36h11, 82.55 mm, audience row 34 to 41, opposite row 33 to 30 and 45 to 42 from left to right.',
  'Estimated sticker offsets fitted to the rendered plates. Verify against the reference holes on a real field before using these coordinates for calibration.',
  'Camera (Limelight docs, checked 2026-12-13): OV5647 rolling shutter, 54.5 x 42 deg, AprilTag 50 fps at 640x480 / 20 fps at 1280x960, CPU-only neural nets (no Coral). Mount 0.245 m high, tilted up 28 deg (from V15), on the turret: MEASURE yours. Lens distortion is not modelled.',
  'REAL DETECTORS ON THE PICTURE: every frame is rendered from the camera (the HIVE, POLLEN, robots and walls block the view) and only the pixels go to the detectors. AprilTag = the AprilTag C library (AprilRobotics, tag36h11, decimate 2) compiled to WebAssembly. Neural = your full-INT8 .tflite (default RepLiteDet-S0 by FTC 8565, labels "Pollen") run by LiteRT, the TFLite runtime, on the picture squeezed to 320x320 like the 3A does.',
  'Pipelines: 0 = AprilTag 640x480, 1 = Neural detector (as in your Auto / Auto_BallPickup code), 2-9 = AprilTag. Neural confidence threshold 0.2 (the model card\'s best-F1 point): set the same in the Limelight web UI.',
  'Timing: frames are taken at the real rate; a result reaches your code ~' + (LL3A.exposureMs + LL3A.readoutMs + 20 + LL3A.usbSdkMs).toFixed(0) + ' ms later for AprilTags (exposure + readout + 20 ms + USB) and ~' + (LL3A.exposureMs + LL3A.readoutMs + 52.8 + LL3A.usbSdkMs).toFixed(0) + ' ms for RepLiteDet-S0 (52.8 ms measured on a real 3A). Exposure/readout/USB are estimates. If your computer is slower than the 3A, the sim waits for the detector (slow motion) so results stay exact.',
  'Sensor: motion blur along the image motion during the 3 ms exposure (est) and pixel noise sigma 2/255 (est), applied to the picture before the detectors.',
  'MegaTag2 (getBotpose_MT2): uses the yaw you last sent with updateRobotOrientation(yaw) (degrees, 0 if never sent) and the camera mount as configured with the turret at 0 deg. Like the real 3A it does NOT know your turret angle. MegaTag1 (getBotpose): solves position and yaw from the tag corners alone (noisy with one tag).',
  'Tag-relative poses (getTargetPoseCameraSpace, getRobotPoseTargetSpace ...): solved from that one tag\'s four corners. Axes x right, y down, z forward, so a robot in front of a tag has a negative z and its left/right turn is the angle about y (getPitch()). CHECK the axes and signs on the real 3A.',
  'Field frame of botpose: the sim\'s field metres, yaw in the sim\'s heading convention (0 = robot facing +y, + = turn left), the same as the sim IMU. CHECK against your real field map before trusting real-robot numbers.',
  'Results depend on the rendered pixels, so two different graphics cards can differ by a fraction of a pixel; on one computer a run repeats exactly at any frame rate.',
];
const TAG_M = 0.08255, TAG_OFFSETS = [-0.172, -0.068, 0.068, 0.172], CELL_ALONG = 0.353;
const CELLS = [
  { hive: 'hive_blue', side: -1, ids: [38, 39, 40, 41], name: 'BLUE Aud' },
  { hive: 'hive_blue', side: 1, ids: [42, 43, 44, 45], name: 'BLUE Far' },
  // Audience is at -y (red HIVE on the left, blue on the right, as in Field Acceptance Checklist figure 4), so both
  // audience CELLs are the -y ones: 34..41 left to right seen from the audience, 33..30 and 45..42 on the far side.
  { hive: 'hive_red', side: -1, ids: [34, 35, 36, 37], name: 'RED Aud' },
  { hive: 'hive_red', side: 1, ids: [30, 31, 32, 33], name: 'RED Far' },
];
const IMG_W = 640, IMG_H = 480, HFOV = LL3A.hfovDeg, VFOV = LL3A.vfovDeg, TILT_DEG = 28.0, CAM_H = 0.245, CAM_FWD = 0.10;
const FPX = (IMG_W / 2) / Math.tan(HFOV * Math.PI / 360), FPY = (IMG_H / 2) / Math.tan(VFOV * Math.PI / 360);
const D2R = Math.PI / 180;
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

function tagTexture(id) {
  const c = document.createElement('canvas'); c.width = c.height = 10; const g = c.getContext('2d');
  g.fillStyle = '#fff'; g.fillRect(0, 0, 10, 10);
  const b = BITS[id];
  for (let y = 0; y < 8; y++) for (let x = 0; x < 8; x++) { g.fillStyle = b[y * 8 + x] === '1' ? '#fff' : '#000'; g.fillRect(x + 1, y + 1, 1, 1); }
  const t = new THREE.CanvasTexture(c); t.magFilter = THREE.NearestFilter; t.minFilter = THREE.LinearMipmapLinearFilter; t.generateMipmaps = true; t.colorSpace = THREE.NoColorSpace;
  return t;
}


// library corner order (AprilRobotics p[0..3]) in this sim's tag axes (r = right, u = up, seen from the front): measured on rendered tags
// (test harness lltest2.mjs: detected corners within 1 px of the true projection)
const LIB_CORNERS = [[1, 1], [-1, 1], [-1, -1], [1, -1]];
const NEURAL_DEFAULT = { name: 'RepLiteDet-S0 (FTC 8565)', model: '../dist3/replitedet_s0_int8_webshapes.tflite.b64.txt', labels: '../dist3/pollen_labels.txt', procMs: 52.8, threshold: 0.2 };
const SENSOR_NOISE = 2.0;   // est: OV5647 pixel noise, 1 sigma in 0..255 units

const rotZ = (v, a) => [v[0] * Math.cos(a) - v[1] * Math.sin(a), v[0] * Math.sin(a) + v[1] * Math.cos(a), v[2]];
// camera axes from yaw psi (math angle of the look direction, rad), pitch th (up), roll ph
export function camAxes(psi, th, ph = 0) {
  const F = [Math.cos(th) * Math.cos(psi), Math.cos(th) * Math.sin(psi), Math.sin(th)], U0 = [-Math.sin(th) * Math.cos(psi), -Math.sin(th) * Math.sin(psi), Math.cos(th)];
  const R0 = cross(F, U0), c = Math.cos(ph), s = Math.sin(ph);
  return { F, U: [U0[0] * c - R0[0] * s, U0[1] * c - R0[1] * s, U0[2] * c - R0[2] * s], R: [R0[0] * c + U0[0] * s, R0[1] * c + U0[1] * s, R0[2] * c + U0[2] * s] };
}
export function proj(cp, Pw, W, H) {
  const fx = (W / 2) / Math.tan(HFOV * Math.PI / 360), fy = (H / 2) / Math.tan(VFOV * Math.PI / 360);
  const v = sub(Pw, cp.P), z = dot(v, cp.F), x = dot(v, cp.R), y = dot(v, cp.U);
  if (z <= 0.02) return null;
  return [W / 2 + fx * x / z, H / 2 - fy * y / z];
}
// Gauss-Newton / Levenberg-Marquardt on reprojection error; f(params) -> camera pose; obs = [{W, m}]
function solve(params, f, obs, W, H, iters = 12) {
  let p = params.slice();
  const res = (q) => { const cp = f(q), out = []; for (const o of obs) { const m = proj(cp, o.W, W, H); if (!m) { out.push(80, 80); continue; } out.push(m[0] - o.m[0], m[1] - o.m[1]); } return out; };
  let e = res(p), E = e.reduce((a, v) => a + v * v, 0), lam = 1e-3;
  for (let it = 0; it < iters; it++) {
    const n = p.length, J = [];
    for (let k = 0; k < n; k++) { const h = 1e-6, q = p.slice(); q[k] += h; const ek = res(q); J.push(ek.map((v, i) => (v - e[i]) / h)); }
    const A = Array.from({ length: n }, (_, a) => Array.from({ length: n }, (_, b) => J[a].reduce((s, v, i) => s + v * J[b][i], 0))), g = J.map(r => r.reduce((s, v, i) => s + v * e[i], 0));
    let step = null;
    for (let tries = 0; tries < 8; tries++) {
      const M = A.map((row, a) => row.map((v, b) => v + (a === b ? lam * (A[a][a] + 1e-9) : 0)));
      const d = linsolve(M, g.map(v => -v)); if (!d) { lam *= 10; continue; }
      const q = p.map((v, k) => v + d[k]), eq = res(q), Eq = eq.reduce((a, v) => a + v * v, 0);
      if (Eq <= E) { step = d; p = q; e = eq; E = Eq; lam = Math.max(1e-9, lam / 10); break; }
      lam *= 10;
    }
    if (!step || Math.max(...step.map(Math.abs)) < 1e-9) break;
  }
  return { p, rms: Math.sqrt(E / e.length) };
}
function linsolve(A, b) {
  const n = b.length, M = A.map((r, i) => [...r, b[i]]);
  for (let c = 0; c < n; c++) {
    let piv = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
    if (Math.abs(M[piv][c]) < 1e-14) return null; [M[c], M[piv]] = [M[piv], M[c]];
    for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c] / M[c][c]; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k]; }
  }
  return M.map((r, i) => r[n] / r[i]);
}

// ---- one tag's pose from its four corners alone (a flat-target PnP, as the 3A does per tag). All frames are right-handed with x right, y down and z away
// from you: camera (z out of the lens), tag (seen from the front, so a robot in front of the tag has a NEGATIVE z) and, for the two robot poses, the robot (z forward).
// Turning left or right is then the angle about y (getPitch()). Rigid transforms are { R: 3x3 rows, t }.
const mulT = (A, B) => A && B && { R: A.R.map(r => [0, 1, 2].map(c => r[0] * B.R[0][c] + r[1] * B.R[1][c] + r[2] * B.R[2][c])), t: A.R.map((r, i) => dot(r, B.t) + A.t[i]) };
const invT = (A) => { if (!A) return null; const R = [0, 1, 2].map(i => A.R.map(r => r[i])); return { R, t: R.map(r => -dot(r, A.t)) }; };
const eulerDeg = (R) => [Math.atan2(R[2][1], R[2][2]) / D2R, Math.asin(Math.max(-1, Math.min(1, -R[2][0]))) / D2R, Math.atan2(R[1][0], R[0][0]) / D2R];   // roll (x), pitch (y), yaw (z)
export const camInRobot = () => { const c = Math.cos(TILT_DEG * D2R), s = Math.sin(TILT_DEG * D2R); return { R: [[1, 0, 0], [0, c, -s], [0, s, c]], t: [0, -CAM_H, CAM_FWD] }; };   // (the mount as configured, turret at 0)
const unit3 = v => { const n = Math.hypot(...v); return v.map(x => x / n); };
export function tagPose(f, r) {
  if (f.pose !== undefined) return f.pose; const W = r.W || IMG_W, H = r.H || IMG_H, fx = (W / 2) / Math.tan(HFOV * Math.PI / 360), fy = (H / 2) / Math.tan(VFOV * Math.PI / 360), h = TAG_M / 2;
  const X = LIB_CORNERS.map(([a, b]) => [a * h, -b * h]), m = f.corners.map(c => [(c[0] - W / 2) / fx, (c[1] - H / 2) / fy]), A = [], b = [];
  for (let k = 0; k < 4; k++) { const [x, y] = X[k], [u, v] = m[k]; A.push([x, y, 1, 0, 0, 0, -u * x, -u * y], [0, 0, 0, x, y, 1, -v * x, -v * y]); b.push(u, v); }
  const g = linsolve(A, b); if (!g) return f.pose = null;
  const k = 2 / (Math.hypot(g[0], g[3], g[6]) + Math.hypot(g[1], g[4], g[7])), r1 = unit3([g[0], g[3], g[6]]), q = [g[1], g[4], g[7]], d = dot(r1, q), r2 = unit3(q.map((x, i) => x - d * r1[i])), r3 = cross(r1, r2);
  // refine on the corners: rotation vector and position, smallest reprojection error (Gauss-Newton)
  let P = { R: [0, 1, 2].map(i => [r1[i], r2[i], r3[i]]), t: [g[2] * k, g[5] * k, k] };
  const err = (T) => X.flatMap(([x, y], i) => { const p = T.R.map((w, j) => w[0] * x + w[1] * y + T.t[j]); return [p[0] / p[2] - m[i][0], p[1] / p[2] - m[i][1]]; }), sq = e => e.reduce((a, x) => a + x * x, 0);
  const move = (T, v) => { const a = Math.hypot(v[0], v[1], v[2]), u = a ? [v[0] / a, v[1] / a, v[2] / a] : [1, 0, 0], c = Math.cos(a), s = Math.sin(a), C = 1 - c, Q = [[c + u[0] * u[0] * C, u[0] * u[1] * C - u[2] * s, u[0] * u[2] * C + u[1] * s], [u[1] * u[0] * C + u[2] * s, c + u[1] * u[1] * C, u[1] * u[2] * C - u[0] * s], [u[2] * u[0] * C - u[1] * s, u[2] * u[1] * C + u[0] * s, c + u[2] * u[2] * C]]; return { R: mulT({ R: Q, t: [0, 0, 0] }, { R: T.R, t: [0, 0, 0] }).R, t: T.t.map((x, i) => x + v[3 + i]) }; };
  for (let it = 0; it < 6; it++) { const e = err(P), J = [0, 1, 2, 3, 4, 5].map(i => { const v = [0, 0, 0, 0, 0, 0]; v[i] = 1e-6; return err(move(P, v)).map((x, n) => (x - e[n]) / 1e-6); }); const s = linsolve(J.map((a, i) => J.map((c, n) => a.reduce((z, x, w) => z + x * c[w], 0) + (i === n ? 1e-9 : 0))), J.map(a => -a.reduce((z, x, w) => z + x * e[w], 0))); if (!s) break; const N = move(P, s); if (!(sq(err(N)) < sq(e))) break; P = N; }
  return f.pose = P;
}
const POSE_ONLY = { Pose3D: class { constructor(p, o) { this.p = p; this.o = o; } getPosition() { return this.p; } getOrientation() { return this.o; } }, Position: class { constructor(u, x, y, z) { Object.assign(this, { unit: u, x, y, z }); } }, YawPitchRollAngles: class { constructor(u, y, p, r) { this.getYaw = () => y; this.getPitch = () => p; this.getRoll = () => r; } } };

export class LimelightSim {
  constructor(world, mt) {
    this.W = world; this.mt = mt; this.m = mt.m; this.d = mt.d;
    this.on = true; this.panel = false; this.pipeline = 0; this.running = true; this.pollHz = 100;
    this.tags = [];
    this.cam = new THREE.PerspectiveCamera(VFOV, IMG_W / IMG_H, 0.02, 60);
    for (const cell of CELLS) {
      const body = mt.id('mjOBJ_BODY', cell.hive); if (body < 0) continue;
      // Fit to the flat underside between the rim and centre brace. The white
      // surface lies about 38.2 mm along the outward normal in HIVE coordinates.
      // Use a single small clearance for the rendered quad and pose map.
      const mir = cell.hive === 'hive_blue' ? 1 : -1, a = [0, Math.sqrt(3)/2, 0.5 * mir], np = [0, -0.5 * mir, Math.sqrt(3)/2];
      const n = [-np[0], -np[1], -np[2]], u = [a[0] * cell.side, a[1] * cell.side, a[2] * cell.side], r = cross(u, n);   // tag normal (out of the plate's underside), tag up (toward the CELL's outer end), tag right
      const below = -0.03875, along = cell.side * CELL_ALONG;
      cell.ids.forEach((id, k) => {
        const off = TAG_OFFSETS[k], c = [a[0] * along + np[0] * below + r[0] * off, a[1] * along + np[1] * below + r[1] * off, a[2] * along + np[2] * below + r[2] * off];
        const mesh = new THREE.Mesh(new THREE.PlaneGeometry(TAG_M * 10 / 8, TAG_M * 10 / 8), new THREE.MeshBasicMaterial({ map: tagTexture(id), side: THREE.FrontSide }));
        mesh.matrixAutoUpdate = false; mesh.frustumCulled = false; world.scene.add(mesh);
        this.tags.push({ id, cell: cell.name, body, local: { c, r, u, n }, mesh, world: null });
      });
    }
    this.rect = { x: 8, y: 8, w: 320, h: 240 };
    this.over = document.createElement('canvas'); this.over.width = this.rect.w; this.over.height = this.rect.h;
    Object.assign(this.over.style, { position: 'fixed', left: this.rect.x + 'px', top: this.rect.y + 'px', width: this.rect.w + 'px', height: this.rect.h + 'px', zIndex: 3, pointerEvents: 'none', border: '2px solid #ffcf4a', boxSizing: 'content-box', marginLeft: '-2px', marginTop: '-2px', background: '#000' });
    document.body.appendChild(this.over);
    this.label = document.createElement('div');
    Object.assign(this.label.style, { position: 'fixed', left: this.rect.x + 'px', top: (this.rect.y + this.rect.h + 2) + 'px', zIndex: 3, pointerEvents: 'none', background: 'rgba(10,12,11,.75)', color: '#ffe9a8', font: 'bold 11px "Courier New",Courier,monospace', padding: '3px 6px', borderRadius: '4px', whiteSpace: 'pre', width: (this.rect.w - 12) + 'px' });
    document.body.appendChild(this.label);
    this.panelEl = document.createElement('div');
    Object.assign(this.panelEl.style, { position: 'fixed', left: '8px', top: '322px', zIndex: 6, display: 'none', maxWidth: '520px', maxHeight: 'calc(100vh - 340px)', overflowY: 'auto', background: 'rgba(14,16,18,.92)', color: '#e6e8ea', font: '12px "DejaVu Sans",Verdana,sans-serif', padding: '10px 14px', borderRadius: '8px', border: '1px solid #4a525c', lineHeight: '16px' });
    this.panelEl.innerHTML = '<b style="color:#ffcf4a">Limelight simulation (F7 closes)</b><br>' + ASSUMPTIONS.map(a => '- ' + a).join('<br>');
    document.body.appendChild(this.panelEl);
    this.pipeKinds = { 1: 'neural' };
    this.downscale = {};               // pipeline index -> AprilTag 'Detector Downscale' (Limelight web UI setting; 2 if not set)   // pipeline index -> 'apriltag' | 'apriltag_hi' | 'neural' (others: AprilTag 640x480)
    this.neural = { ...NEURAL_DEFAULT };
    this.sentYaw = null;               // last updateRobotOrientation() yaw (deg)
    this.status = '';
    this.resetQueue();
  }
  resetQueue() {
    this.sentYaw = null;
    this.pending?.clear();
    this.preview = null;
    this.requestId ??= 0;
    this.last = { time: -1, fids: [], valid: false, neural: [] };
    this.nextCap = 0; this.queue = []; this.rnd = seeded(18589); this.prevYaw = null; this.stepT = -1; this.frameNo = 0; this.mt1Prev = null;
  }
  setCompact(on) {   // phones: a smaller picture-in-picture, top left
    const w = on ? 160 : 320, h = on ? 120 : 240; this.rect = { x: 8, y: 8, w, h };
    this.over.width = w; this.over.height = h; Object.assign(this.over.style, { width: w + 'px', height: h + 'px' });
    Object.assign(this.label.style, { top: (8 + h + 2) + 'px', width: (w - 12) + 'px', font: on ? 'bold 9px "Courier New",Courier,monospace' : 'bold 11px "Courier New",Courier,monospace' });
  }
  toggleView() { this.on = !this.on; this.over.style.display = this.label.style.display = this.on ? 'block' : 'none'; }
  togglePanel() { this.panel = !this.panel; this.panelEl.style.display = this.panel ? 'block' : 'none'; }

  // ---- the camera's computer: a worker running the real detectors, and a picture buffer on the graphics card
  attach(renderer) {
    this.R = renderer;
    this.worker = new Worker(new URL('./llworker.js', import.meta.url));   // (classic worker: see llworker.js)
    this.pending = new Map();
    this.worker.onmessage = (ev) => this.onWorker(ev.data);
    this.worker.onerror = (e) => { this.fail('Limelight detector thread failed: ' + (e.message || e)); };
    this.atReady = false; this.nnState = null;
    this.worker.postMessage({ type: 'init', atagJs: new URL('./atag.js', import.meta.url).href, atUrl: new URL('../vendor/apriltag/apriltag.wasm', import.meta.url).href, decimate: 2 });
  }
  fail(msg) {
    this.status = msg; this.error = msg;
    for (const q of this.queue) if (q.pending) { q.pending = false; q.fids = []; q.neural = []; q.valid = false; q.err = msg; }
    if (this.pending) this.pending.clear();
  }
  onWorker(m) {
    if (m.type === 'init') { if (m.ok) this.atReady = true; else this.fail('AprilTag detector did not start: ' + m.error); return; }
    if (m.type === 'initNN') { if (m.ok) { this.nnState = 'ready'; this.nnInfo = m.info; this.status = ''; } else { this.nnState = 'failed'; this.fail('Neural model did not load: ' + m.error); } return; }
    if (m.type !== 'frame') return;
    const q = this.pending.get(m.id); this.pending.delete(m.id);
    if (!q) return; // Ignore both detections and previews from an earlier field.
    if (m.preview && (!this.preview || m.id >= this.preview.id)) this.preview = { id: m.id, rgb: new Uint8Array(m.preview), w: m.w, h: m.h, drawn: false };
    q.pending = false; q.procWallMs = m.ms;
    if (m.error) { q.err = m.error; q.fids = []; q.neural = []; q.valid = false; this.status = 'detector error: ' + m.error; this.settled(); return; }
    if (/^(Detector timed out|GPU read timed out|Camera frame failed|detector error)/.test(this.status)) this.status = '';   // (frames are coming through again)
    if (q.kind === 'neural') { q.rawDets = m.dets || []; q.neural = this.neuralResults(q.rawDets, q); }
    else q.fids = this.tagResults(m.tags || [], q);
    q.valid = q.kind === 'neural' ? q.neural.length > 0 : q.fids.length > 0;
    if (q.kind !== 'neural') { q.botposeMT2 = this.megaTag2(q); q.botposeMT1 = this.megaTag1(q); q.botpose = this.aiPose(q); }
    this.settled();
  }
  // A frame the physics may be waiting for is finished: tell the main loop, so it can carry on now instead of at the next
  // screen refresh. (The physics still never runs past a result's due time before the real detector has produced it.)
  settled() { if (this.onSettled) try { this.onSettled(); } catch (e) { /* the main loop reports its own errors */ } }
  loadNeural() {
    if (this.nnState) return;
    this.nnState = 'loading'; this.status = 'loading neural model ' + this.neural.name + ' ...';
    const u = (p) => new URL(p, import.meta.url).href;
    this.worker.postMessage({ type: 'initNN', litertDir: u('../vendor/litert/'), modelUrl: u(this.neural.model), labelsUrl: u(this.neural.labels) });
  }

  // ---- where everything is
  hiveAxes(body) { const x = this.d.xmat, o = 9 * body; return { R: [[x[o], x[o + 1], x[o + 2]], [x[o + 3], x[o + 4], x[o + 5]], [x[o + 6], x[o + 7], x[o + 8]]], p: [this.d.xpos[3 * body], this.d.xpos[3 * body + 1], this.d.xpos[3 * body + 2]] }; }
  toWorld(h, v) { const R = h.R; return [h.p[0] + R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2], h.p[1] + R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2], h.p[2] + R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2]]; }
  rot(h, v) { const R = h.R; return [R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2], R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2], R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2]]; }
  syncTags() {
    const cache = new Map();
    for (const t of this.tags) {
      let h = cache.get(t.body); if (!h) { h = this.hiveAxes(t.body); cache.set(t.body, h); }
      const c = this.toWorld(h, t.local.c), r = this.rot(h, t.local.r), u = this.rot(h, t.local.u), n = this.rot(h, t.local.n);
      t.world = { c, r, u, n };
      if (!t.map) t.map = { c, r, u, n };   // the FIELD MAP the Limelight solves against: where the tag is at the start (like the .fmap you upload), never where the physics has it now
      t.mesh.matrix.set(r[0], u[0], n[0], c[0], r[1], u[1], n[1], c[1], r[2], u[2], n[2], c[2], 0, 0, 0, 1);
      t.mesh.matrixWorldNeedsUpdate = true;
    }
  }
  tagCorner(t, k, live) { const w = live ? t.world : t.map, hh = TAG_M / 2, [a, b] = LIB_CORNERS[k]; return [w.c[0] + (w.r[0] * a + w.u[0] * b) * hh, w.c[1] + (w.r[1] * a + w.u[1] * b) * hh, w.c[2] + (w.r[2] * a + w.u[2] * b) * hh]; }
  // the true camera (turret + robot as the physics has them)
  camPose() {
    const mt = this.mt, [, , hd] = mt.pose(), psi = hd * D2R + Math.PI / 2 + mt.turretDeg() * D2R;
    const ax = camAxes(psi, TILT_DEG * D2R);
    const tb = mt.turretBody, d = this.d, bx = d.xpos[3 * tb], by = d.xpos[3 * tb + 1];
    return { P: [bx + Math.cos(psi) * CAM_FWD, by + Math.sin(psi) * CAM_FWD, CAM_H], ...ax, yawDeg: psi / D2R };
  }
  // the camera mount as it would be typed into the Limelight web UI (turret at 0): offset from the robot centre in the robot
  // frame (forward, left), height, pitch
  mountOffset() {
    if (this._mount) return this._mount;
    const mt = this.mt, d = this.d, ch = mt.chassis, tb = mt.turretBody, [, , hd] = mt.pose(), a = -(hd * D2R + Math.PI / 2);
    const dx = d.xpos[3 * tb] - d.xpos[3 * ch], dy = d.xpos[3 * tb + 1] - d.xpos[3 * ch + 1];
    const fwd = dx * Math.cos(a) - dy * Math.sin(a), left = dx * Math.sin(a) + dy * Math.cos(a);   // (robot frame: x forward, y left)
    this._mount = { fwd: fwd + CAM_FWD, left, up: CAM_H, pitchDeg: TILT_DEG };
    return this._mount;
  }

  // ---- frames: called after every 10 ms of physics (sim time)
  pipeKind() { return this.pipeKinds[this.pipeline] || 'apriltag'; }
  procMs() { const k = this.pipeKind(); if (k === 'neural') return this.neural.procMs || neuralLatencyMs(this.neural.gmac); return 1000 / (LL3A.pipelines[k] || LL3A.pipelines.apriltag).fps; }
  fps() { const k = this.pipeKind(); return k === 'neural' ? 1000 / this.procMs() : (LL3A.pipelines[k] || LL3A.pipelines.apriltag).fps; }
  // true when the physics must not run past tNext yet: a frame's result is due by then and the detector is still working on it
  mustWait(tNext) {
    if (!this.R) return false;
    for (const q of this.queue) {
      if (!q.pending || q.ready > tNext + 1e-9) continue;
      // A lost GPU readback must not freeze the match. Allow extra time for
      // the first neural model load. Never substitute a pose for lost pixels.
      const limit = q.sent && q.kind === 'neural' && this.nnState === 'loading' ? 30000 : 2000;
      if (performance.now() - q.wallStart < limit) return true;
      if (!q.sent) this.syncRead = true;
      this.pending.delete(q.id);
      q.pending = false;
      q.valid = false;
      q.err = this.status = q.sent ? 'Detector timed out' : 'GPU read timed out. Using synchronous readback.';
      this.droppedFrames = (this.droppedFrames || 0) + 1;
    }
    return false;
  }
  step() {
    const t = this.d.time;
    if (t < this.stepT - 1e-6) this.resetQueue();
    this.stepT = t; if (this.javaPoll) this.javaPoll();
    if (!this.running || !this.R) return;
    if (t + 1e-9 >= this.nextCap) {
      const kind = this.pipeKind(), fr = frameTiming(kind, t, this.procMs());
      this.nextCap = (this.nextCap > 0 && t - this.nextCap < fr.frameMs / 1000) ? this.nextCap + fr.frameMs / 1000 : t + fr.frameMs / 1000;
      this.capture(t, kind, fr);
      if (this.queue.length > 40) this.queue.shift();
    }
    while (this.queue.length && !this.queue[0].pending && this.queue[0].ready <= t + 1e-9) { this.last = this.queue.shift(); this.last.arrived = t; }
  }
  capture(t, kind, fr) {
    const W = kind === 'apriltag_hi' ? 1280 : 640, H = kind === 'apriltag_hi' ? 960 : 480;
    const cp = this.camPose(), yaw = cp.yawDeg, el = Math.asin(cp.F[2]);
    // motion blur: how far the picture slides during the exposure, and which way (from the camera's turn rate)
    let rate = 0, dir = [1, 0];   // (the blur is symmetric, so only its axis matters: turning moves the picture sideways, tilting moves it up/down)
    if (this.prevYaw && t > this.prevYaw.t) {
      const dt = t - this.prevYaw.t, dyaw = (((yaw - this.prevYaw.y + 540) % 360) - 180) * D2R / dt, del = (el - this.prevYaw.e) / dt;
      rate = Math.hypot(dyaw, del); if (rate > 1e-6) dir = [dyaw / rate, del / rate];
    }
    this.prevYaw = { y: yaw, e: el, t };
    const fx = (W / 2) / Math.tan(HFOV * Math.PI / 360), blurPx = rate * (LL3A.exposureMs / 1000) * fx;
    // Keep request IDs unique across resets while replaying the same noise sequence.
    const frame = ++this.frameNo;
    const q = { id: ++this.requestId, time: t, ready: fr.ready, kind, pipeline: this.pipeline, W, H, cp, cl: fr.captureMs, tl: fr.targetingMs, blurPx, turretDeg: this.mt.turretDeg(), ppPose: this.mt.pinpoint ? this.mt.pinpoint.pose() : null, sentYaw: this.sentYaw, fids: [], neural: [], valid: false, pending: false };
    // the 3A's AprilTag detector can only find a tag whose four corners are all in the picture: if none is, nothing can be found
    // (skipping the work then gives exactly the same answer)
    let need = true;   // every frame is rendered and run through the detector, like the camera does (no shortcut that peeks at where the tags really are)
    if (kind === 'neural') { this.loadNeural(); if (this.nnState === 'failed') need = false; }
    if (!need && !this.on) { this.queue.push(q); return; }
    // 2026-12-15 speed-up: the pixels come back from the GPU without stalling it (async readback; the picture is the one rendered at
    // the capture time, the result is due at capture + the 3A's latency, so the physics only waits if the detector is later than that)
    q.wallStart = performance.now(); q.pending = true; this.pending.set(q.id, q); this.queue.push(q);
    const msg = { type: 'frame', id: q.id, kind: kind === 'neural' ? 'neural' : 'apriltag', w: W, h: H, blurPx, dir, noise: SENSOR_NOISE, seed: (frame * 2654435761) >>> 0, runTags: true, decimate: this.downscale[this.pipeline] || 2, wantPreview: this.on && frame % 3 === 0 };   // (the small preview picture: every 3rd frame is plenty)
    const failed = error => {
      if (this.pending.get(q.id) !== q) return;
      this.pending.delete(q.id);
      q.pending = false;
      q.err = String(error);
      this.status = 'Camera frame failed: ' + q.err;
      this.settled();
    };
    const send = rgba => {
      if (this.pending.get(q.id) !== q) return;
      if (!need) {
        q.pending = false;
        this.pending.delete(q.id);
        if (!this.preview || q.id > this.preview.id)
          this.preview = { id: q.id, rgba, w: W, h: H, drawn: false };
        this.settled();
        return;
      }
      q.sent = true;
      msg.rgba = rgba.buffer;
      this.worker.postMessage(msg, [rgba.buffer]);
    };
    try {
      const got = this.render(cp, W, H);
      if (got && typeof got.then === 'function') got.then(send).catch(failed);
      else send(got);
    } catch (error) { failed(error); }
  }
  // draw the camera's view into an off-screen picture and read the pixels back (rows bottom-up, RGBA)
  render(cp, W, H) {
    const R = this.R;
    if (!this.rt || this.rt.width !== W) { if (this.rt) this.rt.dispose(); this.rt = new THREE.WebGLRenderTarget(W, H, { samples: this.msaa ?? 2, colorSpace: THREE.NoColorSpace }); }
    this.W.sync(this.d); this.W.hideParked(this.d); this.syncTags();
    const look = [cp.P[0] + cp.F[0], cp.P[1] + cp.F[1], cp.P[2] + cp.F[2]];
    this.W.placeCamera(this.cam, { lookat: look, distance: 1, azimuth: Math.atan2(cp.F[1], cp.F[0]) / D2R, elevation: Math.asin(cp.F[2]) / D2R, fovy: VFOV });
    this.cam.up.set(cp.U[0], cp.U[1], cp.U[2]); this.cam.lookAt(look[0], look[1], look[2]);
    this.cam.aspect = W / H; this.cam.updateProjectionMatrix();
    // the camera sits on the turret: the turret's own parts are behind / around the lens, the rest of the robot can block the view
    if (!this.mountMeshes) { const m = this.m, tb = this.mt.turretBody, under = (b) => { while (b > 0) { if (b === tb) return true; b = m.body_parentid[b]; } return false; }; this.mountMeshes = (this.W.bodyGroups || []).filter(g => under(g.body)).map(g => g.mesh); }
    const was = this.mountMeshes.map(o => o.visible); for (const o of this.mountMeshes) o.visible = false;
    const tagVis = this.tags.map(t => t.mesh.visible); for (const t of this.tags) t.mesh.visible = true;
    const au = R.shadowMap.autoUpdate; R.shadowMap.autoUpdate = false;
    const tR = performance.now(), prevRT = R.getRenderTarget();
    try {
      R.setRenderTarget(this.rt);
      R.clear();
      R.render(this.W.scene, this.cam);
      const px = new Uint8Array(W * H * 4);
      if (R.readRenderTargetPixelsAsync && !this.syncRead)
        return R.readRenderTargetPixelsAsync(this.rt, 0, 0, W, H, px).then(() => px);
      R.readRenderTargetPixels(this.rt, 0, 0, W, H, px);
      return px;
    } finally {
      R.setRenderTarget(prevRT);
      R.shadowMap.autoUpdate = au;
      this.renderMs = (this.renderMs || 0) + performance.now() - tR;
      this.mountMeshes.forEach((o, i) => { o.visible = was[i]; });
      this.tags.forEach((t, i) => { t.mesh.visible = tagVis[i]; });
    }
  }

  // ---- detector output -> Limelight results
  tagResults(tags, q) {
    const W = q.W, H = q.H, fx = (W / 2) / Math.tan(HFOV * Math.PI / 360), fy = (H / 2) / Math.tan(VFOV * Math.PI / 360), out = [];
    for (const d of tags) {
      const t = this.tags.find(z => z.id === d.id);   // only the IDs on this field (other 36h11 IDs are not on the map)
      let area = 0; for (let i = 0; i < 4; i++) { const a = d.p[i], b = d.p[(i + 1) % 4]; area += a[0] * b[1] - b[0] * a[1]; }
      out.push({ id: d.id, cell: t ? t.cell : null, onMap: !!t, hamming: d.hamming, margin: d.margin, family: '36h11',
        tx: Math.atan((d.c[0] - W / 2) / fx) / D2R, ty: Math.atan((H / 2 - d.c[1]) / fy) / D2R, ta: Math.abs(area) / 2 / (W * H) * 100,
        cx: d.c[0], cy: d.c[1], corners: d.p.map(c => [c[0], c[1]]) });
    }
    return out;
  }
  neuralResults(dets, q) {
    const W = q.W, H = q.H, fx = (W / 2) / Math.tan(HFOV * Math.PI / 360), fy = (H / 2) / Math.tan(VFOV * Math.PI / 360), out = [];
    for (const d of dets) {
      if (!(d.score >= this.neural.threshold)) continue;
      const x = d.xmin * W, y = d.ymin * H, w = (d.xmax - d.xmin) * W, h = (d.ymax - d.ymin) * H, cx = x + w / 2, cy = y + h / 2;
      out.push({ label: d.label, classId: d.classId, score: d.score, x, y, w, h, tx: Math.atan((cx - W / 2) / fx) / D2R, ty: Math.atan((H / 2 - cy) / fy) / D2R, ta: Math.max(0, w * h) / (W * H) * 100 });
    }
    return out;
  }
  obsOf(q) {
    const obs = [];
    for (const f of q.fids) { const t = this.tags.find(z => z.id === f.id); if (!t || !t.map) continue; for (let k = 0; k < 4; k++) obs.push({ W: this.tagCorner(t, k), m: f.corners[k] }); }
    return obs;
  }
  // camera position solve with the camera's yaw given (psi, rad): x, y unknown; height and tilt from the mount
  solveXY(q, obs, psi) {
    const ax = camAxes(psi, TILT_DEG * D2R), cx = obs.reduce((a, o) => a + o.W[0], 0) / obs.length, cy = obs.reduce((a, o) => a + o.W[1], 0) / obs.length;
    const f0 = q.fids[0], sz = Math.hypot(f0.corners[1][0] - f0.corners[0][0], f0.corners[1][1] - f0.corners[0][1]), fx = (q.W / 2) / Math.tan(HFOV * Math.PI / 360), d0 = TAG_M * fx / Math.max(4, sz);
    const fh = Math.hypot(ax.F[0], ax.F[1]) || 1;
    const s = solve([cx - ax.F[0] / fh * d0 * 0.9, cy - ax.F[1] / fh * d0 * 0.9], (p) => ({ P: [p[0], p[1], CAM_H], ...ax }), obs, q.W, q.H);
    return { x: s.p[0], y: s.p[1], rms: s.rms };
  }
  // MegaTag2 as the 3A does it: robot yaw = what you sent (deg, 0 if nothing), camera = the static mount (turret 0)
  megaTag2(q) {
    const obs = this.obsOf(q); if (obs.length < 4) return null;
    const yawDeg = q.sentYaw ?? 0, mo = this.mountOffset(), h = yawDeg * D2R + Math.PI / 2;   // (robot forward direction, math angle)
    const s = this.solveXY(q, obs, h);
    const ox = mo.fwd * Math.cos(h) - mo.left * Math.sin(h), oy = mo.fwd * Math.sin(h) + mo.left * Math.cos(h);
    return { x: s.x - ox, y: s.y - oy, headingDeg: yawDeg, rmsPx: s.rms, nTags: q.fids.filter(f => f.onMap).length, tagIds: q.fids.map(f => f.id) };
  }
  // MegaTag1: camera position AND orientation from the tag corners alone (6 unknowns), then the robot through the static mount
  megaTag1(q) {
    const obs = this.obsOf(q); if (obs.length < 4) return null;
    // start: the camera yaw that best explains the corners with the mount's height and tilt (tried every 30 deg, and the last
    // answer), like a PnP solver that weighs both flips of a flat tag and keeps the better one
    const starts = []; for (let k = 0; k < 12; k++) starts.push(k * Math.PI / 6); if (this.mt1Prev && q.time - this.mt1Prev.t < 0.5) starts.push(this.mt1Prev.psi);
    let best = null; for (const ps of starts) { const xy0 = this.solveXY(q, obs, ps), s0 = solve([xy0.x, xy0.y, ps], (p) => ({ P: [p[0], p[1], CAM_H], ...camAxes(p[2], TILT_DEG * D2R) }), obs, q.W, q.H, 15); if (!best || s0.rms < best.rms) best = s0; }
    const psi0 = best.p[2], xy = { x: best.p[0], y: best.p[1] };
    const s = solve([xy.x, xy.y, CAM_H, psi0, TILT_DEG * D2R, 0], (p) => { const ax = camAxes(p[3], p[4], p[5]); return { P: [p[0], p[1], p[2]], ...ax }; }, obs, q.W, q.H, 20);
    const [x, y, , psi] = s.p; this.mt1Prev = { psi, t: q.time };
    const mo = this.mountOffset(), ox = mo.fwd * Math.cos(psi) - mo.left * Math.sin(psi), oy = mo.fwd * Math.sin(psi) + mo.left * Math.cos(psi);
    const hd = (((psi / D2R - 90) % 360) + 540) % 360 - 180;
    return { x: x - ox, y: y - oy, z: s.p[2], headingDeg: hd, rmsPx: s.rms, nTags: q.fids.filter(f => f.onMap).length, tagIds: q.fids.map(f => f.id) };
  }
  // the sim's AI shooter: like MegaTag2 but it knows the turret angle (turret encoder) and uses the Pinpoint's heading
  aiPose(q) {
    const obs = this.obsOf(q); if (obs.length < 4) return null;
    if (!q.ppPose) return null;   // (heading only from the Pinpoint, never the true pose)
    const hd = q.ppPose[2], psi = (hd + q.turretDeg) * D2R + Math.PI / 2, s = this.solveXY(q, obs, psi);   // (heading from the Pinpoint IMU, turret from its encoder)
    const tb = this.mt.turretBody, ch = this.mt.chassis;   // turret pivot -> robot centre (fixed CAD offset, turned by the heading)
    const mo = this.mountOffset(), h = hd * D2R + Math.PI / 2, pfwd = mo.fwd - CAM_FWD;
    const px = s.x - Math.cos(psi) * CAM_FWD, py = s.y - Math.sin(psi) * CAM_FWD;
    void tb; void ch;
    return { x: px - (pfwd * Math.cos(h) - mo.left * Math.sin(h)), y: py - (pfwd * Math.sin(h) + mo.left * Math.cos(h)), headingDeg: hd, rmsPx: s.rms, nTags: q.fids.length };
  }
  result(simTimeNow) {
    if (!this.running || this.last.time < 0) return null;
    return { ...this.last, stalenessMs: Math.max(0, (simTimeNow - this.last.arrived) * 1000), ageMs: (simTimeNow - this.last.time) * 1000 };
  }

  // ---- drawing: the PiP shows the last picture the camera took (what the detectors saw)
  renderView() {
    if (!this.on) return;
    const g = this.over.getContext('2d'), Wc = this.over.width, Hc = this.over.height, pv = this.preview;
    if (pv && !pv.drawn) {
      pv.drawn = true;
      if (!this.pvCanvas || this.pvCanvas.width !== pv.w) { this.pvCanvas = document.createElement('canvas'); this.pvCanvas.width = pv.w; this.pvCanvas.height = pv.h; }
      const pc = this.pvCanvas.getContext('2d'), img = pc.createImageData(pv.w, pv.h), D = img.data;
      if (pv.rgb) { for (let i = 0, j = 0; j < pv.rgb.length; i += 4, j += 3) { D[i] = pv.rgb[j]; D[i + 1] = pv.rgb[j + 1]; D[i + 2] = pv.rgb[j + 2]; D[i + 3] = 255; } }
      else { const w4 = pv.w * 4; for (let y = 0; y < pv.h; y++) D.set(pv.rgba.subarray((pv.h - 1 - y) * w4, (pv.h - y) * w4), y * w4); for (let i = 3; i < D.length; i += 4) D[i] = 255; }
      pc.putImageData(img, 0, 0);
    }
    g.clearRect(0, 0, Wc, Hc);
    if (this.pvCanvas) g.drawImage(this.pvCanvas, 0, 0, Wc, Hc);
    const res = this.last, sx = Wc / (res.W || IMG_W), sy = Hc / (res.H || IMG_H);
    g.lineWidth = 2; g.font = 'bold 12px "Courier New",monospace';
    for (const f of res.fids || []) {
      g.strokeStyle = '#2cff6a'; g.beginPath(); f.corners.forEach(([px, py], i) => { i ? g.lineTo(px * sx, py * sy) : g.moveTo(px * sx, py * sy); }); g.closePath(); g.stroke();
      g.fillStyle = '#2cff6a'; g.fillText(String(f.id), f.cx * sx - 6, Math.max(12, Math.min(...f.corners.map(c => c[1])) * sy - 3));
    }
    for (const b of res.neural || []) {
      g.strokeStyle = '#ff8a2c'; g.strokeRect(b.x * sx, b.y * sy, b.w * sx, b.h * sy); g.fillStyle = '#ff8a2c';
      g.fillText(b.label + ' ' + Math.round(b.score * 100) + '%', b.x * sx, Math.max(12, b.y * sy - 3));
    }
    g.strokeStyle = 'rgba(255,255,255,.5)'; g.beginPath(); g.moveTo(Wc / 2 - 8, Hc / 2); g.lineTo(Wc / 2 + 8, Hc / 2); g.moveTo(Wc / 2, Hc / 2 - 8); g.lineTo(Wc / 2, Hc / 2 + 8); g.stroke();
    const kind = this.pipeKind(), lat = res.time >= 0 ? ((res.arrived - res.time) * 1000).toFixed(0) : '-';
    let line2;
    if (kind === 'neural') { const n = (res.neural || []).length, b = (res.neural || [])[0]; line2 = '   ' + this.neural.name + '  ' + n + ' found' + (b ? '\ntx ' + b.tx.toFixed(1) + '  ty ' + b.ty.toFixed(1) + '  ' + b.label + ' ' + Math.round(b.score * 100) + '%' : '\nno target'); }
    else { const ids = (res.fids || []).map(f => f.id).join(','), best = (res.fids || []).slice().sort((a, b) => b.ta - a.ta)[0]; line2 = '   tags ' + (res.fids || []).length + (ids ? ' [' + ids + ']' : '') + (best ? '\ntx ' + best.tx.toFixed(1) + '  ty ' + best.ty.toFixed(1) + '  ta ' + best.ta.toFixed(2) + '%' : '\nno target'); }
    this.label.textContent = 'LIMELIGHT 3A  p' + this.pipeline + ' ' + (kind === 'neural' ? 'neural' : kind) + ' ' + this.fps().toFixed(0) + ' fps  lag ' + lat + ' ms' + (this.running ? '' : ' (stopped)') + '\n' + line2 + '   F7: details' + (this.status ? '\n' + this.status : '') + (this.aiLine ? '\n' + this.aiLine : '');
  }
  dispose() { this.over.remove(); this.label.remove(); this.panelEl.remove(); if (this.worker) this.worker.terminate(); }

  // ---- the FTC SDK side: hardwareMap.get(Limelight3A.class, "limelight") returns this (method names from the FTC SDK 10.x
  // Limelight3A / LLResult / LLResultTypes classes)
  device(name, $R = POSE_ONLY) {
    const self = this, IN = 39.3701;
    // the Java device polls the camera only after YOUR code calls start(). FTC SDK sample SensorLimelight3A.java: "Starts polling for data. If you
    // neglect to call start(), getLatestResult() will return null." (github.com/FIRST-Tech-Challenge/FtcRobotController, external/samples).
    // The camera itself keeps running (the PiP, and the pipeline it was on stays: it is kept on the Limelight, not reset by an OpMode).
    let polling = false, polled = null, polledAt = -1, updatedAt = -1, none = null;
    // the hub asks the camera pollHz times a second from start() on, whether the program reads the answer or not; the SDK stamps every answer with the time it came in
    const poll = () => { const t = self.d.time; if (t < polledAt) { polled = null; polledAt = updatedAt = -1; }
      if (!polling || (polledAt >= 0 && t - polledAt < 1 / self.pollHz - 1e-6)) return;
      polledAt = t; const r = self.result(t); if (r) { polled = result({ ...r, arrived: t }); updatedAt = t; } };
    const sinceUpdate = () => updatedAt < 0 || self.d.time < updatedAt ? 1e9 : Math.round((self.d.time - updatedAt) * 1000);
    self.javaPoll = poll;
    // the SDK's own Pose3D / Position / YawPitchRollAngles (LLResult.createPose3DRobot): metres and degrees; with no pose it is all zeros, never null
    const mkPose = (x, y, z, roll, pitch, yaw) => new $R.Pose3D(new $R.Position('METER', x, y, z, 0), new $R.YawPitchRollAngles('DEGREES', yaw, pitch, roll, 0));
    const pose3D = (b) => b ? mkPose(b.x, b.y, b.z || 0, 0, 0, b.headingDeg) : mkPose(0, 0, 0, 0, 0, 0), fromT = (M) => M ? mkPose(M.t[0], M.t[1], M.t[2], ...eulerDeg(M.R)) : pose3D(null);
    const noMethod = (cls) => (t, k) => { if (k in t) return t[k]; if (typeof k !== 'string' || k === 'then' || k === 'toJSON' || k.startsWith('__')) return undefined; throw new Error(cls + '.' + k + '() is not in the simulated Limelight API yet'); };
    const fid = (f, r) => new Proxy({
      getFiducialId: () => f.id, getFamily: () => f.family, getSkew: () => 0,
      getTargetXDegrees: () => f.tx, getTargetYDegrees: () => f.ty, getTargetArea: () => f.ta,
      getTargetXDegreesNoCrosshair: () => f.tx, getTargetYDegreesNoCrosshair: () => f.ty,
      getTargetXPixels: () => f.cx, getTargetYPixels: () => f.cy,
      getTargetCorners: () => f.corners.map(c => [c[0], c[1]]),
      getRobotPoseFieldSpace: () => pose3D(r.botposeMT1), getTargetPoseCameraSpace: () => fromT(tagPose(f, r)), getCameraPoseTargetSpace: () => fromT(invT(tagPose(f, r))), getTargetPoseRobotSpace: () => fromT(mulT(camInRobot(), tagPose(f, r))), getRobotPoseTargetSpace: () => fromT(invT(mulT(camInRobot(), tagPose(f, r)))),
    }, { get: noMethod('FiducialResult') });
    const det = (b) => new Proxy({ getClassName: () => b.label, getClassId: () => b.classId, getConfidence: () => b.score, getTargetXDegrees: () => b.tx, getTargetYDegrees: () => b.ty, getTargetArea: () => b.ta, getTargetXPixels: () => b.x + b.w / 2, getTargetYPixels: () => b.y + b.h / 2, getTargetXDegreesNoCrosshair: () => b.tx, getTargetYDegreesNoCrosshair: () => b.ty, getTargetCorners: () => [[b.x, b.y], [b.x + b.w, b.y], [b.x + b.w, b.y + b.h], [b.x, b.y + b.h]] }, { get: noMethod('DetectorResult') });
    const result = (r) => {
      const best = r.kind === 'neural' ? (r.neural || [])[0] : r.fids.slice().sort((a, b) => b.ta - a.ta)[0];
      const mt1 = r.botposeMT1, mt2 = r.botposeMT2;
      return new Proxy({
        isValid: () => r.valid, getStaleness: () => Math.max(0, Math.round((self.d.time - r.arrived) * 1000)), getPipelineIndex: () => r.pipeline, getPipelineType: () => r.kind === 'neural' ? 'pipe_neuraldetector' : 'pipe_fiducial',
        getTx: () => best ? best.tx : 0, getTy: () => best ? best.ty : 0, getTa: () => best ? best.ta : 0, getTxNC: () => best ? best.tx : 0, getTyNC: () => best ? best.ty : 0,
        getCaptureLatency: () => r.cl, getTargetingLatency: () => r.tl, getParseLatency: () => 0.1, getTimestamp: () => r.time * 1000, getControlHubTimeStamp: () => Math.round(r.arrived * 1000),
        getFiducialResults: () => r.fids.map(f => fid(f, r)), getDetectorResults: () => (r.neural || []).map(det),
        getClassifierResults: () => [], getBarcodeResults: () => [], getColorResults: () => [], getPythonOutput: () => new Array(32).fill(0), getFocusMetric: () => 0, getControlHubTimeStampNanos: () => Math.round(r.arrived * 1000) * 1000000,
        getBotpose: () => pose3D(mt1), getBotpose_MT2: () => pose3D(mt2),
        getBotposeTagCount: () => mt1 ? mt1.nTags : 0, getBotposeSpan: () => 0, getBotposeAvgDist: () => 0, getBotposeAvgArea: () => r.fids.length ? r.fids.reduce((a, f) => a + f.ta, 0) / r.fids.length : 0,
        getStddevMt1: () => [0, 0, 0, 0, 0, 0], getStddevMt2: () => [0, 0, 0, 0, 0, 0],
        toString: () => 'LLResult(valid=' + r.valid + ', tags=' + r.fids.length + ')',
      }, { get: noMethod('LLResult') });
    };
    const dev = {
      name, isConnected: () => sinceUpdate() <= 250, isRunning: () => polling, getConnectionInfo: () => 'simulated Limelight 3A',
      start() { polling = true; }, pause() { polling = false; }, stop() { polling = false; }, shutdown() { polling = false; }, close() { polling = false; },
      setPollRateHz(hz) { if (!polling) self.pollHz = 1000 / Math.trunc(1000 / Math.max(1, Math.min(250, Math.trunc(+hz) || 1))); }, getTimeSinceLastUpdate: sinceUpdate,
      pipelineSwitch(i) { const n = Math.trunc(+i || 0); if (n < 0 || n > 9) return false; self.pipeline = n; return true; }, reloadPipeline() { return true; },
      getLatestResult() {   // the hub asks the camera pollHz times a second; in between you get the last answer again
        poll(); const t = self.d.time;
        return polled || (none ||= result({ valid: false, fids: [], neural: [], pipeline: 0, kind: '', cl: 0, tl: 0, time: 0, arrived: t }));   // (never null: before the first answer it is an empty result, isValid() false; after stop() it is the last one)
      },
      getStatus() { return { getPipelineIndex: () => self.pipeline, getFps: () => self.fps(), getTemp: () => 40, getCpu: () => 20, getRam: () => 30, getName: () => name, getCid: () => 0, getHwType: () => 0, getFinalYaw: () => self.sentYaw ?? 0, getSnapshotMode: () => 0, getPipeImgCount: () => 1, getPipelineType: () => self.pipeKind() === 'neural' ? 'pipe_neuraldetector' : 'pipe_fiducial', toString: () => 'LLStatus(pipeline ' + self.pipeline + ')' }; },
      updateRobotOrientation(yaw) { const v = +yaw; if (!Number.isFinite(v)) return false; self.sentYaw = v; return true; },
      updatePythonInputs() { return true; }, getDeviceName: () => name, getManufacturer: () => 'LimelightVision', getVersion: () => 0, resetDeviceConfigurationForOpMode() {}, uploadPipeline: () => true, uploadFieldmap: () => true, uploadPython: () => true,
      captureSnapshot() { return true; }, deleteSnapshots() { return true; }, deleteSnapshot() { return true; },
    };
    return new Proxy(dev, { get: noMethod('Limelight3A') });
  }
}
