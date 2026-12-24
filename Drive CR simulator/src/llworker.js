// Drive CR: the simulated Limelight 3A's "brain", in its own thread. It gets the picture the camera rendered (RGBA, 640x480),
// makes it look like the sensor's (motion blur along the image motion, sensor noise), and runs the SAME detectors the real
// camera runs on it:
//   - AprilTag pipeline: the AprilTag library (AprilRobotics, tag36h11) on the grey picture.
//   - Neural pipeline: the .tflite you would upload to the 3A (default RepLiteDet-S0, full INT8, 320x320 uint8 input) run by
//     LiteRT (TFLite) on the picture squeezed to the model's input size.
// Nothing here looks at the 3D scene: only pixels go in, so whatever blocks the view, blurs it or is too small is not found.
// (a classic worker, not a module worker: LiteRT's WebAssembly loader uses importScripts, which module workers do not allow)
let loadAprilTag, initAprilTag, detectAprilTags;

let atDec = null, nn = null, nnInfo = null, LR = null, busy = Promise.resolve();
const rnd = (seed) => { let s = seed >>> 0; const u = () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; }; return () => { let a = 0; while (a === 0) a = u(); return Math.sqrt(-2 * Math.log(a)) * Math.cos(2 * Math.PI * u()); }; };

// Gaussian noise from a fixed table (65536 N(0,1) samples made once) indexed by a seeded fast generator: the same picture noise for the
// same frame seed, without ~1 million log/cos calls per frame (2026-12-15 speed-up; it was most of the detector thread's time).
const GN = (() => { const g = rnd(12345), t = new Float32Array(65536); for (let i = 0; i < t.length; i++) t[i] = g(); return t; })();
const xs = (seed) => { let s = (seed >>> 0) || 1; return () => { s ^= s << 13; s ^= s >>> 17; s ^= s << 5; return (s >>> 0) & 65535; }; };
let BUF = {};   // reused work buffers (no per-frame garbage: 50 frames a second of 3-7 MB arrays made the browser's memory balloon)
const buf = (k, T, n) => (BUF[k] && BUF[k].length === n ? BUF[k] : (BUF[k] = new T(n)));
// RGBA from WebGL (rows bottom-up) -> RGB top-down with motion blur and sensor noise. noise = 1-sigma in 0..255 units.
function sensor(rgba, w, h, blurPx, dir, noise, seed) {
  const rgb = new Uint8Array(w * h * 3), n = Math.min(24, Math.round(blurPx)), g = xs(seed);
  if (n < 1) {   // no blur: flip + noise straight into bytes
    for (let y = 0, o = 0; y < h; y++) { const sy = h - 1 - y; for (let x = 0; x < w; x++, o += 3) { const i = (sy * w + x) * 4;
      for (let c = 0; c < 3; c++) { const v = rgba[i + c] + noise * GN[g()]; rgb[o + c] = v < 0 ? 0 : v > 255 ? 255 : (v + 0.5) | 0; } } }
    return rgb;
  }
  // A box blur along the direction the image moved during the exposure. The sample positions depend only on x (or y) and k, so they
  // are worked out once per picture instead of once per pixel (tests/test_sensor.mjs: the same bytes as the plain per-pixel form).
  const dx = dir[0], dy = dir[1], T = n + 1, sxs = buf('sx', Int32Array, w * 25), sys = buf('sy', Int32Array, h * 25);
  for (let k = 0; k <= n; k++) {
    const f = k / n - 0.5;
    for (let x = 0; x < w; x++) sxs[x * T + k] = 4 * Math.min(w - 1, Math.max(0, Math.round(x + dx * f * blurPx)));
    for (let y = 0; y < h; y++) sys[y * T + k] = 4 * w * (h - 1 - Math.min(h - 1, Math.max(0, Math.round(y + dy * f * blurPx))));   // (rgba rows are bottom-up)
  }
  for (let y = 0, o = 0; y < h; y++) for (let x = 0; x < w; x++, o += 3) {
    let r = 0, gg = 0, b = 0;
    for (let k = 0, px = x * T, py = y * T; k < T; k++) { const i = sys[py + k] + sxs[px + k]; r += rgba[i]; gg += rgba[i + 1]; b += rgba[i + 2]; }
    let v = r / T + noise * GN[g()]; rgb[o] = v < 0 ? 0 : v > 255 ? 255 : (v + 0.5) | 0;
    v = gg / T + noise * GN[g()]; rgb[o + 1] = v < 0 ? 0 : v > 255 ? 255 : (v + 0.5) | 0;
    v = b / T + noise * GN[g()]; rgb[o + 2] = v < 0 ? 0 : v > 255 ? 255 : (v + 0.5) | 0;
  }
  return rgb;
}
// The same sensor model compiled to WebAssembly SIMD (tools/sensor/sensor.c, Wed, Dec 16, 2026): same bytes, several times quicker.
// sensor() above stays as the reference and as the fallback where WebAssembly SIMD is missing.
let WS;   // undefined: not tried yet; null: not available
function sensorModule() {
  if (WS !== undefined) return WS;
  try {
    if (!self.SENSOR_WASM_B64) importScripts('./sensor_wasm.js');
    const bin = atob(self.SENSOR_WASM_B64), u = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
    WS = new WebAssembly.Instance(new WebAssembly.Module(u)).exports;
  } catch (e) { WS = null; }
  return WS;
}
function sensorFast(rgba, w, h, blurPx, dir, noise, seed) {
  const M = sensorModule(); if (!M) return sensor(rgba, w, h, blurPx, dir, noise, seed);
  const n = Math.min(24, Math.round(blurPx)), px = w * h;
  const base = (M.__heap_base.value + 15) & ~15, gnAt = base, inAt = gnAt + GN.byteLength, outAt = inAt + px * 4, sxAt = outAt + px * 3 + (16 - px * 3 % 16) % 16, syAt = sxAt + w * 25 * 4, end = syAt + h * 25 * 4;
  if (M.memory.buffer.byteLength < end) M.memory.grow(Math.ceil((end - M.memory.buffer.byteLength) / 65536));
  const mem = M.memory.buffer;
  new Float32Array(mem, gnAt, GN.length).set(GN);
  new Uint8Array(mem, inAt, px * 4).set(rgba);
  if (n < 1) M.sensor_plain(inAt, outAt, w, h, noise, seed >>> 0, gnAt);
  else {
    const dx = dir[0], dy = dir[1], T = n + 1, sxs = new Int32Array(mem, sxAt, w * T), sys = new Int32Array(mem, syAt, h * T);
    for (let k = 0; k <= n; k++) {
      const f = k / n - 0.5;
      for (let x = 0; x < w; x++) sxs[x * T + k] = 4 * Math.min(w - 1, Math.max(0, Math.round(x + dx * f * blurPx)));
      for (let y = 0; y < h; y++) sys[y * T + k] = 4 * w * (h - 1 - Math.min(h - 1, Math.max(0, Math.round(y + dy * f * blurPx))));
    }
    M.sensor_blur(inAt, outAt, w, h, sxAt, syAt, T, noise, seed >>> 0, gnAt);
  }
  return new Uint8Array(mem, outAt, px * 3).slice();   // (a copy of its own: the preview picture is handed to the page)
}
function gray(rgb, w, h) { const g = buf('g', Uint8Array, w * h); for (let i = 0, j = 0; i < g.length; i++, j += 3) g[i] = (rgb[j] * 77 + rgb[j + 1] * 150 + rgb[j + 2] * 29) >> 8; return g; }
function resize(rgb, w, h, W, H) {   // bilinear, whole picture squeezed to the model's input (aspect not kept)
  const out = new Uint8Array(W * H * 3);
  for (let y = 0; y < H; y++) { const fy = Math.max(0, (y + 0.5) * h / H - 0.5), y0 = Math.floor(fy), y1 = Math.min(h - 1, y0 + 1), ty = fy - y0;
    for (let x = 0; x < W; x++) { const fx = Math.max(0, (x + 0.5) * w / W - 0.5), x0 = Math.floor(fx), x1 = Math.min(w - 1, x0 + 1), tx = fx - x0;
      for (let c = 0; c < 3; c++) { const a = rgb[(y0 * w + x0) * 3 + c], b = rgb[(y0 * w + x1) * 3 + c], d = rgb[(y1 * w + x0) * 3 + c], e = rgb[(y1 * w + x1) * 3 + c];
        out[(y * W + x) * 3 + c] = Math.round((a * (1 - tx) + b * tx) * (1 - ty) + (d * (1 - tx) + e * tx) * ty); } } }
  return out;
}

async function fetchModel(url) {   // (the artifact host serves text only: binaries ship as base64 .txt)
  const r = await fetch(url); if (!r.ok) throw new Error('could not fetch ' + url + ': ' + r.status);
  if (!/\.b64\.txt$/.test(url)) return new Uint8Array(await r.arrayBuffer());
  const s = (await r.text()).replace(/\s+/g, ''), bin = atob(s), u = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) u[i] = bin.charCodeAt(i);
  return u;
}
async function initNN(litertDir, modelUrl, labelsUrl) {
  if (!LR) { LR = await import(litertDir + 'litert.js'); self.Module = { locateFile: (p) => litertDir + p }; await LR.loadLiteRt(litertDir); }   // (in a worker the wasm would be looked for next to this script)
  nn = await LR.loadAndCompile(await fetchModel(modelUrl), { accelerator: 'wasm' });
  const det = nn.getInputDetails ? nn.getInputDetails()[0] : null, shape = det ? Object.values(det.shape) : [1, 320, 320, 3];
  const labels = labelsUrl ? (await (await fetch(labelsUrl)).text()).split(/\r?\n/).map(s => s.trim()).filter(Boolean) : ['object'];
  nnInfo = { h: shape[1], w: shape[2], dtype: det ? det.dtype : 'uint8', labels, outputs: nn.getOutputDetails ? nn.getOutputDetails().map(o => ({ name: o.name, shape: Object.values(o.shape) })) : [] };
  return nnInfo;
}
async function runNN(rgb, w, h) {
  const x = resize(rgb, w, h, nnInfo.w, nnInfo.h);
  const t = new LR.Tensor(x, [1, nnInfo.h, nnInfo.w, 3]);
  const t0 = performance.now(); const outs = await nn.run(t); const ms = performance.now() - t0; t.delete();
  const arr = []; for (const o of outs) { const a = await o.moveTo('wasm'); arr.push(Float32Array.from(a.toTypedArray())); a.delete(); }
  // TFLite_Detection_PostProcess outputs: boxes [1,N,4] (ymin, xmin, ymax, xmax, 0..1), classes [1,N], scores [1,N], count [1]
  const byShape = s => arr[nnInfo.outputs.findIndex(o => o.shape.length === s)];
  const boxes = arr[nnInfo.outputs.findIndex(o => o.shape.length === 3)], count = arr[nnInfo.outputs.findIndex(o => o.shape.length === 1)];
  const two = nnInfo.outputs.map((o, i) => o.shape.length === 2 ? i : -1).filter(i => i >= 0);
  // scores are in 0..1 and sorted high to low; classes are whole numbers: tell them apart by content
  let scores = arr[two[0]], classes = arr[two[1]];
  const isInt = a => a.every(v => Math.abs(v - Math.round(v)) < 1e-6);
  if (isInt(scores) && !isInt(classes)) [scores, classes] = [classes, scores];
  const n = Math.round(count ? count[0] : scores.length), dets = [];
  for (let i = 0; i < n; i++) dets.push({ ymin: boxes[4 * i], xmin: boxes[4 * i + 1], ymax: boxes[4 * i + 2], xmax: boxes[4 * i + 3], score: scores[i], classId: Math.round(classes[i]), label: nnInfo.labels[Math.round(classes[i])] || String(Math.round(classes[i])) });
  void byShape;
  return { dets, ms };
}

// every message is handled in arrival order (the detector must be ready before the first frame is looked at)
self.onmessage = (ev) => {
  const m = ev.data;
  busy = busy.then(async () => {
    if (m.type === 'init') {
      ({ loadAprilTag, initAprilTag, detectAprilTags } = await import(m.atagJs));
      await loadAprilTag(m.atUrl); atDec = m.decimate ?? 2; initAprilTag(atDec, 0, 1);
      self.postMessage({ type: 'init', ok: true });
    } else if (m.type === 'initNN') {
      const info = await initNN(m.litertDir, m.modelUrl, m.labelsUrl);
      self.postMessage({ type: 'initNN', ok: true, info });
    } else if (m.type === 'frame') {
      const rgb = sensorFast(new Uint8Array(m.rgba), m.w, m.h, m.blurPx, m.dir, m.noise, m.seed);
      const res = { type: 'frame', id: m.id, kind: m.kind, w: m.w, h: m.h };
      const t0 = performance.now();
      if (m.kind === 'neural') { if (!nn) throw new Error('no neural model loaded'); const r = await runNN(rgb, m.w, m.h); res.dets = r.dets; }
      else if (m.runTags) { if (m.decimate && m.decimate !== atDec) { atDec = m.decimate; initAprilTag(atDec, 0, 1); } res.tags = detectAprilTags(gray(rgb, m.w, m.h), m.w, m.h); }
      else res.tags = [];
      res.ms = performance.now() - t0;
      if (m.wantPreview) res.preview = rgb.buffer;
      self.postMessage(res, res.preview ? [res.preview] : []);
    }
  }).catch(e => self.postMessage({ type: m.type, id: m.id, ok: false, error: String(e && e.message || e) }));
};
