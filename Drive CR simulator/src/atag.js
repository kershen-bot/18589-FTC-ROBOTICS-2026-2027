// The real AprilTag detector (AprilRobotics apriltag, BSD-2, git 8948f95, tag36h11, compiled to WebAssembly for this sim:
// vendor/apriltag/apriltag.wasm, source wrapper in tools/apriltag_wrap.c). The simulated Limelight 3A runs it on the pixels of
// the picture its camera renders, so a tag that is blocked, too small, blurred or too dark is simply not found, like on the robot.
let inst = null;
export async function loadAprilTag(url) {
  const r = await fetch(url); if (!r.ok) throw new Error('could not fetch the AprilTag detector: ' + r.status);
  const bytes = await r.arrayBuffer();
  let mem = null;
  const enosys = () => 52;
  const wasi = new Proxy({
    fd_write: (fd, iovs, n, nw) => { const v = new DataView(mem.buffer); let t = 0; for (let i = 0; i < n; i++) t += v.getUint32(iovs + 8 * i + 4, true); v.setUint32(nw, t, true); return 0; },
    clock_time_get: (id, prec, out) => { new DataView(mem.buffer).setBigUint64(out, 0n, true); return 0; },   // (the detector's own timing; fixed so results never depend on the clock)
    random_get: (p, n) => { new Uint8Array(mem.buffer, p, n).fill(0); return 0; },
    environ_sizes_get: (a, b) => { const v = new DataView(mem.buffer); v.setUint32(a, 0, true); v.setUint32(b, 0, true); return 0; },
    environ_get: () => 0, args_sizes_get: (a, b) => { const v = new DataView(mem.buffer); v.setUint32(a, 0, true); v.setUint32(b, 0, true); return 0; }, args_get: () => 0,
    proc_exit: (c) => { throw new Error('apriltag exit ' + c); }, fd_prestat_get: () => 8, fd_close: () => 0, fd_seek: () => 0, fd_fdstat_get: () => 0,
  }, { get: (t, k) => t[k] || enosys });
  const { instance } = await WebAssembly.instantiate(bytes, { wasi_snapshot_preview1: wasi });
  mem = instance.exports.memory;
  if (instance.exports._initialize) instance.exports._initialize();
  inst = instance.exports;
  return inst;
}
// Limelight AprilTag pipeline settings (Limelight defaults as far as known: decimation ("detector downscale") 2, no blur, edges refined)
export function initAprilTag(decimate = 2, sigma = 0, refine = 1) { inst.at_init(decimate, sigma, refine); }
// gray: Uint8Array w*h. Returns [{ id, hamming, margin, c:[x,y], p:[[x,y] x4] }] in pixel coordinates (corner order of the library:
// counter-clockwise around the tag starting at the tag's (-1,+1) corner in its own code frame).
export function detectAprilTags(gray, w, h) {
  const ptr = inst.at_image(w, h);
  new Uint8Array(inst.memory.buffer, ptr, w * h).set(gray);
  const n = inst.at_detect(), o = new Float64Array(inst.memory.buffer, inst.at_out(), 64 * 14), out = [];
  for (let i = 0; i < n; i++) { const b = 14 * i; out.push({ id: o[b], hamming: o[b + 1], margin: o[b + 2], c: [o[b + 3], o[b + 4]], p: [[o[b + 5], o[b + 6]], [o[b + 7], o[b + 8]], [o[b + 9], o[b + 10]], [o[b + 11], o[b + 12]]] }); }
  return out;
}
export const aprilTagReady = () => !!inst;
