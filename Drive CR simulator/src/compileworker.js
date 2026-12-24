// Drive CR browser copy: compiles the exact physics model in a Web Worker and sends back the compiled model (.mjb bytes).
// (Fri, Dec 4, 2026; "it used up too much memory and crashed my tab") MuJoCo's compile of the 1,956 exact collision meshes grows
// its WebAssembly memory to about 1.8 GB, and that memory never shrinks while its engine lives. Done here, the worker is then
// closed, which frees all of it at once; the game loads the same compiled model (bit-identical) into a small engine.
import loadMujoco from '../vendor/mujoco/mujoco.js';
import { buildExact } from './loader.js';
self.onmessage = async (e) => {
  try {
    const { files, xml, changes } = e.data;
    const mj = await loadMujoco();
    const P = buildExact(mj, new Map(files.map(([p, b]) => [p, new Uint8Array(b)])), xml, changes);
    mj.mj_saveModel(P.model, '/w/m.mjb', null);
    const bytes = new Uint8Array(mj.FS.readFile('/w/m.mjb'));
    self.postMessage({ ok: true, bytes }, [bytes.buffer]);
  } catch (err) {
    self.postMessage({ ok: false, error: String(err && err.stack ? err.stack : err) });
  }
};
