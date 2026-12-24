// Loads MuJoCo (WebAssembly), the packed meshes and the Drive CR scene. UNVERIFIED for real-robot use.
import loadMujoco from '../vendor/mujoco/mujoco.js';

async function getBytes(url, gz) {
  const r = await fetch(url);
  if (!r.ok) throw new Error(`could not fetch ${url}: ${r.status}`);
  let raw;
  if (url.endsWith('.b64.txt')) {                               // (the artifact host serves text only: the file is base64 of the gzip)
    // decoded in 4 MB pieces: one atob() of a 28 MB line keeps several full-size copies alive at once (too much for a phone)
    let t = (await r.text()).replace(/\s+/g, ''); const n = t.length, pad = t.endsWith('==') ? 2 : t.endsWith('=') ? 1 : 0;
    raw = new Uint8Array(n / 4 * 3 - pad); let o = 0;
    for (let i = 0; i < n; i += 4 * 1048576) { const bin = atob(t.slice(i, i + 4 * 1048576)); for (let k = 0; k < bin.length; k++) raw[o++] = bin.charCodeAt(k); }
    t = null;
  } else raw = new Uint8Array(await r.arrayBuffer());
  if (!gz || !(raw[0] === 0x1f && raw[1] === 0x8b)) return raw;      // (a server may already have unzipped it)
  if (typeof DecompressionStream === 'undefined') throw new Error('this browser has no DecompressionStream');
  const ds = new Blob([raw]).stream().pipeThrough(new DecompressionStream('gzip'));
  return new Uint8Array(await new Response(ds).arrayBuffer());
}

export async function loadAll(base, progress = () => {}) {
  progress('starting the physics engine', 0.02);
  const mj = await loadMujoco();
  progress('reading the robot and field meshes', 0.1);
  const [idxText, blob, xml, exact] = await Promise.all([
    fetch(base + 'meshes.json').then(r => r.text()),
    getBytes(base + 'meshes.bin.gz', true),
    fetch(base + 'cr_field.xml').then(r => r.text()),
    fetch(base + 'physics_exact.json').then(r => r.json()),
  ]);
  progress('unpacking', 0.4);
  const index = JSON.parse(idxText);
  for (const d of ['/w', '/w/model', '/w/assets', '/w/assets/meshes', '/w/assets/textures']) { try { mj.FS.mkdir(d); } catch (e) { /* exists */ } }
  for (const [name, off, len] of index) mj.FS.writeFile('/w/assets/meshes/' + name, blob.subarray(off, off + len));
  mj.FS.writeFile('/w/assets/textures/pretty_tiles.png', await getBytes(base + 'pretty_tiles.png', false));
  mj.FS.writeFile('/w/model/cr_field.xml', xml);
  progress('building the model (the first time takes a few seconds)', 0.55);
  await new Promise(r => setTimeout(r, 30));      // let the status paint
  const model = mj.MjModel.from_xml_path('/w/model/cr_field.xml');
  applyExact(mj, model, exact);
  const data = new mj.MjData(model);
  mj.mj_forward(model, data);
  progress('model ready', 0.9);
  return { mj, model, data, xml, exact };
}

// the app's own full-precision physics values (the xml keeps about 6 digits)
const WIDTH = { body_inertia: 3, body_iquat: 4, jnt_axis: 3, jnt_range: 2, geom_solref: 2, geom_size: 3, geom_pos: 3, geom_quat: 4,
  actuator_gainprm: 10, actuator_biasprm: 10, pair_solref: 2 };
const OBJ = { body_inertia: 'mjOBJ_BODY', body_iquat: 'mjOBJ_BODY', jnt_axis: 'mjOBJ_JOINT', jnt_range: 'mjOBJ_JOINT',
  geom_solref: 'mjOBJ_GEOM', geom_size: 'mjOBJ_GEOM', geom_pos: 'mjOBJ_GEOM', geom_quat: 'mjOBJ_GEOM',
  actuator_gainprm: 'mjOBJ_ACTUATOR', actuator_biasprm: 'mjOBJ_ACTUATOR' };

export function applyExact(mj, model, exact) {
  let n = 0;
  for (const [field, table] of Object.entries(exact.fields)) {
    const arr = model[field];
    if (!arr) continue;
    for (const [name, val] of Object.entries(table)) {
      if (field === 'dof_damping') {                      // 'dof:<joint>:<i>'
        const [, , i] = name.split(':');                  // the number is the DOF's own index
        arr[Number(i)] = val; n++;
        continue;
      }
      let id;
      if (name.startsWith('#')) id = Number(name.slice(1));
      else id = mj.mj_name2id(model, mj.mjtObj[OBJ[field]].value, name);
      if (id < 0) continue;
      const w = WIDTH[field] || 1;
      if (Array.isArray(val)) for (let k = 0; k < val.length; k++) arr[id * w + k] = val[k];
      else arr[id * w] = val;
      n++;
    }
  }
  return n;
}

// ---- the exact model (web_export_final): exact XML + exact collision meshes + the app's runtime changes, in INVENTORY.md order ----
// files: Map of 'assets/...' path -> Uint8Array. xml: text of cr_field_exact.xml. changes: parsed app_runtime_changes.json
export function buildExact(mj, files, xml, changes) {
  const made = new Set();
  const mk = d => { if (made.has(d)) return; made.add(d); try { mj.FS.mkdir(d); } catch (e) { /* exists */ } };
  const put = (p, bytes) => { const parts = p.split('/'); let cur = '/w'; mk(cur); for (let i = 0; i < parts.length - 1; i++) { cur += '/' + parts[i]; mk(cur); } mj.FS.writeFile('/w/' + p, bytes); };
  for (const [p, b] of files) put(p, b);
  mk('/w'); mk('/w/model'); mj.FS.writeFile('/w/model/cr_field_exact.xml', xml);
  const model = mj.MjModel.from_xml_path('/w/model/cr_field_exact.xml');
  const o = changes.opt; model.opt.timestep = o.timestep; model.opt.noslip_iterations = o.noslip_iterations; model.opt.enableflags = o.enableflags;
  const WID = { actuator_biasprm: 10, actuator_gainprm: 10, actuator_forcerange: 2, jnt_axis: 3, jnt_range: 2, jnt_solimp: 5, jnt_solref: 2,
    geom_friction: 3, geom_solimp: 5, geom_solref: 2, geom_fluid: 12, pair_friction: 5, pair_solimp: 5, pair_solref: 2, pair_solreffriction: 2 };
  let n = 0;
  for (const [field, table] of Object.entries(changes.arrays)) {
    const arr = model[field]; if (!arr) { console.warn('no model array', field); continue; }
    const w = WID[field] || 1;
    for (const [i, val] of Object.entries(table)) {
      const id = Number(i);
      if (Array.isArray(val)) for (let k = 0; k < val.length && k < w; k++) arr[id * w + k] = val[k]; else arr[id * w] = val;
      n++;
    }
  }
  const data = new mj.MjData(model);
  mj.mj_forward(model, data);
  return { mj, model, data, xml, nChanges: n };
}

// Two models from the same exact xml (the browser's WASM heap is 2 GB; the 1.45 M-face visuals plus 1,956 exact collision meshes together do not fit):
//  - the VISUAL model: real visible meshes, tiny stand-ins for the collision meshes (only used to draw)
//  - the PHYSICS model: exact collision meshes, tiny stand-ins for the visible meshes (visual geoms have density 0 and no contacts, so the
//    motion is the app's own; every geom keeps its index, so app_runtime_changes.json applies unchanged)
function tetra(sz) {
  const b = new Uint8Array(16 + 48 + 48), dv = new DataView(b.buffer);
  [4, 0, 0, 4].forEach((x, i) => dv.setInt32(4 * i, x, true));
  [0, 0, 0, sz, 0, 0, 0, sz, 0, 0, 0, sz].forEach((x, i) => dv.setFloat32(16 + 4 * i, x, true));
  [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3].forEach((x, i) => dv.setInt32(64 + 4 * i, x, true));
  return b;
}
export async function loadExactAll(base, progress = () => {}) {
  progress('starting the physics engine', 0.02);
  const mj = await loadMujoco();
  progress('reading the robot and field meshes', 0.1);
  const [visIdx, colIdx, xml, changes, vis, col, tex] = await Promise.all([
    fetch(base + 'vis.json').then(r => r.json()), fetch(base + colName + '.json').then(r => r.json()),
    fetch(base + 'cr_field_exact.json').then(r => r.json()).then(j => j.xml), fetch(base + 'app_runtime_changes.json').then(r => r.json()),
    getBytes(base + 'vis.bin.gz', true), getBytes(base + 'col.b64.txt', true), getBytes(base + 'pretty_tiles.png', false),
  ]);
  progress('unpacking', 0.45);
  const small = tetra(0.001), big = tetra(1);
  const mk = (idx, blob, real, stand) => idx.map(([name, off, len]) => ['assets/' + name, real ? blob.subarray(off, off + len) : stand]);
  const texFiles = [['assets/textures/pretty_tiles.png', tex]];
  progress('building the picture of the field', 0.55);
  await new Promise(r => setTimeout(r, 30));
  let L = buildExact(mj, new Map([...mk(visIdx, vis, true), ...mk(colIdx, col, false, big), ...texFiles]), xml, { opt: changes.opt, arrays: {} });
  L.visModel = L.model; L.visData = L.data;           // (kept until the scene is built)
  return { mj, xml, changes, visIdx, colIdx, vis, col, texFiles, L, progress, mk, small };
}
// second step: call after the World3D was built from L.visModel
export async function buildPhysics(S) {
  const { xml, changes, visIdx, colIdx, vis, col, texFiles, progress, mk, small } = S;
  S.L = null; S.mj = null;                                 // drop the picture model's engine (its memory is freed by the browser)
  const mj = await loadMujoco();
  progress('building the exact physics (the first time takes a few seconds)', 0.75);
  await new Promise(r => setTimeout(r, 30));
  const P = buildExact(mj, new Map([...mk(visIdx, vis, false, small), ...mk(colIdx, col, true), ...texFiles]), xml, changes);
  progress('model ready', 0.95);
  return P;
}

// The picture's geometry, baked once from MuJoCo's own compiled model (tools/bake: recentred meshes, geom frames, normals), so the page
// does not spend 30 s compiling 1.45 M triangles. Returns a model-shaped object that scene.js reads.
export async function loadBaked(base) {
  const [info, A, B] = await Promise.all([fetch(base + 'scene.json').then(r => r.json()), getBytes(base + 'scene_a.b64.txt', true), getBytes(base + 'scene_b.b64.txt', true)]);
  const { geoms, tab, nv, nf, nn } = info;
  const ba = A.buffer.slice(A.byteOffset, A.byteOffset + A.byteLength), bb = B.buffer.slice(B.byteOffset, B.byteOffset + B.byteLength);
  const Q = new Uint16Array(ba, 0, nv * 3), N8 = new Int8Array(ba, nv * 6, nn * 3), F = new Uint16Array(bb, 0, nf * 3);
  const V = new Float32Array(nv * 3), N = new Float32Array(nn * 3);
  const nmesh = Math.max(...tab.map(t => t[0])) + 1;
  const vertadr = new Int32Array(nmesh), vertnum = new Int32Array(nmesh), faceadr = new Int32Array(nmesh), facenum = new Int32Array(nmesh), normaladr = new Int32Array(nmesh), normalnum = new Int32Array(nmesh);
  for (const [d, ov, vn, of, fn, on, nnn, l0, l1, l2, h0, h1, h2] of tab) {
    vertadr[d] = ov; vertnum[d] = vn; faceadr[d] = of; facenum[d] = fn; normaladr[d] = on; normalnum[d] = nnn;
    const lo = [l0, l1, l2], r = [h0 - l0 || 1, h1 - l1 || 1, h2 - l2 || 1];
    for (let i = 0; i < vn; i++) for (let k = 0; k < 3; k++) V[3 * (ov + i) + k] = lo[k] + Q[3 * (ov + i) + k] / 65535 * r[k];
  }
  for (let i = 0; i < nn * 3; i++) N[i] = N8[i] / 127;
  const f = a => Float64Array.from(a);
  return { baked: true, ngeom: geoms.ngeom, geom_type: Int32Array.from(geoms.type), geom_group: Int32Array.from(geoms.group), geom_bodyid: Int32Array.from(geoms.bodyid),
    geom_dataid: Int32Array.from(geoms.dataid), matNames: geoms.matNames, geom_rgba: Float32Array.from(geoms.rgba), geom_size: f(geoms.size), geom_pos: f(geoms.pos), geom_quat: f(geoms.quat),
    mesh_vert: V, mesh_face: F, mesh_facenormal: F, mesh_normal: N, mesh_vertadr: vertadr, mesh_vertnum: vertnum, mesh_faceadr: faceadr, mesh_facenum: facenum,
    mesh_normaladr: normaladr, mesh_normalnum: normalnum };
}

// The page's loader: exact physics model (stand-in visible meshes, exact collision meshes, app_runtime_changes) + the baked picture geometry.
export async function loadExactFast(base, progress = () => {}, opts = {}) {
  progress('starting the physics engine', 0.02);
  const colName = opts.hull ? 'colhull' : 'col';   // colhull = each collision mesh cut down to its convex hull (MuJoCo collides meshes as convex hulls anyway)
  const pre = opts.hull && opts.precompiled !== false;
  // everything downloads at the same time; the compiled model's path needs no collision meshes or texture files
  const mjbP = pre ? getBytes(base + 'model_hull.mjb.b64.txt', true).catch(e => e) : null;
  const mjP = loadMujoco();
  progress('reading the robot and field', 0.1);
  const [xml, changes, baked] = await Promise.all([
    fetch(base + 'cr_field_exact.json').then(r => r.json()).then(j => j.xml), fetch(base + 'app_runtime_changes.json').then(r => r.json()), loadBaked(base)]);
  const mj = await mjP;
  const compileFiles = async () => Promise.all([fetch(base + 'vis.json').then(r => r.json()), fetch(base + colName + '.json').then(r => r.json()), getBytes(base + colName + '.b64.txt', true), getBytes(base + 'pretty_tiles.png', false)]);
  let visIdx, colIdx, col, tex;
  if (!pre) [visIdx, colIdx, col, tex] = await compileFiles();
  progress('building the exact physics (a few seconds)', 0.6);
  await new Promise(r => setTimeout(r, 30));
  const small = tetra(0.001);
  // (Dec 14, 2026; "it crashes on iPhone") fastest and smallest: the hull model ships already compiled (.mjb from this same MuJoCo
  // build, made by tools/getmjb.mjs from colhull + app_runtime_changes). No compile at all, so phones never need the compile's memory.
  if (opts.hull && opts.precompiled !== false) {
    try {
      progress('loading the compiled physics', 0.6);
      const bytes = await mjbP; if (bytes instanceof Error) throw bytes;
      try { mj.FS.mkdir('/w'); } catch (er) { /* exists */ }
      mj.FS.writeFile('/w/m.mjb', bytes);
      const model = mj.MjModel.from_binary_path('/w/m.mjb', new mj.MjVFS());
      mj.FS.unlink('/w/m.mjb');
      const data = new mj.MjData(model);
      mj.mj_forward(model, data);
      progress('model ready', 0.95);
      return { mj, model, data, xml, nChanges: 0, baked, changes, precompiled: true };
    } catch (e) {
      console.warn('precompiled model not usable, compiling instead', e);
      // a phone has no memory for the compile (about 1.8 GB): say so instead of crashing the tab
      if (opts.phone) throw new Error('The compiled physics file did not load (' + (e && e.message || e) + '). Reload the page; phones cannot build the physics themselves.');
    }
    [visIdx, colIdx, col, tex] = await compileFiles();
  }
  // (Dec 4, 2026) first choice: compile in a Web Worker and close it, so the compile's 1.8 GB never stays in this tab
  try {
    const list = [...visIdx.map(([n]) => ['assets/' + n, small.slice().buffer]), ...colIdx.map(([n, off, len]) => ['assets/' + n, col.slice(off, off + len).buffer]),
      ['assets/textures/pretty_tiles.png', tex.slice().buffer]];
    const bytes = await new Promise((resolve, reject) => {
      const w = new Worker(new URL('./compileworker.js', import.meta.url), { type: 'module' });
      const done = (f, v) => { try { w.terminate(); } catch (er) { /* gone */ } f(v); };
      const timer = setTimeout(() => done(reject, new Error('compile worker timed out')), 120000);
      w.onmessage = ev => { clearTimeout(timer); ev.data.ok ? done(resolve, ev.data.bytes) : done(reject, new Error(ev.data.error)); };
      w.onerror = ev => { clearTimeout(timer); done(reject, new Error('compile worker: ' + (ev.message || 'failed'))); };
      w.postMessage({ files: list, xml, changes }, list.map(x => x[1]));
    });
    if (globalThis.__keepMjb) globalThis.__mjb = bytes.slice();   // (build tool: save the compiled model so it can ship precompiled)
    try { mj.FS.mkdir('/w'); } catch (er) { /* exists */ }
    mj.FS.writeFile('/w/m.mjb', bytes);
    const model = mj.MjModel.from_binary_path('/w/m.mjb', new mj.MjVFS());
    mj.FS.unlink('/w/m.mjb');
    const data = new mj.MjData(model);
    mj.mj_forward(model, data);
    progress('model ready', 0.95);
    return { mj, model, data, xml, nChanges: 0, baked, changes };
  } catch (e) {
    console.warn('compile worker not available, compiling here instead', e);
  }
  const files = new Map([...visIdx.map(([n]) => ['assets/' + n, small]), ...colIdx.map(([n, off, len]) => ['assets/' + n, col.subarray(off, off + len)]),
    ['assets/textures/pretty_tiles.png', tex]]);
  let P = buildExact(mj, files, xml, changes);
  // The compile leaves the engine's 2 GB heap nearly full (it never shrinks). Save the compiled model, drop that engine,
  // and load the same model into a fresh engine: same physics (bit-identical), about a third of the memory.
  try {
    progress('slimming the engine to save memory', 0.8);
    P.mj.mj_saveModel(P.model, '/w/m.mjb', null);
    const bytes = new Uint8Array(P.mj.FS.readFile('/w/m.mjb'));
    P = null; files.clear();
    await new Promise(r => setTimeout(r, 50));
    const mj2 = await loadMujoco();
    try { mj2.FS.mkdir('/w'); } catch (e) { /* exists */ }
    mj2.FS.writeFile('/w/m.mjb', bytes);
    const model = mj2.MjModel.from_binary_path('/w/m.mjb', new mj2.MjVFS());
    mj2.FS.unlink('/w/m.mjb');
    const data = new mj2.MjData(model);
    mj2.mj_forward(model, data);
    progress('model ready', 0.95);
    return { mj: mj2, model, data, xml, nChanges: 0, baked, changes };
  } catch (e) {
    console.warn('slim step failed, keeping the first engine', e);
    if (P) { progress('model ready', 0.95); return { ...P, baked, changes }; }
    throw e;
  }
}
