import { BugReporter, logEvent } from './bugreport.js';   // (first: it starts collecting the logs a bug report sends)
import * as THREE from '../vendor/three/three.module.js';
import { loadExactFast } from './loader.js';
import { World3D, parseVisuals } from './scene.js';
import { Match } from './sim.js';
import { CamRig, KeyInputs, Hud } from './app.js';
import { UI } from './ui.js';
import { Recorder, Telemetry } from './tools.js';
import { JavaRunner } from './javarun.js';
import { CodeScreen } from './codescreen.js';
import { DriveLog, ReviewScreen } from './review.js';
import { LimelightSim } from './limelight.js';
import { TouchControls } from './touch.js';
import { RealCompare, parseLog } from './realcompare.js';
import { SimClock } from './simclock.js';
import { MatchFlow } from './match.js';
import { storedObject } from './profile.js';

const q = new URLSearchParams(location.search);
const lm = document.getElementById('lm'), t0 = performance.now();
const L = await loadExactFast('./dist2/', (t) => { lm.textContent = t + '  ' + ((performance.now() - t0) / 1000).toFixed(0) + ' s'; }, { hull: q.get('col') !== 'full', phone: /iPhone|iPad|iPod|Android/.test(navigator.userAgent) || (navigator.maxTouchPoints > 1 && /Macintosh/.test(navigator.userAgent)) });
const J = async n => (await fetch('./dist/' + n)).json();
const [robot, tuning, profile, shotTable, launchTable, stacks, K, robotProfile] = await Promise.all(['robot.json', 'tuning.json', 'profile.json', 'shot_table.json', 'launch_table.json', 'flower_stacks.json', 'shot_k.json', 'robot_profile.json'].map(J));
const OV = storedObject('drivecr_over');
let undoBtn = null;
if (Object.keys(OV).length) {   // a saved robot file that stops the simulator from starting must not lock anyone out
  undoBtn = document.createElement('button'); undoBtn.textContent = 'Undo my robot file changes';
  Object.assign(undoBtn.style, { position: 'fixed', left: '50%', bottom: '24px', transform: 'translateX(-50%)', zIndex: 99, padding: '10px 16px', borderRadius: '8px', border: '1px solid #52c59c', background: '#2f6f5a', color: '#fff', font: 'bold 14px system-ui,sans-serif', cursor: 'pointer' });
  undoBtn.onclick = () => { try { localStorage.removeItem('drivecr_over'); } catch (e) { /* no storage */ } location.reload(); };
  document.body.appendChild(undoBtn);
}
const baseData = JSON.parse(JSON.stringify({ robot, tuning, profile, robot_profile: robotProfile }));
for (const [k, v] of [['robot', robot], ['tuning', tuning], ['profile', profile], ['robot_profile', robotProfile]]) if (OV[k] && typeof OV[k] === 'object') Object.assign(v, OV[k]);   // (robot_profile: the whole edited file; its params object replaces the shipped one)
const mt = new Match(L, { robot, tuning, profile, shotTable, launchTable, stacks, K, robotProfile }, { practice: q.get('match') === null, floorStart: ({ true: true, false: false })[q.get('floor')] ?? 'teleop' });
const vis = parseVisuals(L.xml);
const W = new World3D(L.mj, L.baked, vis, { shadows: q.get('shadows') !== '0' });
W.model = L.model;
W.loadFloorTexture('./dist/pretty_tiles.jpg');
W.ambient.intensity *= +(q.get('amb') ?? 0.8); W.head.intensity *= +(q.get('head') ?? 0.75); for (const l of W.lights) l.light.intensity *= +(q.get('key') ?? 1);
const cv = document.getElementById('c');
const r = new THREE.WebGLRenderer({ canvas: cv, antialias: true, powerPreference: 'high-performance', preserveDrawingBuffer: true });
r.outputColorSpace = THREE.LinearSRGBColorSpace; r.shadowMap.enabled = true; r.shadowMap.type = THREE.BasicShadowMap;   // (hard, stepped shadow edges like the app's)
const cam = new THREE.PerspectiveCamera(65, 1, 0.005, 60);
const hud = new Hud(document.getElementById('hud'));
const ll = new LimelightSim(W, mt);
const rc = new RealCompare(mt);
// Only the loaded OpMode can command the launcher.
mt.shootTick = () => {};
const cmpIn = document.createElement('input'); cmpIn.type = 'file'; cmpIn.accept = '.csv,text/csv'; cmpIn.style.display = 'none'; document.body.appendChild(cmpIn);
cmpIn.addEventListener('change', async () => { const f = cmpIn.files && cmpIn.files[0]; cmpIn.value = ''; if (!f) return; if (java.running || !['off', 'end'].includes(match.phase)) { mt.message = 'Press STOP first: a robot log can only be replayed when no program or match is running.'; return; } try { const log = parseLog(await f.text()); if (java.running || !['off', 'end'].includes(match.phase)) { mt.message = 'A program was started: the robot log was not replayed.'; return; } rc.start(log); } catch (e) { mt.message = 'Could not read that log: ' + e.message; } });
addEventListener('keydown', e => { if (e.code === 'F10' && !e.repeat) { cmpIn.click(); e.preventDefault(); } });
const cmpBox = document.createElement('div');
Object.assign(cmpBox.style, { position: 'fixed', right: '12px', top: '90px', zIndex: 7, display: 'none', maxWidth: '560px', background: 'rgba(14,16,18,.94)', color: '#e6e8ea', font: '12px "Courier New",monospace', padding: '10px 14px', borderRadius: '8px', border: '1px solid #4a525c', whiteSpace: 'pre-wrap' });
document.body.appendChild(cmpBox);
function showCompare() {
  const r = rc.report; if (!r) return;
  cmpBox.innerHTML = '<b style="color:#ffcf4a">Real robot vs sim (same commands)</b>  <a href="#" id=cmpx style="color:#9cf">close</a>  <a href="#" id=cmpd style="color:#9cf">copy / download CSV</a>\n' + r.lines.map(l => l.replace(/</g, '&lt;')).join('\n');
  cmpBox.style.display = 'block';
  cmpBox.querySelector('#cmpx').onclick = (e) => { e.preventDefault(); cmpBox.style.display = 'none'; };
  cmpBox.querySelector('#cmpd').onclick = (e) => { e.preventDefault(); try { navigator.clipboard.writeText(rc.csv()).then(() => { mt.message = 'CSV copied: paste it into a spreadsheet or a text file.'; }, () => {}); } catch (er) { /* no clipboard: the download below */ } const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([rc.csv()], { type: 'text/csv' })); a.download = 'real_vs_sim.csv'; a.click(); };
}
{ const adv = mt.advance.bind(mt); mt.advance = (sec, c, maxSteps) => { if (adv(sec, c, maxSteps) === false) return false; try { ll.step(); } catch (e) { /* drawn later */ } rc.record(); }; }   // the Limelight runs on SIM time, after every 10 ms of physics
const rig = new CamRig(W, mt.chassis, 45);
const keys = new KeyInputs();
const state = { hud: 'corner', paused: false, help: null, focus: true };
function size() { const w = innerWidth, h = innerHeight, dpr = Math.min(devicePixelRatio || 1, 2); r.setPixelRatio(dpr * (window.__gfxRes ?? 1)); r.setSize(w, h); cam.aspect = w / h; hud.resize(w, h, dpr); }
addEventListener('resize', size); size();
const rec = new Recorder(L.model), tele = new Telemetry();
const gfx = { shadows: q.get('shadows') !== '0', res: +(q.get('res') || 1 / Math.min(devicePixelRatio || 1, 2)), slow: 1 };
try { const sv = JSON.parse(localStorage.getItem('drivecr_gfx') || 'null'); if (sv && q.get('shadows') === null) { gfx.shadows = sv.shadows; gfx.res = sv.res; } } catch (e) { /* no storage */ }
// phones and tablets (iPhone tabs have far less memory and GPU): shadows off and fewer pixels, unless the user already chose
const phone = /iPhone|iPad|iPod|Android/.test(navigator.userAgent) || (navigator.maxTouchPoints > 1 && /Macintosh/.test(navigator.userAgent));
try { if (phone && !localStorage.getItem('drivecr_gfx') && q.get('shadows') === null && q.get('res') === null) { gfx.shadows = false; gfx.res = 0.6; } } catch (e) { if (phone) { gfx.shadows = false; gfx.res = 0.6; } }
const replay = { on: false, k: 0, playing: true, speed: 1, bar: null };
const saveGfx = () => { try { localStorage.setItem('drivecr_gfx', JSON.stringify({ shadows: gfx.shadows, res: gfx.res })); } catch (e) { /* no storage */ } };
function applyGfx() {
  window.__gfxRes = gfx.res;
  for (const l of W.lights) l.light.castShadow = gfx.shadows && l.L.cast;
  r.shadowMap.enabled = gfx.shadows; W.scene.traverse(o => { if (o.material) o.material.needsUpdate = true; });
  size();
}
const hooks = {
  restart: () => { mt.reset(); rec.clear(); },
  note: (t) => { mt.message = t; },
  state: () => ({ paused: state.paused, mode: mt.practice ? 'practice' : 'match', floor: String(mt.floorStart), physics: mt.physicsMode, wedge: mt.wedgePresetNow(), cam: rig.k,
    telemetry: tele.on, replayLen: rec.length / 30, hud: state.hud, slow: gfx.slow, shadows: gfx.shadows, res: gfx.res }),
  act: (n, v) => {
    if (n === 'pause') state.paused = !state.paused;
    else if (n === 'mode') { if (v === 'match') match.startMatch(); else { mt.setPractice(true); mt.reset(); rec.clear(); } }
    else if (n === 'floor') { mt.floorStart = { teleop: true, true: false, false: 'teleop' }[String(mt.floorStart)]; mt.reset(); rec.clear(); }
    else if (n === 'cam') rig.set(v, L.data);
    else if (n === 'telemetry') tele.toggle();
    else if (n === 'hud') state.hud = { corner: 'off', off: 'corner' }[state.hud];
    else if (n === 'slow') gfx.slow = v;
    else if (n === 'shadows') { gfx.shadows = !gfx.shadows; saveGfx(); applyGfx(); }
    else if (n === 'res') { gfx.res = v; saveGfx(); applyGfx(); }
    else if (n === 'copy') { const [x, y, h] = mt.pose(), c = mt.bluePoints()[1], p = mt.officialScore().total; const t = `t=${mt.time.toFixed(2)} pose=(${x.toFixed(3)}, ${y.toFixed(3)}, ${h.toFixed(1)}) shooter=${mt.shooterRpm().toFixed(0)} rpm score=${p} pts, ${c} in CELL`; try { navigator.clipboard.writeText(t).then(() => { mt.message = 'Copied: ' + t; }, () => { mt.message = t; }); } catch (e) { mt.message = t; } }
    else if (n === 'replay') startReplay();
    else if (n === 'compare') cmpIn.click(); else if (n === 'bug') bugs.open();
  },
  openCode: () => { ui.close(); codeUI.show(); },
  openReview: () => { ui.close(); rev.show(0); },
  pickDriver: () => { ui.close(); rev.askDriver(); },
  driverName: () => dlog.driver,
  onClose: () => {},
};
const ui = new UI(mt, hooks);
const java = new JavaRunner(mt), codeUI = new CodeScreen(java, baseData, mt); java.ll = ll; window.__codeUI = codeUI;
const match = new MatchFlow({ mt, java, codeUI, onReset: () => { try { rec.clear(); } catch (e) { /* not yet */ } } }); window.__match = match;
codeUI.station = match;
{ const r0 = mt.reset.bind(mt); mt.reset = (...a) => { if (rc.active) { rc.active = false; mt.codeMode = false; } const r = r0(...a); ll.resetQueue(); match.externalReset(); return r; }; }
const dlog = new DriveLog(mt), rev = new ReviewScreen(dlog, mt);
const uiOpen = () => ui.open || codeUI.open || rev.shown;
{ const _reset = mt.reset.bind(mt); mt.reset = (...a) => { const s = dlog.finish(); if (s) mt.message = 'Drive saved (' + s.pts + ' pts, ' + Math.round(s.dur) + ' s). Menu: Driving Review'; const r0 = _reset(...a); dlog.begin(); return r0; }; }
addEventListener('pagehide', () => { try { dlog.finish(); } catch (e) { /* ignore */ } });
let overHandled = false;
if (q.get('driver')) dlog.driver = q.get('driver').slice(0, 24); else if (q.get('nopick') === '1') dlog.driver = 'guest'; else rev.askDriver();   // (?nopick=1: no "Who is driving?" picker, for tests)
const otel = document.createElement('div');
Object.assign(otel.style, { position: 'fixed', left: '8px', bottom: '60px', display: 'none', zIndex: 4, background: 'rgba(10,12,11,.72)', color: '#cfe8d8', font: 'bold 13px "Courier New",Courier,FreeMono,monospace', padding: '8px 12px', borderRadius: '6px', whiteSpace: 'pre-wrap', overflowWrap: 'anywhere', overflow: 'hidden', pointerEvents: 'none', lineHeight: '17px', maxWidth: '54vw', maxHeight: 'max(150px, calc(100vh - 370px))', boxSizing: 'border-box' });
document.body.appendChild(otel);
const scoreEl = document.createElement('div');
Object.assign(scoreEl.style, { position: 'fixed', right: '8px', bottom: '60px', zIndex: 4, background: 'rgba(10,12,11,.72)', color: '#ffe9a8', font: 'bold 12px "Courier New",Courier,FreeMono,monospace', padding: '6px 10px', borderRadius: '6px', whiteSpace: 'pre-wrap', pointerEvents: 'none', lineHeight: '15px', maxWidth: '44vw' });
document.body.appendChild(scoreEl);
let scoreT = 0;
const ctlEl = document.createElement('div');
Object.assign(ctlEl.style, { position: 'fixed', left: '8px', bottom: '34px', zIndex: 4, background: 'rgba(10,12,11,.72)', color: '#cfe0ea', font: '12px "Courier New",Courier,FreeMono,monospace', padding: '6px 10px', borderRadius: '6px', whiteSpace: 'pre', pointerEvents: 'none', lineHeight: '15px' });
ctlEl.textContent = 'KEYS (F2 hides, F3 shows all)\nOnly your loaded .java files move the robot.\nWASD + Q/E  gamepad1 sticks    Space  RT    I  LT\nJ A   V B   X X   T Y   O LB   Z RB   R/F/G/H  D-pad\nEnter  START    F6  be gamepad 2    F9  load an auto\n1-4 camera   P pause   Esc menu   F7 / F8 Limelight\nF10 compare a real-robot log with the simulator';
document.body.appendChild(ctlEl);
// touch screens: sticks and buttons, and a layout that leaves the field visible (controls card hidden, small Limelight view)
const touch = new TouchControls({ onMenu: () => ui.show('menu') });
if (q.get('touch') === '1' || (q.get('touch') !== '0' && (phone || (matchMedia && matchMedia('(pointer: coarse)').matches)))) {
  touch.show(true); ctlEl.style.display = 'none'; ll.setCompact(true);
  if (ll.on && q.get('pip') !== '1') ll.toggleView();   // (phones: the Limelight picture-in-picture starts OFF to save time; the camera still renders whenever a pipeline needs a frame. F7 / the LL button shows it)
  Object.assign(scoreEl.style, { bottom: 'auto', right: 'auto', left: '50%', top: '150px', transform: 'translateX(-50%)', width: 'max-content', maxWidth: '80vw', zIndex: 21, fontSize: '11px' }); otel.style.bottom = 'auto'; otel.style.top = '150px';   // (the score rows show when a match or an autonomous is over; the running points are under the clock)
}
window.__touch = touch;
const bugs = new BugReporter({ mt, keys, java, ll, codeUI, gfx, touch, match }); window.__bugs = bugs;
addEventListener('keydown', e => { if ((e.code === 'Enter' || e.code === 'NumpadEnter') && !e.repeat && !uiOpen() && ((java.running && !java.started) || match.phase === 'pre')) { match.start(); e.preventDefault(); } });   // Enter = the Driver Station START button
addEventListener('keydown', e => { if (e.code === 'F7' && !e.repeat) { ll.togglePanel(); e.preventDefault(); } if (e.code === 'F8' && !e.repeat && !uiOpen()) { ll.toggleView(); e.preventDefault(); } });
// One-click "Upload autonomous": pick a .java file, it runs as a 30 s AUTONOMOUS with the official score (F9 does the same)
const autoBtn = document.createElement('label');
Object.assign(autoBtn.style, { position: 'fixed', right: '8px', bottom: '8px', zIndex: 5, background: '#1f6f43', color: '#fff', font: 'bold 13px system-ui,sans-serif', padding: '7px 12px', borderRadius: '6px', cursor: 'pointer', boxShadow: '0 1px 4px rgba(0,0,0,.4)' });
autoBtn.title = 'Pick your autonomous .java file. It runs for 30 s, then shows the official score. (F9)';
autoBtn.innerHTML = '&#8679; Upload autonomous (.java)<input type="file" accept=".java,text/plain" style="display:none">';
const autoIn = autoBtn.querySelector('input');
autoIn.onchange = async e => {
  const f = e.target.files[0]; autoIn.value = ''; if (!f) return;
  const src = await f.text(), k = match.put(src, f.name); if (!k) return;
  if (k === 'extra') { mt.message = f.name + ' has no @TeleOp or @Autonomous in it: added to the other files of the package.'; return; }
  if (k !== 'auto') { mt.message = f.name + ' has no @Autonomous annotation: it went in the TELEOP slot of the Driver Station bar (top). INIT it there.'; return; }
  if (match.init('auto')) mt.message = 'AUTONOMOUS ' + f.name + ' is in INIT. Press START (Driver Station bar, Enter or gamepad START): 30 s, then the official score.';
};
document.body.appendChild(autoBtn); if (touch.active) autoBtn.style.display = 'none';   // (phones: the AUTO slot of the Driver Station bar does the same)
addEventListener('keydown', e => { if (e.code === 'F9' && !e.repeat && !uiOpen()) { autoIn.click(); e.preventDefault(); } });
addEventListener('keydown', e => { if (e.code === 'F6' && !e.repeat && !uiOpen()) { java.pad2Mode = !java.pad2Mode; mt.message = java.pad2Mode ? 'F6: your keyboard / controller is now GAMEPAD 2 (gamepad1 reads nothing). F6 again = back to gamepad 1.' : 'F6: your keyboard / controller is GAMEPAD 1 again.'; e.preventDefault(); } });   // (or plug in a 2nd controller: it is gamepad2)
let ctlWanted = true;   // F2 choice; the box also steps aside while your OpMode's telemetry is on screen
addEventListener('keydown', e => { if (e.code === 'F2' && !e.repeat && !uiOpen()) { ctlWanted = !ctlWanted; e.preventDefault(); } });
function placeTelemetry() {   // phones: between the Driver Station bar and the sticks and buttons
  const wide = innerWidth > innerHeight, top = match.el.getBoundingClientRect().bottom + 6, free = innerHeight - top - (wide ? 190 : 312);
  Object.assign(otel.style, { left: wide ? '168px' : '8px', right: 'auto', bottom: 'auto', top: top + 'px', maxWidth: innerWidth - (wide ? 408 : 16) + 'px', maxHeight: Math.max(60, free) + 'px', fontSize: '11px', lineHeight: '14px' });
}
setInterval(() => { if (touch.active) placeTelemetry(); ctlEl.style.bottom = Math.max(34, Math.round(innerHeight - (hud.msgTop || innerHeight)) + 4) + 'px'; ctlEl.style.display = ctlWanted && !touch.active && otel.style.display === 'none' ? 'block' : 'none'; }, 200);
function updateScore(now) {
  if (now - scoreT < 250) return; scoreT = now;
  try {
    const s = mt.officialScore(); if (touch.active) scoreEl.style.display = mt.over ? 'block' : 'none';
    scoreEl.textContent = s.phase + (s.final ? ' FINAL' : ' live') + ' score (BIOBUZZ manual Table 10-2)\n' + s.rows.map(r => r[0] + ': ' + r[1] + ' x ' + r[2] + ' = ' + r[1] * r[2]).join('\n') + '\nTOTAL ' + s.total + '\nNot scored: PARK, GARDEN, FLOWER bonuses';
  } catch (e) { scoreEl.textContent = ''; }
}
if (Object.keys(OV).length) setTimeout(() => { mt.message = 'Using your robot file changes (menu: Robot files & your Java code: Undo all my changes)'; }, 800);
function startReplay() {
  if (rec.length < 5) { mt.message = 'Nothing recorded yet: drive for a few seconds first.'; return; }
  replay.on = true; replay.k = 0; replay.playing = true; replay.speed = 1; showBar();
}
function stopReplay() { replay.on = false; if (replay.bar) { replay.bar.remove(); replay.bar = null; } }
function showBar() {
  const d = document.createElement('div'); replay.bar = d;
  Object.assign(d.style, { position: 'fixed', left: '50%', bottom: '14px', transform: 'translateX(-50%)', width: 'min(92vw,760px)', zIndex: 6, background: 'rgba(20,24,28,.88)', border: '1px solid #4a525c', borderRadius: '10px', padding: '10px 14px', font: 'bold 14px "DejaVu Sans",Verdana,sans-serif', color: '#e6e8ea', display: 'flex', gap: '10px', alignItems: 'center' });
  d.innerHTML = '<b style="color:#ffcf4a">REPLAY</b><span class="b" id="rp" style="cursor:pointer;padding:4px 10px;border:1px solid #666;border-radius:6px">Pause</span><span class="b" id="rs" style="cursor:pointer;padding:4px 10px;border:1px solid #666;border-radius:6px">x1</span><input id="rr" type="range" min="0" max="' + (rec.length - 1) + '" value="0" style="flex:1"><span id="rt" style="min-width:90px;text-align:right"></span><span id="rx" style="cursor:pointer;padding:4px 10px;border:1px solid #666;border-radius:6px;background:#2f6f5a">Back to driving (Esc)</span>';
  document.body.appendChild(d);
  d.querySelector('#rp').onclick = () => { replay.playing = !replay.playing; d.querySelector('#rp').textContent = replay.playing ? 'Pause' : 'Play'; };
  d.querySelector('#rs').onclick = () => { replay.speed = replay.speed === 1 ? 0.5 : replay.speed === 0.5 ? 0.25 : 1; d.querySelector('#rs').textContent = 'x' + replay.speed; };
  d.querySelector('#rr').oninput = (e) => { replay.k = +e.target.value; replay.playing = false; d.querySelector('#rp').textContent = 'Play'; };
  d.querySelector('#rx').onclick = stopReplay;
  d.addEventListener('mousedown', e => e.stopPropagation());
}
keys.onKey = (e) => {
  const k = e.code; if (e.repeat) return;
  if (k === 'Escape' && codeUI.open) { codeUI.hide(); return; }
  if (k === 'Escape' && rev.open && !rev.pick) { rev.hide(); return; }
  if (codeUI.open || rev.shown) return;
  if (replay.on) { if (k === 'Escape') stopReplay(); else if (k === 'Space') { replay.playing = !replay.playing; } e.preventDefault(); return; }
  if (ui.key(e)) { e.preventDefault(); return; }
  if (k === 'Digit1' || k === 'Numpad1') rig.set(1, L.data); else if (k === 'Digit2' || k === 'Numpad2') rig.set(2, L.data);
  else if (k === 'Digit3' || k === 'Numpad3') rig.set(3, L.data); else if (k === 'Digit4' || k === 'Numpad4') rig.set(4, L.data);
  else if (k === 'KeyR' && !java.running) { mt.reset(); rec.clear(); }
  else if (k === 'KeyP') state.paused = !state.paused;
  else if (k === 'Period') { if (state.paused) state.stepOnce = true; }   // (paused: . = advance one 10 ms tick)
  else if (k === 'KeyN' && !java.running) { mt.setPractice(!mt.practice); mt.reset(); }
  else if (k === 'KeyB') state.hud = { corner: 'off', off: 'corner' }[state.hud];
  else if (k === 'KeyH' && !java.running) tele.toggle();
};
let drag = null;
cv.addEventListener('mousedown', e => { drag = e.button; }); addEventListener('mouseup', () => { drag = null; });
addEventListener('mousemove', e => { if (drag !== null) rig.drag(drag === 0 ? 0 : 1, e.movementX, e.movementY, innerHeight, L.data); });
cv.addEventListener('wheel', e => { e.preventDefault(); rig.zoom(-Math.sign(e.deltaY)); }, { passive: false });
cv.addEventListener('contextmenu', e => e.preventDefault());
addEventListener('focus', () => state.focus = true); addEventListener('blur', () => state.focus = false);

let last = performance.now();
const perf = { t: 0, stepMs: 0, ticks: 0, waits: 0, lr0: 0, last: null };
const clock = new SimClock({ tickS: mt.P.control_tick_s, maxBacklogS: 1.0, budgetMs: 12 }); window.__clock = clock;   // (Phase 2: fixed 10 ms ticks of sim time; dropped backlog is counted. Wed, Dec 16, 2026: up to 1 s owed is caught up, so camera waits and heavy moments, such as POLLEN at the wheel, are made up afterwards. A frame adds at most 0.1 s, so a hidden tab cannot bank a second)
window.__java = java; window.__ll = ll; window.__rc = rc; window.__parseLog = parseLog; window.__dlog = dlog; window.__rev = rev; window.__mt = mt; window.__rig = rig; window.__ui = ui; window.__state = state; window.__keys = keys; window.__ready = true;
function drawScene() {
  W.sync(L.data); W.hideParked(L.data); ll.syncTags(); W.placeCamera(cam, rig.pose(L.data));
  for (const t of ll.tags) t.mesh.visible = false;   // (the app's own view shows no AprilTags; the Limelight view below still sees them)
  r.render(W.scene, cam);
  for (const t of ll.tags) t.mesh.visible = true;
  try { ll.renderView(); } catch (e) { window.__showErr && window.__showErr('Limelight view: ' + (e && e.stack ? e.stack.slice(0, 600) : e)); ll.on = false; }
  const left = match.clockLeft() ?? mt.clock(), nCell = mt.bluePoints()[1], pts = mt.officialScore().total;
  if (match.el && !touch.active) { const top = Math.max(58, Math.round(63 * Math.min(innerWidth / 1280, innerHeight / 720))) + 'px'; if (match.el.style.top !== top) match.el.style.top = top; }   // (under the score box, which grows with the window)
  const banners = [];
  if (match.banner()) banners.push([match.banner(), [190, 170, 255]]);
  if ((!document.hasFocus() || q.get('nofocus')) && !touch.active) banners.push(['Click the window to use the keyboard', [255, 200, 90]]);
  if (mt.over) banners.push([(mt.autoLimit ? 'AUTO OVER' : 'MATCH OVER') + (touch.active ? '' : ': R restarts the field'), [255, 120, 100]]);
  else if (state.paused) banners.push(['PAUSED: P to carry on', [255, 200, 90]]);
  { // slow-motion indicator: sim time against wall time over the last ~1 s (the Limelight detector or the physics may not keep up on a slow device)
    const now = performance.now(), sm = window.__slowmo ||= { hist: [], ratio: 1 }, run = !state.paused && !uiOpen() && !mt.over;
    if (!run) sm.hist.length = 0; else { if (sm.hist.length && mt.d.time < sm.hist[sm.hist.length - 1][1]) sm.hist.length = 0;   /* (the field was reset: the clock went back) */ sm.hist.push([now, mt.d.time]); while (sm.hist.length > 2 && now - sm.hist[0][0] > 1000) sm.hist.shift(); }
    const h0 = sm.hist[0], h1 = sm.hist[sm.hist.length - 1];
    sm.ratio = h0 && h1[0] - h0[0] > 700 ? (h1[1] - h0[1]) * 1000 / (h1[0] - h0[0]) / (gfx.slow || 1) : 1;
    if (now - perf.t > 1000) { const n = Math.max(1, perf.ticks), lr = ll.renderMs || 0; perf.last = { physMs: (perf.stepMs - (lr - perf.lr0)) / n, llRenderMs: (lr - perf.lr0) / n, detMs: ll.last && ll.last.procWallMs, waits: perf.waits, ticks: perf.ticks }; perf.t = now; perf.stepMs = 0; perf.ticks = 0; perf.waits = 0; perf.lr0 = lr; window.__perf = perf.last; }
    if (sm.ratio < 0.9) banners.push(['SLOW MOTION x' + sm.ratio.toFixed(1) + ': this device is busy', [255, 160, 90]]);
  }
  const msgs = []; if (mt.message) msgs.push([mt.message, [180, 220, 255]]); if (mt.hint) msgs.push([mt.hint, [255, 200, 90]]); bugs.noteMessage(mt.message); bugs.noteMessage(mt.hint);
  hud.draw({ hud: state.hud, clockLeft: left, practice: mt.practice, pts, nCell, side: rc.active ? 'replaying a robot log' : java.running ? 'your code' : 'no code running', banners, msgs, bar: match.el && match.el.getBoundingClientRect(), cam: !touch.active && ll.over && ll.over.style.display !== 'none' ? ll.over.getBoundingClientRect() : null, msgRight: bugs.btn && bugs.btn.offsetWidth ? bugs.btn.getBoundingClientRect().left : 0 });
}
// Keep input and the simulation clock responsive even when the 3D view is capped.
const DRAW_MS = 1000 / 30;
let nextDraw = 0;
// The physics and your OpMode run on SIM time (Java every 10 ms, the physics at its fixed step) whatever the picture rate, and the Limelight
// captures at its own real rate (AprilTag 50 fps at 640x480, the neural pipeline slower), so this only saves drawing work.
const FRAME_MS = 1000 / 60; let nextFrameAt = 0;
// Between screen refreshes: when the physics stopped to wait for a Limelight result, carry on as soon as that result is in,
// instead of idling until the next refresh (up to 17 ms per camera frame, which made the whole match run in slow motion).
// Only the sim time already owed by the clock is run, within a small CPU budget, without blocking drawing.
// Continue a partial control interval between display refreshes. Only the
// fixed clock owns simulated time. A camera wait resumes on detector completion.
let tickNow = null, pumpQueued = false;
const tasks = new MessageChannel();
function schedulePhysics() {
  if (pumpQueued || !tickNow || clock.acc < clock.tickS) return;
  pumpQueued = true;
  tasks.port2.postMessage(0);
}
tasks.port1.onmessage = () => {
  pumpQueued = false;
  if (!tickNow || replay.on || state.paused || uiOpen() || mt.over || clock.acc < clock.tickS || document.hidden) return;
  try {
    if (tickNow() !== false) {
      clock.acc -= clock.tickS;
      clock.ticks++;
      schedulePhysics();
    }
  } catch (e) { window.__showErr?.('physics: ' + String(e)); state.paused = true; }
};
ll.onSettled = schedulePhysics;
function frame(now, manual) {
  if (!manual && now < nextFrameAt - 1) { requestAnimationFrame(frame); return; }
  nextFrameAt = Math.max(nextFrameAt + FRAME_MS, now);
  try { frameInner(now, manual); if (undoBtn) { undoBtn.remove(); undoBtn = null; } } catch (e) { window.__showErr && window.__showErr('frame: ' + (e && e.stack ? e.stack.slice(0, 900) : e)); state.paused = true; }
  if (!manual) requestAnimationFrame(frame);
}
window.__frame = (now) => frame(now, true);   // (test hook: one frame by hand, nothing scheduled)
const padPrev = {};
function padOnce(name, down) { const was = !!padPrev[name]; padPrev[name] = down; return down && !was; }
// (Fri, Dec 4, 2026: "it doesn't use my Xbox controller") a page shown INSIDE the Claude app or claude.ai is a framed page, and a
// browser may refuse controllers to framed pages (the 'gamepad' permission). Say so on screen, and say when one is found.
const padInfo = { blocked: null, name: null, told: false, seen: false };
function padList() {
  try { return [...(navigator.getGamepads ? navigator.getGamepads() : [])]; }
  catch (e) { padInfo.blocked = e && e.message ? e.message : String(e); return []; }
}
padList();
addEventListener('gamepadconnected', e => { padInfo.name = e.gamepad.id; mt.message = 'Controller connected: ' + e.gamepad.id.slice(0, 48) + '. It is gamepad1 in your OpMode.'; });
addEventListener('gamepaddisconnected', () => { padInfo.name = null; mt.message = 'Controller disconnected'; });
function padHelp() {
  if (padInfo.told || padInfo.seen) return;
  padInfo.told = true;
  mt.message = padInfo.blocked
    ? 'Controller blocked: this page is shown inside another page, which may not pass controllers on. Use the keyboard (F3 lists the keys).'
    : 'Using a controller? Press any button on it once (browsers only report a controller after a button press).';
}
function readPad() {
  const p = padList().find(g => g && g.connected);
  if (!p) { if (mt.time > 3) padHelp(); return; }
  if (!padInfo.seen) { padInfo.seen = true; if (!padInfo.name) mt.message = 'Controller: ' + p.id.slice(0, 48); }
  if (uiOpen()) return;
  const bt = i => p.buttons[i] ? Math.max(p.buttons[i].value || 0, p.buttons[i].pressed ? 1 : 0) : 0;
  if (padOnce('panel', bt(10) > 0.5) && !java.running) tele.toggle();
  if (padOnce('menu', bt(9) > 0.5)) { if (match.canStart()) match.start(); else if (!java.running && match.phase === 'off') ui.show('menu'); }   // (while your OpMode runs, Start is its button: gamepad.start; the menu is Esc)   // (during an OpMode's INIT, Start is the Driver Station START)
}
const NO_INPUT = { forward: 0, strafe: 0, turn: 0, shoot: false, intake: false, hold: false, events: new Set() };
// for the Driving Review only (never given to your code): how the robot itself moves, as a fraction of about its top speed, and whether it is feeding
let motion0 = null;
function robotMotion() {
  const [x, y, h] = mt.pose(), t = mt.d.time, p = motion0; motion0 = { x, y, h, t };
  if (!p || t <= p.t || t - p.t > 0.05) return { forward: 0, strafe: 0, turn: 0, shoot: false };
  const dt = t - p.t, vx = (x - p.x) / dt, vy = (y - p.y) / dt, a = h * Math.PI / 180, cl = v => Math.max(-1, Math.min(1, v));
  return { forward: cl((vy * Math.cos(a) - vx * Math.sin(a)) / 1.6), strafe: cl((vx * Math.cos(a) + vy * Math.sin(a)) / 1.6), turn: 0.65 * cl((((h - p.h + 540) % 360) - 180) / dt / 300), shoot: mt.feederPower > 0 };
}
function frameInner(now, manual) {
  const dt = Math.max(0, Math.min(0.1, (now - last) / 1000)); last = now;
  if (replay.on) {
    if (replay.playing) { replay.k += dt * 30 * replay.speed; if (replay.k >= rec.length - 1) { replay.k = rec.length - 1; replay.playing = false; if (replay.bar) replay.bar.querySelector('#rp').textContent = 'Play'; } }
    const fr = rec.frame(Math.round(replay.k));
    if (replay.bar) { replay.bar.querySelector('#rr').value = Math.round(replay.k); replay.bar.querySelector('#rt').textContent = (Math.round(replay.k) / 30).toFixed(1) + ' / ' + ((rec.length - 1) / 30).toFixed(1) + ' s'; }
    W.sync(fr); W.hideParked(fr); W.placeCamera(cam, rig.pose(fr)); r.render(W.scene, cam);
    hud.draw({ hud: 'off', clockLeft: 0, practice: true, pts: 0, nCell: 0, side: mt.side(), banners: [['REPLAY: the last ' + (rec.length / 30).toFixed(0) + ' s (Space pauses, Esc leaves)', [255, 200, 90]]], msgs: [] });
    return;
  }
  readPad();
  if (uiOpen()) keys.down.clear();
  if (mt.over && mt.autoLimit && java.running) java.stop();
  const pads = padList().filter(g => g && g.connected), pad0 = pads[0] || (touch.active ? touch.pad() : null), pad1 = pads[1] || null;   // (a 2nd controller = gamepad2)
  // Everything that commands the robot runs once per 10 ms SIM tick: your OpMode, or the replay of a real robot's log (F10). Nothing else does.
  const oneTick = () => {
    const starting = mt.advanceEnd == null;
    if (starting && ll.mustWait(mt.d.time + clock.tickS)) { perf.waits++; return false; }
    const tA = performance.now();
    if (starting) {
      if (java.running) { rc.active = false; java.tick(mt.time * 1000, keys.down, pad0, pad1); }
      else if (rc.active) { rc.apply(); if (!rc.active) showCompare(); }
      else {
        mt.setDrive(0, 0, 0);
        mt.intakePower = mt.transferPower = mt.feederPower = 0;
        mt.shooterOpen = null;
        mt.setShooterRpm(0);
      }
    }
    const done = mt.advance(clock.tickS, NO_INPUT, state.paused ? Infinity : 16) !== false;
    perf.stepMs += performance.now() - tA;
    if (!done) { schedulePhysics(); return false; }
    match.tick();
    if (java.running && java.started) dlog.tick(robotMotion());
    perf.ticks++;
    return true;
  };
  tickNow = oneTick;
  if (state.stepOnce) { state.stepOnce = false; if (state.paused && !uiOpen()) { clock.stepOnce(oneTick); mt.message = 'Paused: stepped 10 ms to t = ' + mt.time.toFixed(2) + ' s (. steps again, P carries on)'; } }
  if (java.running || java.error) {
    const head = (java.pad2Mode ? '[you are GAMEPAD 2 (F6)] ' : '') + 'OpMode ' + (java.tr ? java.tr.className : '') + ': ' + (java.running ? (java.started ? 'RUNNING' : match.phase === 'transition' ? 'INIT (wait for TELEOP)' : 'INIT (press Enter or gamepad START)') : 'STOPPED');
    const L2 = [head, ...(java.error && !java.running ? [java.error.split('\n')[0].slice(0, 200)] : []),
      ...(java.running && java.unknown && java.unknown.size ? ['read as 0 / does nothing: not simulated: ' + [...java.unknown].slice(0, 6).join(', ')] : []),
      ...(java.running && !java.started && java.tr && java.tr.newer.length ? ['Newer than Java 8: ' + java.tr.newer.slice(0, 4).join(', ') + '. The FTC SDK project uses Java 8: Android Studio refuses this unless the team changed that setting'] : []),
      ...(java.running && java.guessed && java.guessed.length ? ['GUESSED device names (not like the real robot): ' + java.guessed.slice(0, 6).join('; ')] : []),
      ...(java.running && java.backwards ? ['Your launcher is turning BACKWARDS: the team robot shoots with setDirection(REVERSE) and positive power'] : []),
      ...(java.running && java.noFeed ? ['The ramp and launcher run, but your program does not use the feed servos: POLLEN will stop below the wheel'] : []),
      ...(java.running ? (java.shown || []) : [])];
    otel.textContent = L2.join('\n'); otel.style.display = 'block'; } else otel.style.display = 'none';
  if (java.error && !java.running && !java.errShown) { java.errShown = true; mt.message = java.error.split('\n')[0].slice(0, 160); } if (!java.error) java.errShown = false;
  if (!state.paused && !uiOpen()) {
    clock.frame(dt * gfx.slow, oneTick);   // the OpMode loop and the driving control run every 10 ms of SIM time, like a hub loop: same result at any fps
    rec.tick(L.data, dt * gfx.slow, mt.time);
  }
  if (mt.over && !overHandled) { overHandled = true; dlog.finish(); if (mt.autoLimit) mt.message = 'AUTONOMOUS over: ' + mt.officialScore().total + ' points (score box, bottom right). INIT auto runs it again.'; else if (match.phase === "end") mt.message = "MATCH OVER: " + mt.officialScore().total + " points"; } else if (!mt.over) overHandled = false;
  if (now >= nextDraw - 1 || manual) {
    nextDraw = Math.max(now, nextDraw) + DRAW_MS;
    drawScene();
  }
  if (java.running && tele.on) tele.toggle();   // (the sim-truth panel never shows while your OpMode runs: your code only gets its sensors)
  tele.frame(now, mt, { mode: mt.practice ? 'practice' : 'match', slow: gfx.slow });
  updateScore(now);
}
window.__gfxRes = gfx.res; if (!gfx.shadows || gfx.res !== 1) applyGfx();
if (q.get('tele')) tele.toggle();
cv.addEventListener('webglcontextlost', (e) => { e.preventDefault(); gfx.shadows = false; gfx.res = Math.min(gfx.res, 0.5); saveGfx(); window.__showErr && window.__showErr('The graphics card dropped the 3D view (context lost). Reload the page: shadows are now off and the sharpness is lower.'); });
if (q.get('ui')) ui.show(q.get('ui'));
if (q.get('cam')) { if (+q.get('cam') === 3) rig.set(2, L.data); rig.set(+q.get('cam'), L.data); }
if (q.get('close')) { rig.set(3, L.data); Object.assign(rig.cam, { lookat: [0.98, 1.6408, 0.001], distance: 0.9, azimuth: 135, elevation: -25, fovy: 45 }); }
{ const c0 = { forward: 0, strafe: 0, turn: 0, shoot: false, intake: true, hold: true, events: new Set() }; const sec = +(q.get('settle') ?? 0.6); for (let i = 0; i < sec * 100; i++) mt.advance(0.01, c0); }   // (the app's SETTLE_S: the FLOWER stacks settle before the first frame)
try { ll.attach(r); } catch (e) { window.__showErr && window.__showErr('Limelight detector could not start: ' + e.message); }   // (after the settle: the camera's frames start with the match)
document.getElementById('load').remove();
requestAnimationFrame(frame);
