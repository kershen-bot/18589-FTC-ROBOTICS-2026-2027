// Drive CR browser copy: the "Robot files & your Java code" screen: edit/upload the robot's settings JSON, upload or paste a .java OpMode and run it.
// UNVERIFIED for real-robot use.
import { checkProfile, storedObject } from './profile.js';
import { HUB_COST_MS } from './javarun.js';
import { CONFIGS } from './robotconfig.js';
import { mainType } from './match.js';
const css = `
#code{position:fixed;inset:0;display:none;z-index:32;background:rgba(14,16,18,.94);color:#e6e8ea;font:14px "DejaVu Sans",Verdana,Arial,sans-serif;overflow:auto}
#code.on{display:block}#code .w{max-width:1040px;margin:0 auto;padding:16px 18px 40px}
#code h1{margin:0 0 4px;font-size:25px;color:#ffcf4a}#code h2{margin:20px 0 6px;font-size:17px}#code .dim{color:#9aa0a8}
#code textarea{width:100%;box-sizing:border-box;background:#14171b;color:#dfe6e2;border:1px solid #3a4048;border-radius:8px;padding:10px;font:12.5px "Courier New",Courier,monospace;resize:vertical}
#code .b{display:inline-block;padding:8px 14px;margin:4px 8px 4px 0;border-radius:8px;border:1px solid #4a525c;background:#2c333c;color:#f0f2f4;font-weight:bold;cursor:pointer;user-select:none}
#code .b:hover{background:#38414c}#code .go{background:#2f6f5a;border-color:#52c59c}#code .stop{background:#7a3a30;border-color:#c0665a}
#code select{max-width:100%;box-sizing:border-box;background:#2c333c;color:#f0f2f4;border:1px solid #4a525c;border-radius:8px;padding:8px}
#code pre{margin:6px 0;padding:8px 10px;background:#14171b;border:1px solid #3a4048;border-radius:8px;white-space:pre-wrap;overflow-wrap:anywhere;font:12.5px "Courier New",Courier,monospace}
#code .err{color:#ff9a78}#code .ok{color:#7fd1a3}
`;
export class CodeScreen {
  constructor(java, data, mt) {
    this.java = java; this.data = data; this.mt = mt; this.open = false;
    const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
    this.root = document.createElement('div'); this.root.id = 'code'; document.body.appendChild(this.root);
    for (const t of ['keydown', 'keyup', 'keypress']) this.root.addEventListener(t, e => { e.stopPropagation(); if (t === 'keydown' && e.key === 'Escape') this.hide(); });
    for (const t of ['mousedown', 'wheel']) this.root.addEventListener(t, e => e.stopPropagation());
    this.which = 'tuning';
    this.src = '';
    try { this.extraSrc = ''; java.configName = localStorage.getItem('drivecr_config') || java.configName; java.guessNames = localStorage.getItem('drivecr_guess') === '1'; } catch (e) { this.extraSrc = ''; }
    this.build();
  }
  // Phase 2: which robot profile is active and how much of it is known (spec 4.1 classes; nothing in it is measured on the robot yet)
  profileLine() {
    const mt = this.mt, P = mt && mt.P; if (!P) return '';
    const prof = this.data.robot_profile, params = (this.overrides().robot_profile || prof || {}).params || {}, n = {};
    for (const e of Object.values(params)) { const c = String(e.class || '?').split(' ')[0]; n[c] = (n[c] || 0) + 1; }
    return 'Robot profile: <b>' + String(P.__name).replace(/</g, '&lt;') + '</b> (' + String(P.__version).replace(/</g, '&lt;') + '): ' + Object.entries(n).map(([c, k]) => k + ' ' + c).join(', ') +
      (P.__legacy && P.__legacy.length ? '. Old tuning.json keys still applied: ' + P.__legacy.join(', ') : '') + (mt.profileChanges && mt.profileChanges.length ? '. Changed in the model: ' + mt.profileChanges.join('; ') : '');
  }
  overrides() { return storedObject('drivecr_over'); }
  show() { this.open = true; this.root.className = 'on'; this.refresh(); }
  hide() { this.open = false; this.root.className = ''; }
  // The other .java files of the package share one text box. A file you load gets a "// ==== file: Name.java ====" line above it;
  // pasted text is split at each `package` line. Returns every piece in order; a piece with no class, enum or interface has type null.
  pieces(text) {
    const out = [], bare = t => t.replace(/\/\*[\s\S]*?\*\/|\/\/[^\n]*/g, ''), typeOf = t => { const s = bare(t); return (/\bpublic\s+(?:(?:final|abstract)\s+)*(?:class|enum|interface)\s+(\w+)/.exec(s) || /\b(?:class|enum|interface)\s+(\w+)/.exec(s) || [])[1] || null; };
    const marks = String(text || '').split(/^\/\/ ==== file: (.+?) ====[ \t]*\r?\n?/m);
    for (let i = 0; i < marks.length; i += 2) {
      let file = i ? marks[i - 1] : null, lead = '';
      for (const t of marks[i].split(/(?=^[ \t]*package\s+[\w.]+\s*;)/m)) {
        const type = typeOf(t); if (!type) { lead += t; continue; }   // (a licence comment above `package` belongs to the file below it)
        out.push({ name: file || type + '.java', src: lead + t, type, marked: !!file }); file = null; lead = '';
      }
      if (lead.trim()) out.push({ name: file || '', src: lead, type: null, marked: !!file });
    }
    return out;
  }
  extraFiles(text) { return this.pieces(text).filter(p => p.type).map(p => ({ name: p.name, src: p.src })); }
  addFile(name, src) { const el = this.root.querySelector('#cx'); el.value = this.mergeFiles(el.value, [{ name, src }]); this.status(); }
  // a newer copy of a file replaces the old one instead of sitting next to it; nothing else is ever dropped
  mergeFiles(old, files) {
    // (the same class is the same file: "Cfg (1).java" from the download folder is Cfg.java)
    files = files.map(f => { const t = mainType(f.src), c = f.name.replace(/\s*\(\d+\)(?=\.java$)/i, ''); return { ...f, name: t && c.toLowerCase() === t.toLowerCase() + '.java' ? t + '.java' : f.name }; });
    const names = new Set(files.map(f => f.name)), pkg = s => (/^[ \t]*package\s+([\w.]+)\s*;/m.exec(s) || [])[1] || '', same = p => p.marked && p.type && files.some(f => mainType(f.src) === p.type && pkg(f.src) === pkg(p.src)), show = p => (p.marked ? '// ==== file: ' + p.name + ' ====\n' : '') + p.src.trim();
    return [...this.pieces(old).filter(p => !names.has(p.name) && !same(p)).map(show), ...files.map(f => show({ ...f, marked: true }))].join('\n\n');
  }
  build() {
    const has = Object.keys(this.overrides()).length;
    this.root.innerHTML = `<div class="w">
<h1>Robot files &amp; your Java code</h1>
<div class="dim">UNVERIFIED for real-robot use. Press Esc to go back to the game. What you change here only affects this browser tab.</div>
<h2>1. Robot settings ${has ? '<span class="ok">(your changes are active)</span>' : ''}</h2>
<div class="dim">${this.profileLine()}</div>
<div class="dim">Edit the settings the simulator uses (battery volts, motor speeds, servo speed, shooter gains, shot window, ...). Saving reloads the page (about 15 s): load your Java files again after that. The robot's shape and physics model can't be uploaded in a browser.</div>
<div><select id="cw"><option value="tuning">tuning.json (physics and motor numbers)</option><option value="robot">robot.json (motors, gearing, servo angles)</option><option value="profile">profile.json (robot profile and shot window)</option><option value="robot_profile">robot_profile.json (physical parameters: value, unit, source, evidence class)</option></select>
<label class="b">Load a .json file<input id="cf" type="file" accept=".json,application/json" style="display:none"></label>
<span class="b go" id="cs">Save and reload</span><span class="b" id="cr">Undo all my changes</span></div>
<textarea id="cjson" rows="14" spellcheck="false"></textarea><pre id="cmsg1" class="dim"></pre>
<h2>2. Your Java OpMode</h2>
<div class="dim">Upload a TeleOp or paste it. It runs against the simulated robot: <b>hardwareMap</b> motors and servos, <b>gamepad1</b> (your controller, or the keyboard: WASD drive, Q/E turn, Space = right trigger, I = left trigger; F3 lists every key), <b>telemetry</b>, loops, math and your own methods.
Like on the robot, <b>hardwareMap.get</b> only finds the names in the active <b>robot configuration</b> below (with the right type), otherwise your OpMode stops with the SDK's IllegalArgumentException. What each configured name drives in the sim is matched by its words (left/right + front/back, launcher, intake, ramp, turret ...). Not simulated: Road Runner, Pedro Pathing, FTCLib, the FTC camera portal (AprilTagProcessor); your program still loads, but their calls do nothing, and the screen says which ones. Threads are refused.</div>
<div style="margin:6px 0">Robot configuration (like choosing the active configuration on the Driver Hub): <select id="ccfg">${Object.entries(CONFIGS).map(([k, c]) => `<option value="${k}">${c.label}</option>`).join('')}</select>
<label style="margin-left:12px"><input type="checkbox" id="cguess"> Guess unknown device names (not like the real robot)</label></div>
<pre id="ccfgnames" class="dim"></pre>
<div><label class="b">Load a .java file<input id="cjf" type="file" accept=".java,text/plain" style="display:none"></label>
<span class="b go" id="cru">INIT from annotation</span><span class="b stop" id="cst">Stop</span><span class="b" id="cback">Back to the game (Esc)</span></div>
<textarea id="cj" rows="22" spellcheck="false"></textarea>
<h2>Other files in the same package</h2><div class="dim">For example <b>RobotConfig.java</b>. Paste them here one after another (or load several at once). Everything in them runs as on the robot: constants, enums, classes and methods.</div>
<div><label class="b">Load .java files<input id="cxf" type="file" multiple accept=".java,text/plain" style="display:none"></label><span class="b" id="cxc">Clear</span></div>
<textarea id="cx" rows="6" spellcheck="false"></textarea><pre id="cxl" class="dim"></pre>
<h2>Hub timing (ESTIMATES)</h2><pre class="dim">opModeIsActive(), idle(), isStopRequested(), opModeInInit(): free, like the SDK. What sets your loop rate is hardware I/O: each call below adds its time; past 10 ms the sim runs physics.
${Object.entries(HUB_COST_MS).map(([k, v]) => k.padEnd(16) + v + ' ms  ESTIMATE').join('\n')}
A motor power or servo position that did not change is not sent again (a motor power is repeated after 500 ms, like the SDK). Bulk caching (LynxModule AUTO / MANUAL) turns encoder reads into one bulk read; MANUAL returns the cached (old) values until clearBulkCache().</pre>
<pre id="cmsg2"></pre><pre id="cmap" class="dim"></pre>
</div>`;
    const $ = s => this.root.querySelector(s);
    $('#cj').value = this.src; $('#cx').value = this.extraSrc;
    $('#ccfg').value = this.java.configName; $('#cguess').checked = !!this.java.guessNames;
    $('#ccfg').onchange = () => { this.java.configName = $('#ccfg').value; try { localStorage.setItem('drivecr_config', this.java.configName); } catch (e) { /* no storage */ } this.status(); };
    $('#cguess').onchange = () => { this.java.guessNames = $('#cguess').checked; try { localStorage.setItem('drivecr_guess', this.java.guessNames ? '1' : '0'); } catch (e) { /* no storage */ } };
    $('#cxf').onchange = async e => { const fs = [...e.target.files]; e.target.value = ''; if (!fs.length) return; const files = await Promise.all(fs.map(async f => ({ name: f.name, src: await f.text() }))); $('#cx').value = this.mergeFiles($('#cx').value, files); this.status(); };
    $('#cxc').onclick = () => { $('#cx').value = ''; this.status(); };
    $('#cx').oninput = () => this.status();
    $('#cw').onchange = () => { this.which = $('#cw').value; this.refresh(); };
    $('#cf').onchange = async e => { const f = e.target.files[0]; e.target.value = ''; if (!f) return; $('#cjson').value = await f.text(); $('#cmsg1').textContent = 'Loaded ' + f.name + '. Press "Save and reload" to use it.'; };
    $('#cs').onclick = () => this.saveJson();
    $('#cr').onclick = () => { try { localStorage.removeItem('drivecr_over'); } catch (e) { /* no storage */ } location.reload(); };
    $('#cjf').onchange = async e => { const f = e.target.files[0]; e.target.value = ''; if (!f) return; $('#cj').value = await f.text(); $('#cmsg2').className = 'dim'; $('#cmsg2').textContent = 'Loaded ' + f.name + '. Press "INIT from annotation".'; };
    $('#cru').onclick = () => this.run();

    $('#cst').onclick = () => { this.station.stop(); this.status(); };
    $('#cback').onclick = () => this.hide();
    this.status();
  }
  refresh() {
    const $ = s => this.root.querySelector(s), o = this.overrides();
    $('#cw').value = this.which;
    $('#cjson').value = JSON.stringify(o[this.which] || this.data[this.which], null, 1);
    this.status();
  }
  saveJson() {
    const $ = s => this.root.querySelector(s); let obj;
    try { obj = JSON.parse($('#cjson').value); } catch (e) { $('#cmsg1').className = 'err'; $('#cmsg1').textContent = 'That is not valid JSON: ' + e.message; return; }
    if (typeof obj !== 'object' || !obj || Array.isArray(obj)) { $('#cmsg1').className = 'err'; $('#cmsg1').textContent = 'The file must be one { ... } object.'; return; }
    if (this.which === 'robot_profile') { const bad = checkProfile(obj); if (bad.length) { $('#cmsg1').className = 'err'; $('#cmsg1').textContent = 'Not saved. ' + bad.slice(0, 6).join('\n'); return; } }
    const o = this.overrides(); o[this.which] = obj;
    try { localStorage.setItem('drivecr_over', JSON.stringify(o)); } catch (e) { $('#cmsg1').className = 'err'; $('#cmsg1').textContent = 'The browser would not save it (private window?).'; return; }
    $('#cmsg1').className = 'ok'; $('#cmsg1').textContent = 'Saved. Reloading...'; setTimeout(() => location.reload(), 300);
  }
  run() {
    const $ = s => this.root.querySelector(s), src = $('#cj').value;
    const station = this.station;
    const kind = station.put(src);
    if (!kind) { this.status(); $('#cmsg2').className = 'err'; $('#cmsg2').textContent = src.trim() ? this.mt.message : 'The box above is empty: load or paste a .java file first. (Files loaded in the Driver Station bar start with the INIT buttons there.)'; return; }
    if (kind === 'extra') { this.status(); $('#cmsg2').className = 'dim'; $('#cmsg2').textContent = 'There is no OpMode in that text: ' + mainType(src) + ' was added to the other files of the package, below.'; return; }
    const auto = kind === 'auto';
    if (!station.init(kind)) {
      this.status();
      $('#cmsg2').textContent = this.mt.message;
      return;
    }
    const un = [];
    if (/\bPose2d\b|Trajectory|RoadRunner|MecanumDrive|\bFollower\b/.test(src)) un.push('odometry / path libraries');
    if (/TouchSensor/.test(src)) un.push('touch sensors');   // (colour / distance sensors ARE simulated: two REV Color Sensor V3s in the POLLEN path)
    this.warnText = un.length ? ' NOT simulated in your code: ' + un.join(', ') + '.' : '';
    this.status(); if (station.phase !== 'transition') this.mt.message = (auto ? 'AUTONOMOUS in INIT: press START (Driver Station bar at the top, Enter or gamepad START). 30 s, then the score.' : 'Your TeleOp is in INIT: press START (Driver Station bar at the top, Enter or gamepad START). STOP is in the same bar.') + this.warnText;
    this.hide();
  }
  status() {
    const $ = s => this.root.querySelector(s), j = this.java, m = $('#cmsg2');
    if (j.error) { m.className = 'err'; m.textContent = j.error; } else if (j.running) { m.className = 'ok'; m.textContent = 'Running: ' + (j.tr ? j.tr.className : '') + ' (' + (j.tr && j.tr.isLinear ? 'LinearOpMode' : 'OpMode') + ')' + (this.warnText || ''); } else { m.className = 'dim'; m.textContent = 'Not running.'; }
    $('#cmap').textContent = j.devices && j.devices.size ? 'Hardware found in your code:\n' + j.mapping().join('\n') : '';
    $('#ccfgnames').textContent = 'Names in this configuration: ' + j.configNames().join(', ');
    { const fs = this.extraFiles($('#cx').value); $('#cxl').textContent = fs.length ? 'Files: ' + fs.map(f => f.name).join(', ') : 'No other files.'; }
  }
}
