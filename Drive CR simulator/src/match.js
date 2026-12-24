// Driver Station strip + the official match flow (2026-12-15, the team's bug list: "the start position starts the TeleOp without my
// permission", "auto is always overridden by the TeleOp", "the official timer and scoring doesn't work as intended").
//
// Like a real Driver Station: nothing runs until YOU press INIT, and nothing moves until you press START.
//   * Your files sit in two slots, AUTO and TELEOP. A file goes in the slot its own annotation names (@Autonomous / @TeleOp).
//   * Free mode: INIT the slot you want, START it, STOP it. An autonomous runs 30 s and gets the AUTO score.
//   * Full match (FTC timing): AUTO 0:30 -> TRANSITION 0:08 (robot disabled) -> TELEOP 2:00. AUTO starts when you press START
//     after INIT (or START with an empty AUTO slot = the robot sits still for the 30 s). During the transition you INIT your TeleOp;
//     the TeleOp clock starts after the 8 s whatever you do (the field clock does not wait), and your TeleOp moves the robot from its START.
//     With no TeleOp file the robot stays idle in TELEOP.
// Scoring: AUTO (LEAVE + HIVE TIPs at 0:30) is carried into the final; TELEOP adds its own tips (only tips after AUTO) and the CELL count.

const AUTO_S = 30, TRANSITION_S = 8;
// (comments go first; a "//" or "@Autonomous" inside a text is not one)
const noComments = src => String(src || '').replace(/"(?:[^"\\\n]|\\.)*"|'(?:[^'\\\n]|\\.)*'|\/\*[\s\S]*?\*\/|\/\/[^\n]*/g, x => x[0] === '/' ? ' ' : x), noText = src => noComments(src).replace(/"(?:[^"\\\n]|\\.)*"/g, '""');
export const isAutoSource = src => /@Autonomous\b/.test(noText(src));
// a file with no OpMode in it (constants, a robot class, a base class): it belongs with the other files of the package
export const isHelperSource = src => { const s = noText(src); return !/@(?:Autonomous|TeleOp)\b/.test(s) && !/\bclass\s+\w+(?:\s*<[^{]*>)?\s+extends\s+(?:[\w.]+\.)?(?:Linear)?OpMode\b/.test(s.replace(/\babstract\s+(?:public\s+)?class\b[^{]*/g, '')); };
const opName = src => { const s = noComments(src); const m = /@(?:Autonomous|TeleOp)\s*\((?:[^()"]|"[^"]*")*?\bname\s*=\s*"([^"]*)"/.exec(s) || /\bclass\s+(\w+)/.exec(s); return m ? m[1] : '?'; };

// the class a file is about (its public one, else the first), and whether another file uses it
export const mainType = src => { const s = noText(src); return (/\bpublic\s+(?:(?:final|abstract)\s+)*(?:class|enum|interface)\s+(\w+)/.exec(s) || /\b(?:class|enum|interface)\s+(\w+)/.exec(s) || [])[1] || null; };
const uses = (src, name) => !!name && new RegExp('\\b' + name + '\\b').test(noText(src)), listed = src => /@(?:Autonomous|TeleOp)\b/.test(noText(src));

export class MatchFlow {
  constructor({ mt, java, codeUI, onReset }) {
    this.mt = mt; this.java = java; this.codeUI = codeUI; this.onReset = onReset || (() => {});
    this.phase = 'off'; this.slots = { auto: null, teleop: null }; this.active = null; this.tPhase = 0;
    this.build();
  }
  // ---------- slots
  put(src, fileName) {
    if (!mainType(src)) { this.mt.message = (fileName || 'That text') + ' has no Java class in it: nothing was loaded.'; return null; }
    const kind = isAutoSource(src) ? 'auto' : 'teleop', old = this.slots[kind], add = (s, f) => this.codeUI.addFile(f || mainType(s) + '.java', s);
    // no annotation: the Driver Station does not list it. It is a part of the package (a team's base class), unless there is nothing else to run
    if (this.codeUI.addFile && (isHelperSource(src) || fileName && !listed(src) && Object.values(this.slots).some(o => o && (listed(o.src) || uses(o.src, mainType(src)))))) { add(src, fileName); return 'extra'; }
    // the file that leaves the slot stays in the package when the new one uses it (RedAuto extends BlueAuto), or when it was only there because nothing else was
    if (this.codeUI.addFile && old && mainType(old.src) !== mainType(src) && (uses(src, mainType(old.src)) || !listed(old.src) && listed(src))) add(old.src, old.file);
    this.slots[kind] = { src, name: opName(src), file: fileName || '' };
    this.render(); return kind;
  }
  // the other files of the package, and the file in the other slot when this one uses it (a TeleOp that reads MyAuto.endX)
  packageFiles(kind) {
    const l = this.codeUI.extraFiles(this.codeUI.root.querySelector('#cx').value), o = this.slots[kind === 'auto' ? 'teleop' : 'auto'], t = o && mainType(o.src);
    if (o && [this.slots[kind], ...l].some(f => uses(f.src, t)) && !l.some(f => mainType(f.src) === t)) l.push({ name: t + '.java', src: o.src }); return l;
  }
  reset() { this.resetting = true; try { this.mt.reset(); this.onReset(); } finally { this.resetting = false; } }
  // someone else restarted the field (R, menu): a match in progress is over
  externalReset() {
    if (this.resetting) return;
    if (this.java.running) this.java.stop();
    this.active = null;
    this.phase = 'off';
    this.mt.disabled = false;
    this.mt.autoCarry = null;
    this.render();
  }
  canInit(kind) {
    if (this.java.running) return false;
    return this.phase === 'off' || this.phase === 'end' || (kind === 'auto' ? this.phase === 'pre'
      : this.phase === 'transition' || this.phase === 'teleop');
  }
  canStart() {
    if (this.phase === 'transition' || this.phase === 'end') return false;
    return this.java.running ? !this.java.started : this.phase === 'pre' && !this.slots.auto;
  }
  // ---------- INIT / START / STOP (the Driver Station's three buttons)
  init(kind) {
    const s = this.slots[kind], j = this.java, mt = this.mt;
    if (!s) { mt.message = 'No ' + (kind === 'auto' ? 'autonomous' : 'TeleOp') + ' file loaded: use Load in the Driver Station bar.'; return false; }
    // load() stops the current program, so validate every entry point first.
    if (!this.canInit(kind)) {
      mt.message = j.running ? 'Press STOP before changing programs.' : 'INIT unavailable in this match phase.';
      return false;
    }
    j.setExtraFiles(this.packageFiles(kind));
    if (!j.load(s.src)) { mt.message = (j.error || 'Could not load').split('\n')[0].slice(0, 200); this.render(); return false; }
    j.autoStartAfter = null;   // never starts by itself: START is yours
    if (this.phase === 'end') this.phase = 'off';   // a finished match is over: INIT starts free practice again
    if (this.phase === 'off') {
      if (kind === 'auto') { mt.setPractice(false); this.reset(); mt.autoLimit = AUTO_S; mt.t0 = null; j.onStart = () => { mt.t0 = mt.d.time; }; }
      else { j.onStart = null; if (mt.autoLimit || mt.over || !mt.practice) { mt.setPractice(true); mt.autoLimit = 0; mt.autoEnd = null; mt.autoCarry = null; mt.over = false; mt.disabled = false; mt.t0 = null; } }
    } else if (this.phase === 'pre' && kind === 'auto') j.onStart = () => this.beginAuto();
    else if ((this.phase === 'transition' || this.phase === 'teleop') && kind === 'teleop') j.onStart = null;
    else { mt.message = 'In a match: AUTO is INIT before the start, TeleOp during the transition.'; return false; }
    if (!j.start()) { mt.message = (j.error || 'Could not start').split('\n')[0].slice(0, 200); this.render(); return false; }
    this.active = kind; this.activeName = s.name; mt.message = 'INIT: ' + s.name + '. Press START (the button, Enter, or gamepad START).';
    if (this.phase === 'transition') mt.message = 'INIT complete. Wait for TELEOP before START.';
    this.render(); return true;
  }
  start() {
    const j = this.java, mt = this.mt;
    if (!this.canStart()) { mt.message = this.phase === 'transition' ? 'Wait for TELEOP before START.' : 'Press INIT before START.'; return; }
    if (j.running && !j.started) { j.pressStart(); if (this.phase === 'off' && mt.practice && mt.t0 === null) mt.t0 = mt.d.time;   /* practice: the stopwatch starts at START */ mt.message = 'RUNNING: ' + (this.activeName || 'your OpMode'); this.render(); return; }
    if (this.phase === 'pre' && !j.running) { this.beginAuto(); return; }   // (no autonomous: the robot sits still for the 30 s)
    mt.message = 'Nothing to START: press INIT first.';
  }
  stop() {
    if (!this.java.running && (this.phase === 'off' || this.phase === 'end')) return;   // nothing to stop: a finished score stays
    const ran = this.java.running; if (ran) this.java.stop();
    if (this.phase === 'transition' || ((this.phase === 'teleop' || this.phase === 'auto') && ran)) {   // like the Driver Station: STOP ends the program, the field clock runs on
      this.active = null; this.mt.message = this.phase === 'auto' ? 'Autonomous stopped, the match clock runs on: INIT your TeleOp after the 0:30, or press STOP again to end the match.' : this.phase === 'teleop' ? 'Program stopped, the match clock runs on. INIT and START again, or press STOP again to end the match.' : 'Stopped. INIT your TeleOp again before START.'; this.render(); return;
    }
    if (this.mt.t0 === null && this.phase !== 'teleop' && (this.phase !== 'off' || this.mt.autoLimit)) {   // stopped before START: nothing was played, so there is no score
      const mt = this.mt; mt.message = (this.phase === 'pre' ? 'Match' : 'AUTO') + ' stopped before START. INIT starts again.'; this.phase = 'off'; mt.disabled = false; mt.autoLimit = 0; mt.autoCarry = null; mt.setPractice(true);
    } else if (this.phase !== 'off' || this.mt.autoLimit) { const mt = this.mt; const auto = !!mt.autoLimit; if (this.phase !== 'teleop') mt.autoCarry = null; const inMatch = this.phase !== 'off'; this.phase = 'off'; mt.disabled = false; mt.endClock(); if (auto) mt.judgeAuto();   /* a stopped AUTO keeps its AUTO clock and AUTO score */ mt.message = (inMatch ? 'Match' : 'AUTO') + ' stopped. INIT starts again; R restarts the field.'; }
    else if (ran) this.mt.message = 'Stopped' + (this.activeName ? ': ' + this.activeName : '') + '. INIT starts again; R restarts the field.';
    this.active = null; this.render();
  }
  // ---------- the full match
  startMatch() {
    const mt = this.mt;
    if (this.java.running) this.java.stop();
    mt.setPractice(false); this.reset(); mt.autoCarry = null; mt.autoLimit = AUTO_S; mt.t0 = null; mt.disabled = true;
    this.phase = 'pre'; this.active = null;
    mt.message = this.slots.auto ? 'MATCH: INIT your autonomous, then START (AUTO 0:30 begins at START).' : 'MATCH: no autonomous loaded. START begins AUTO (the robot sits still for 0:30).';
    this.render();
  }
  beginAuto() { const mt = this.mt; this.phase = 'auto'; mt.disabled = !this.java.running; mt.autoLimit = AUTO_S; mt.t0 = mt.d.time; this.render(); }
  tick() {
    const mt = this.mt, j = this.java;
    if (mt.autoLimit && !j.running && mt.t0 !== null) mt.disabled = true;
    if (this.phase === 'auto' && mt.over) {
      if (j.running) j.stop();
      const s = mt.officialScore(); mt.autoCarry = { total: s.total, tips: mt.autoEnd ? mt.autoEnd.tips : mt.tips, rows: s.rows };
      this.phase = 'transition'; this.tPhase = mt.d.time; mt.disabled = true; mt.autoLimit = 0; mt.over = false; mt.t0 = null;
      mt.message = 'AUTO over: ' + s.total + ' pts. TRANSITION: INIT your TeleOp now (TeleOp starts in 8 s).'; this.render();
    } else if (this.phase === 'transition' && mt.d.time - this.tPhase >= TRANSITION_S - 1e-9) {
      this.phase = 'teleop'; mt.disabled = false; mt.over = false; mt.t0 = mt.d.time;
      mt.message = j.running ? (j.started ? 'TELEOP 2:00' : 'TELEOP 2:00 is running: press START for your OpMode.') : 'TELEOP idle. Load a file, then INIT and START.'; this.render();
    } else if (this.phase === 'teleop' && mt.over) {
      if (j.running) j.stop(); this.phase = 'end'; mt.message = 'MATCH OVER: final ' + mt.officialScore().total + ' pts.'; this.render();
    }
    if (this.phase === 'off' && this.active && !j.running) { this.active = null; this.render(); }
    this.refresh();
  }
  // the time the HUD shows (null = the sim's own clock)
  clockLeft() {
    const mt = this.mt;
    if (this.phase === 'pre' || (mt.autoLimit && mt.t0 === null)) return AUTO_S;
    if (this.phase === 'transition') return Math.max(0, TRANSITION_S - (mt.d.time - this.tPhase));
    return null;
  }
  banner() {
    return { pre: 'MATCH: INIT + START your autonomous (robot disabled until START)', auto: 'AUTO', transition: 'TRANSITION: robot disabled, INIT your TeleOp', teleop: 'TELEOP', end: 'MATCH OVER (final score bottom right)' }[this.phase] || null;
  }
  // ---------- the strip
  build() {
    const d = this.el = document.createElement('div'); d.id = 'dsbar';
    const st = document.createElement('style');
    st.textContent = `#dsbar{position:fixed;top:58px;left:0;right:0;margin:0 auto;box-sizing:border-box;width:fit-content;max-width:min(96vw,max(620px,calc(100vw - 690px)));z-index:5;display:flex;gap:6px;align-items:center;flex-wrap:wrap;justify-content:center;background:rgba(20,24,28,.86);border:1px solid #4a525c;border-radius:8px;padding:5px 8px;font:bold 12px system-ui,sans-serif;color:#e6e8ea}
@media (max-width:1279px){body:not(.touch) #dsbar{left:338px;max-width:620px}}
body.touch #dsbar{top:62px;max-width:96vw}body.touch #dsbar .wide{display:none}body.touch #dsbar [data-a],body.touch #dsbar label{padding:8px 10px!important}
@media (orientation:landscape){body.touch #dsbar{left:168px;right:240px;top:40px;max-width:none}}
body.touch #dsbar.run label,body.touch #dsbar.run [data-a^="i"]{display:none}`;   // (on a phone the bar shrinks while your code runs, so it does not hide the field)
    document.head.appendChild(st);
    for (const t of ['mousedown', 'wheel']) d.addEventListener(t, e => e.stopPropagation());
    document.body.appendChild(d);
    this.render();
  }
  render() {
    const d = this.el; if (!d) return;
    const j = this.java, s = this.slots, btn = (id, label, on, bg) => `<span data-a="${id}" style="cursor:${on ? 'pointer' : 'default'};padding:4px 9px;border-radius:5px;background:${on ? bg : '#3a3f45'};color:${on ? '#fff' : '#888'}">${label}</span>`;
    const slot = k => `<label style="cursor:pointer;padding:4px 8px;border:1px solid #5a636d;border-radius:5px" title="Load a .java file (its @Autonomous / @TeleOp annotation decides the slot)">${k === 'auto' ? 'AUTO' : 'TELEOP'}: <span style="color:#ffcf4a">${s[k] ? s[k].name.replace(/</g, '&lt;').slice(0, 28) : '(load .java)'}</span><input data-f="${k}" type="file" accept=".java,text/plain" style="display:none"></label>`;
    const inMatch = this.phase !== 'off' && this.phase !== 'end';
    const canInitA = !!s.auto && this.canInit('auto');
    const canInitT = !!s.teleop && this.canInit('teleop');
    const canStart = this.canStart(); d.classList.toggle('run', !!(j.running && j.started));
    d.innerHTML = `<span class="wide" style="color:#9fb3c8">DRIVER STATION</span>${slot('auto')}${btn('ia', 'INIT auto', canInitA, '#2d5f8a')}${slot('teleop')}${btn('it', 'INIT TeleOp', canInitT, '#2d5f8a')}${btn('go', '&#9654; START', canStart, '#1f6f43')}${btn('st', '&#9632; STOP', j.running || inMatch, '#8a2d2d')}
      <span class="wide" style="width:1px;height:20px;background:#5a636d"></span>${btn('m', inMatch ? 'MATCH: ' + this.phase.toUpperCase() : 'Full match<span class="wide"> (0:30 + 0:08 + 2:00)</span>', !inMatch, '#6a4fa0')}<span class="wide" style="color:#8decd2">Loaded files only</span><span id="dsst" style="color:#b8c4d0"></span>`;
    d.querySelectorAll('[data-a]').forEach(b => b.onclick = () => ({ ia: () => canInitA && this.init('auto'), it: () => canInitT && this.init('teleop'), go: () => canStart && this.start(), st: () => (j.running || inMatch) && this.stop(), m: () => !inMatch && this.startMatch() })[b.dataset.a]());
    d.querySelectorAll('input[data-f]').forEach(inp => inp.onchange = async e => { const f = e.target.files[0]; inp.value = ''; if (!f) return; const src = await f.text(); const k = this.put(src, f.name); if (!k) return; this.mt.message = k === 'extra' ? f.name + ' has no @TeleOp or @Autonomous in it: added to the other files of the package. ' + (j.running ? 'Press STOP, then INIT to use it.' : 'Press INIT to use it.') : f.name + ' loaded in the ' + (k === 'auto' ? 'AUTO' : 'TELEOP') + ' slot (' + (k === 'auto' ? 'it says @Autonomous' : /@TeleOp\b/.test(noComments(src)) ? 'it says @TeleOp' : 'it has no @Autonomous or @TeleOp line') + '). ' + (j.running ? this.activeName + ' is still loaded in the robot: press STOP, then INIT.' : 'Press INIT.'); });
    this.refresh(true);
  }
  refresh(force) {
    const el = this.el && this.el.querySelector('#dsst'); if (!el) return;
    const j = this.java, txt = j.running ? (j.started ? 'RUNNING ' : 'INIT ') + (j.tr ? j.tr.className : '') : (this.phase === 'off' ? 'stopped' : '');
    if (force || el.textContent !== txt) el.textContent = txt;
    const key = (j.running ? 1 : 0) + ':' + (j.started ? 1 : 0) + ':' + this.phase;
    if (!force && key !== this.lastKey) { this.lastKey = key; this.render(); } else this.lastKey = key;
  }
}
