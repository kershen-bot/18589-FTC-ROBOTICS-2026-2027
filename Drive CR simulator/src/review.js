// Drive CR browser copy: "Who is driving?" picker, drive logging, and the Driving Review (map, shots, pickups, turnaround, time per
// activity, stick use, and a best-effort "Better paths" estimate). Drives are saved per driver name in this browser. UNVERIFIED for real-robot use.
import { storedObject } from './profile.js';
const KEY = 'drivecr_drivers', LAST = 'drivecr_driver';
const store = () => { const o = storedObject(KEY); for (const k of Object.keys(o)) if (!o[k] || !Array.isArray(o[k].drives)) delete o[k]; return o; };
const save = (o) => { try { localStorage.setItem(KEY, JSON.stringify(o)); return true; } catch (e) { return false; } };
const ACT = ['Straight (forward/back)', 'Sideways', 'Turning', 'Shooting', 'Standing still'];
const ACT_COL = ['#7fd1a3', '#ffcf4a', '#7fb2ff', '#ff8a70', '#6b727a'];

export class DriveLog {
  constructor(mt) { this.mt = mt; this.driver = 'Guest'; this.begin(); }
  begin() {
    this.on = false; this.t0 = null; this.lastT = this.mt.time; this.samples = []; this.events = []; this.act = [0, 0, 0, 0, 0]; this.stick = { f: 0, s: 0, t: 0, full: 0, n: 0 };
    this.prevHeld = this.mt.heldCount(); this.prevShots = this.mt.shots || 0; this.prevPts = this.mt.bluePoints()[0]; this.lastSampleT = -9; this.lastShotT = -9; this.pickups = 0; this.volleys = 0;
    this.base = { shots: this.mt.shots || 0, pts: this.mt.officialScore().total };   // what was already there when this drive began
    this.mode = this.mt.practice ? 'practice' : 'match';
  }
  tick(c) {
    const mt = this.mt, dt = mt.time - this.lastT; this.lastT = mt.time;
    if (dt <= 0 || dt > 0.5) return;
    const moving = Math.abs(c.forward) > 0.05 || Math.abs(c.strafe) > 0.05 || Math.abs(c.turn) > 0.05;
    if (!this.on) { if (moving || c.shoot) { this.on = true; this.t0 = mt.time; this.mode = mt.practice ? 'practice' : 'match'; } else return; }
    const f = Math.abs(c.forward), s = Math.abs(c.strafe), r = Math.abs(c.turn) / 0.65;
    let a = 4;
    if (c.shoot) a = 3; else if (moving) a = (r > f && r > s) ? 2 : (s > f ? 1 : 0);
    this.act[a] += dt;
    const k = this.stick; k.f += f * dt; k.s += s * dt; k.t += r * dt; k.n += dt; if (Math.max(f, s, r) > 0.9) k.full += dt;
    const [x, y, h] = mt.pose(), t = mt.time - this.t0;
    if (t - this.lastSampleT >= 0.1) { this.samples.push([t, x, y, a]); this.lastSampleT = t; }
    const held = mt.heldCount(); if (held > this.prevHeld) { this.pickups += held - this.prevHeld; this.events.push([t, 'P', x, y]); } this.prevHeld = held;
    const shots = mt.shots || 0; if (shots < this.prevShots) this.prevShots = this.base.shots = shots;
    if (shots > this.prevShots) { if (t - this.lastShotT > 1.5) { this.volleys++; this.events.push([t, 'S', x, y]); } this.lastShotT = t; this.prevShots = shots; }
    const pts = mt.bluePoints()[0]; if (pts > this.prevPts) this.events.push([t, 'G', x, y, pts - this.prevPts]); this.prevPts = pts;
  }
  elapsed() { return this.on ? this.mt.time - this.t0 : 0; }
  summary() {
    const mt = this.mt; if (!this.on || this.samples.length < 5) return null;
    const dur = this.samples[this.samples.length - 1][0], cell = mt.bluePoints()[1], pts = Math.max(0, mt.officialScore().total - this.base.pts);
    const seg = (a, b) => { let L = 0; for (let i = 1; i < this.samples.length; i++) { const p = this.samples[i - 1], q = this.samples[i]; if (q[0] > a && p[0] < b) L += Math.hypot(q[1] - p[1], q[2] - p[2]); } return L; };
    const totalPath = seg(-1, 1e9), moveT = Math.max(1, this.act[0] + this.act[1] + this.act[2]), speed = Math.max(0.2, totalPath / moveT);
    const pe = this.events.filter(e => e[1] === 'P' || e[1] === 'S'), legs = [];
    for (let i = 1; i < pe.length; i++) {
      const A = pe[i - 1], B = pe[i]; if (A[1] === B[1] && A[1] === 'P') continue;
      const path = seg(A[0], B[0]), chord = Math.hypot(B[2] - A[2], B[3] - A[3]), waste = Math.max(0, path - 1.15 * chord - 0.1);
      legs.push({ from: A[1] === 'P' ? 'pickup' : 'shot', to: B[1] === 'P' ? 'pickup' : 'shot', t: A[0], len: path, chord, waste, secs: waste / speed });
    }
    const saved = legs.reduce((a, l) => a + l.secs, 0);
    const p2s = []; for (const e of this.events) if (e[1] === 'S') { const prev = [...this.events].filter(q => q[1] === 'P' && q[0] < e[0]).pop(); if (prev) p2s.push(e[0] - prev[0]); }
    const vs = this.events.filter(e => e[1] === 'S').map(e => e[0]), gaps = vs.slice(1).map((v, i) => v - vs[i]);
    const avg = a => a.length ? a.reduce((x, y) => x + y, 0) / a.length : null, n = Math.max(0.001, this.stick.n);
    const path = []; let lastK = -1; for (const s of this.samples) { const k = Math.floor(s[0] / 0.2); if (k !== lastK) { lastK = k; path.push([Math.round(s[1] * 100), Math.round(s[2] * 100), s[3]]); } }
    return { id: Date.now(), when: new Date().toISOString(), driver: this.driver, mode: this.mode, dur: +dur.toFixed(1), pts, cell, shots: Math.max(0, (mt.shots || 0) - this.base.shots), volleys: this.volleys, pickups: this.pickups,
      act: this.act.map(v => +v.toFixed(1)), stick: { f: +(this.stick.f / n).toFixed(2), s: +(this.stick.s / n).toFixed(2), t: +(this.stick.t / n).toFixed(2), full: +(this.stick.full / n).toFixed(2) },
      distance: +totalPath.toFixed(1), speed: +speed.toFixed(2), turnaround: { pickupToShot: avg(p2s), volleyGap: avg(gaps) },
      better: { saved: +saved.toFixed(1), legs: legs.sort((a, b) => b.secs - a.secs).slice(0, 3).map(l => ({ ...l, len: +l.len.toFixed(2), chord: +l.chord.toFixed(2), secs: +l.secs.toFixed(1), t: +l.t.toFixed(1) })) },
      events: this.events.map(e => [+e[0].toFixed(1), e[1], Math.round(e[2] * 100), Math.round(e[3] * 100)]), path };
  }
  finish() {
    const s = this.summary(); this.begin();
    if (!s || s.dur < 8) return null;
    const o = store(); const d = o[this.driver] || (o[this.driver] = { drives: [] }); d.drives.unshift(s); d.drives = d.drives.slice(0, 20);
    save(o); this.last = s; return s;
  }
}

const css = `
#rev{position:fixed;inset:0;display:none;z-index:31;background:rgba(14,16,18,.95);color:#e6e8ea;font:14px "DejaVu Sans",Verdana,Arial,sans-serif;overflow:auto}
#rev.on{display:block}#rev .w{max-width:1100px;margin:0 auto;padding:16px 18px 40px}
#rev h1{margin:0 0 4px;font-size:25px;color:#ffcf4a}#rev h2{margin:18px 0 6px;font-size:16px}#rev .dim{color:#9aa0a8}
#rev .b{display:inline-block;padding:8px 14px;margin:4px 8px 4px 0;border-radius:8px;border:1px solid #4a525c;background:#2c333c;color:#f0f2f4;font-weight:bold;cursor:pointer;user-select:none}
#rev .b:hover{background:#38414c}#rev .go{background:#2f6f5a;border-color:#52c59c}#rev .sel{background:#28594d;border-color:#52c59c}
#rev input{background:#14171b;color:#f0f2f4;border:1px solid #4a525c;border-radius:8px;padding:9px 12px;font:15px inherit;min-width:220px}
#rev .grid{display:grid;grid-template-columns:minmax(260px,420px) 1fr;gap:18px;align-items:start}@media(max-width:800px){#rev .grid{grid-template-columns:1fr}}
#rev table{border-collapse:collapse;width:100%}#rev td{padding:4px 8px;border-bottom:1px solid #2c333c}#rev td:last-child{text-align:right;font-weight:bold}
#rev .bar{height:10px;border-radius:5px;display:inline-block;vertical-align:middle}
#rev .card{background:#20252c;border:1px solid #3a4048;border-radius:10px;padding:10px 14px;margin:8px 0}
`;
export class ReviewScreen {
  constructor(log, mt) {
    this.log = log; this.mt = mt; this.open = false; this.pick = false;
    const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
    this.root = document.createElement('div'); this.root.id = 'rev'; document.body.appendChild(this.root);
    for (const t of ['keydown', 'keyup', 'keypress']) this.root.addEventListener(t, e => { e.stopPropagation(); if (t === 'keydown' && e.key === 'Escape' && !this.pick) this.hide(); });
    for (const t of ['mousedown', 'wheel']) this.root.addEventListener(t, e => e.stopPropagation());
    this.sel = null;
  }
  get shown() { return this.open || this.pick; }
  hide() { this.open = false; this.root.className = ''; }
  // ---- who is driving ----
  askDriver(then) {
    this.pick = true; this.root.className = 'on';
    const names = Object.keys(store()); let last = ''; try { last = localStorage.getItem(LAST) || ''; } catch (e) { /* no storage */ }
    this.root.innerHTML = `<div class="w" style="max-width:640px;padding-top:9vh"><h1>Who is driving?</h1><div class="dim">Pick your name so your drives are saved under you in this browser. (UNVERIFIED for real-robot use.)</div>
<div style="margin:16px 0">${names.map(n => `<span class="b ${n === last ? 'go' : ''}" data-n="${n.replace(/"/g, '&quot;')}">${n.replace(/</g, '&lt;')}</span>`).join('')}</div>
<div><input id="rn" placeholder="Type a new name" maxlength="24"> <span class="b go" id="rg">Start</span> <span class="b" id="rguest">Guest (not saved by name)</span></div></div>`;
    const go = n => { n = (n || '').trim().slice(0, 24) || 'Guest'; this.log.driver = n; try { localStorage.setItem(LAST, n); } catch (e) { /* no storage */ } this.pick = false; this.root.className = ''; this.log.begin(); then && then(n); };
    this.root.querySelectorAll('[data-n]').forEach(e => e.onclick = () => go(e.dataset.n));
    this.root.querySelector('#rg').onclick = () => go(this.root.querySelector('#rn').value);
    this.root.querySelector('#rguest').onclick = () => go('Guest');
    const inp = this.root.querySelector('#rn'); inp.addEventListener('keydown', e => { if (e.key === 'Enter') go(inp.value); }); setTimeout(() => inp.focus(), 50);
  }
  // ---- the review ----
  show(which) {
    this.open = true; this.root.className = 'on';
    const o = store(), list = (o[this.log.driver] && o[this.log.driver].drives) || [];
    const cur = this.log.summary(); this.cur = cur;
    const all = cur ? [{ ...cur, live: true }, ...list] : list;
    if (which !== undefined) this.sel = which; if (this.sel === null || this.sel >= all.length) this.sel = 0;
    const d = all[this.sel];
    const mmss = s => `${Math.floor(s / 60)}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
    let body = '';
    if (!d) body = `<div class="card">No drive yet. Run your OpMode and drive for a few seconds, then open this again. Drives are saved when you press R, restart, or the match ends.</div>`;
    else {
      const W = 380, M = (v) => v; const px = y => (y / 100 + 1.83) / 3.66 * W, py = x => (x / 100 + 1.83) / 3.66 * W;
      const segs = []; for (let i = 1; i < d.path.length; i++) { const p = d.path[i - 1], q = d.path[i]; segs.push(`<line x1="${px(p[1]).toFixed(1)}" y1="${py(p[0]).toFixed(1)}" x2="${px(q[1]).toFixed(1)}" y2="${py(q[0]).toFixed(1)}" stroke="${ACT_COL[q[2]]}" stroke-width="3" stroke-linecap="round"/>`); }
      const marks = d.events.map(e => e[1] === 'P' ? `<circle cx="${px(e[3]).toFixed(1)}" cy="${py(e[2]).toFixed(1)}" r="5" fill="#7fd1a3" stroke="#fff"/>` : e[1] === 'S' ? `<rect x="${(px(e[3]) - 5).toFixed(1)}" y="${(py(e[2]) - 5).toFixed(1)}" width="10" height="10" fill="#ffcf4a" stroke="#fff"/>` : '').join('');
      const tot = Math.max(1, d.act.reduce((a, b) => a + b, 0));
      const hot = d.better.legs.map(l => `<tr><td>${l.from} to ${l.to} at ${mmss(l.t)}</td><td>${l.len.toFixed(1)} m driven, ${l.chord.toFixed(1)} m direct: about ${l.secs.toFixed(1)} s</td></tr>`).join('');
      const tips = [];
      if (d.act[4] / tot > 0.35) tips.push('You stood still for ' + Math.round(100 * d.act[4] / tot) + '% of the drive: plan the next move while the shooter spins up.');
      if (d.act[1] / tot > 0.25) tips.push('Sideways driving was ' + Math.round(100 * d.act[1] / tot) + '% of the time: turn the robot toward where you are going, then drive straight.');
      if (d.stick.full < 0.15 && d.dur > 20) tips.push('The robot was rarely near top speed: driving faster would shorten the trips.');
      body = `<div class="grid"><div><svg width="${W}" height="${W}" viewBox="0 0 ${W} ${W}" style="background:#1d2a22;border:1px solid #3a4048;border-radius:8px;max-width:100%"><rect x="1" y="1" width="${W - 2}" height="${W - 2}" fill="none" stroke="#52605a"/>${segs.join('')}${marks}<text x="${W / 2}" y="${W - 6}" fill="#9aa0a8" font-size="11" text-anchor="middle">driver's side (bottom): you look up the field</text></svg>
<div class="dim" style="margin-top:6px">Line colours: ${ACT.map((a, i) => `<span style="color:${ACT_COL[i]}">${a}</span>`).join(', ')}. Green dot = pickup, gold square = start of a volley.</div></div>
<div><table><tr><td>Driver / mode</td><td>${String(d.driver).replace(/</g, '&lt;')} / ${d.mode}${d.live ? ' (this drive so far)' : ''}</td></tr><tr><td>Length of drive</td><td>${mmss(d.dur)}</td></tr><tr><td>Points / in CELL</td><td>${d.pts} / ${d.cell}</td></tr>
<tr><td>Shots / volleys</td><td>${d.shots} / ${d.volleys}</td></tr><tr><td>POLLEN picked up</td><td>${d.pickups}</td></tr>
<tr><td>Turnaround: pickup to shot</td><td>${d.turnaround.pickupToShot == null ? '-' : d.turnaround.pickupToShot.toFixed(1) + ' s'}</td></tr><tr><td>Turnaround: volley to volley</td><td>${d.turnaround.volleyGap == null ? '-' : d.turnaround.volleyGap.toFixed(1) + ' s'}</td></tr>
<tr><td>Distance driven / average speed</td><td>${d.distance.toFixed(1)} m / ${d.speed.toFixed(2)} m/s</td></tr></table>
<h2>Time per activity</h2><table>${ACT.map((a, i) => `<tr><td><span class="bar" style="width:${Math.round(150 * d.act[i] / tot)}px;background:${ACT_COL[i]}"></span> ${a}</td><td>${d.act[i].toFixed(0)} s (${Math.round(100 * d.act[i] / tot)}%)</td></tr>`).join('')}</table>
<h2>Speed used (estimate)</h2><table><tr><td>Average forward / back</td><td>${Math.round(100 * d.stick.f)}%</td></tr><tr><td>Average sideways</td><td>${Math.round(100 * d.stick.s)}%</td></tr><tr><td>Average turning</td><td>${Math.round(100 * d.stick.t)}%</td></tr><tr><td>Time near top speed</td><td>${Math.round(100 * d.stick.full)}%</td></tr></table></div></div>
<h2>Better paths (an estimate)</h2><div class="card">${d.better.legs.length ? `Straighter trips between pickups and shots could save about <b>${d.better.saved.toFixed(0)} s</b> in this drive. Biggest detours:<table>${hot}</table>` : 'Not enough pickups and shots in this drive to compare trips.'}
${tips.length ? '<ul>' + tips.map(t => `<li>${t}</li>`).join('') + '</ul>' : ''}<div class="dim">Estimate only: it compares each trip with a straight line (plus 15%), at your average driving speed. It is not the Mac/PC app's own analysis, so numbers will differ.</div></div>`;
    }
    this.root.innerHTML = `<div class="w"><h1>Driving Review</h1><div class="dim">${this.log.driver.replace(/</g, '&lt;')}'s drives, saved in this browser. UNVERIFIED for real-robot use. Press Esc to go back.</div>
<div style="margin:8px 0">${all.slice(0, 12).map((x, i) => `<span class="b ${i === this.sel ? 'sel' : ''}" data-i="${i}">${x.live ? 'This drive' : new Date(x.when).toLocaleString([], { month: 'short', day: 'numeric', hour: 'numeric', minute: '2-digit' }) + ' (' + x.pts + ' pts)'}</span>`).join('')}</div>${body}
<div><span class="b" id="rwho">Change driver</span><span class="b" id="rdel">Delete my saved drives</span><span class="b go" id="rback">Back to the game (Esc)</span></div></div>`;
    this.root.querySelectorAll('[data-i]').forEach(e => e.onclick = () => this.show(+e.dataset.i));
    this.root.querySelector('#rback').onclick = () => this.hide();
    this.root.querySelector('#rwho').onclick = () => { this.hide(); this.askDriver(); };
    this.root.querySelector('#rdel').onclick = () => { const o = store(); delete o[this.log.driver]; save(o); this.show(0); };
  }
}
