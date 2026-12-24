// Drive CR bug reports: a "Report a bug" button. The report = the person's note + logs gathered automatically
// (console errors/warnings/messages, page errors, what the sim and your OpMode were doing, browser and screen),
// optionally their Java code. It is saved in this page's shared database (collection "bugs"), which Claude reads to fix the bug.
// People who can't write there (signed out, or view-only on the public link) get Copy / Download instead, to send by hand.
export const BUILD = 'drivecr-2026-12-22';
const LOG = [], MAXLOG = 250;
const push = (kind, args) => {
  let s; try { s = [...args].map(a => a instanceof Error ? (a.stack || a.message) : typeof a === 'object' ? JSON.stringify(a) : String(a)).join(' '); } catch (e) { s = String(args[0]); }
  LOG.push([+(performance.now() / 1000).toFixed(2), kind, s.slice(0, 400)]); if (LOG.length > MAXLOG) LOG.shift();
};
for (const k of ['error', 'warn', 'log', 'info']) { const o = console[k].bind(console); console[k] = (...a) => { push(k, a); o(...a); }; }
addEventListener('error', e => push('pageerror', [e.message + ' @ ' + (e.filename || '').replace(/^.*\//, '') + ':' + e.lineno]));
addEventListener('unhandledrejection', e => push('rejection', [e.reason && (e.reason.stack || e.reason.message) || String(e.reason)]));
export function logEvent(s) { push('sim', [s]); }

let fps = 0; { let n = 0, t0 = performance.now(); const f = (t) => { n++; if (t - t0 >= 1000) { fps = Math.round(n * 1000 / (t - t0)); n = 0; t0 = t; } requestAnimationFrame(f); }; requestAnimationFrame(f); }

export class BugReporter {
  constructor(ctx) {   // ctx: { mt, java, ll, codeUI, gfx, touch, match }
    this.ctx = ctx; this.lastMsgs = [];
    const btn = this.btn = document.createElement('div');
    Object.assign(btn.style, { position: 'fixed', right: '232px', bottom: '8px', zIndex: 5, background: '#7a2c2c', color: '#fff', font: 'bold 12px system-ui,sans-serif', padding: '6px 10px', borderRadius: '6px', cursor: 'pointer', boxShadow: '0 1px 4px rgba(0,0,0,.4)' });
    btn.textContent = '\u{1F41E} Report a bug'; btn.title = 'Tell us what went wrong: your note + logs are sent automatically';
    btn.onclick = () => this.open(); document.body.appendChild(btn);
    if (ctx.touch && ctx.touch.active) btn.style.display = 'none';   // (phones: it is in the menu)
  }
  noteMessage(m) { if (m && this.lastMsgs[this.lastMsgs.length - 1] !== m) { this.lastMsgs.push(m); if (this.lastMsgs.length > 15) this.lastMsgs.shift(); } }
  collect(includeCode) {
    const { mt, java, ll, codeUI, gfx } = this.ctx, safe = f => { try { return f(); } catch (e) { return 'n/a: ' + e.message; } };
    return {
      build: BUILD, page: location.href.replace(/[?#].*$/, '') + location.search, when: new Date().toISOString(),
      browser: navigator.userAgent, screen: innerWidth + 'x' + innerHeight + ' @' + devicePixelRatio, touch: !!(this.ctx.touch && this.ctx.touch.active), fps,
      sim: safe(() => ({ time: +mt.d.time.toFixed(2), practice: mt.practice, auto: !!mt.autoLimit, over: !!mt.over, codeMode: !!mt.codeMode,
        pose: mt.pose().map(v => +v.toFixed(3)), pinpoint: mt.pinpoint ? mt.pinpoint.pose().map(v => +v.toFixed(3)) : null, turretDeg: +mt.turretDeg().toFixed(1),
        rpm: Math.round(mt.shooterRpm ? mt.shooterRpm() : 0), score: mt.officialScore ? mt.officialScore().total : null, physics: mt.physicsMode, gfx })),
      opmode: safe(() => java ? { name: java.tr ? java.tr.className : null, running: java.running, started: java.started, error: java.error || null,
        unknown: java.unknown ? [...java.unknown] : [], mapping: java.devices && java.devices.size ? java.mapping() : [], telemetry: (java.shown || []).slice(0, 30), pad2: !!java.pad2Mode, config: java.configName || null } : null),
      limelight: safe(() => ll ? { pipeline: ll.pipeline, frames: ll.frameNo, running: ll.running, tags: ll.last && ll.last.fids ? ll.last.fids.map(f => f.id ?? f) : [], error: ll.err || null } : null),
      messages: this.lastMsgs.slice(), log: LOG.slice(),
      javaCode: includeCode ? safe(() => { const s = this.ctx.match.slots; return { running: java.src || null, auto: s.auto ? s.auto.src : null, teleop: s.teleop ? s.teleop.src : null, otherFiles: codeUI.root.querySelector('#cx').value || null }; }) : null,
    };
  }
  open() {
    if (this.box) { this.box.remove(); this.box = null; }
    const box = this.box = document.createElement('div');
    Object.assign(box.style, { position: 'fixed', left: '50%', top: '50%', transform: 'translate(-50%,-50%)', zIndex: 50, width: 'min(520px, 94vw)', background: '#16191c', color: '#e6edf2',
      font: '14px system-ui,sans-serif', padding: '16px', borderRadius: '10px', boxShadow: '0 6px 30px rgba(0,0,0,.6)', border: '1px solid #3a4046' });
    box.innerHTML = `<div style="font-weight:700;font-size:16px;margin-bottom:6px">Report a bug</div>
<div style="color:#9fb0bd;font-size:12px;margin-bottom:8px">What happened, and what did you expect? The logs (errors, what the sim and your OpMode were doing, your browser) are attached automatically. People with edit access to this page can read reports.</div>
<textarea id="brn" rows="5" style="width:100%;box-sizing:border-box;background:#0d0f11;color:#e6edf2;border:1px solid #3a4046;border-radius:6px;padding:8px;font:13px system-ui,sans-serif" placeholder="e.g. My auto stopped after 5 s and the robot drove into the wall"></textarea>
<label style="display:block;margin:8px 0;font-size:13px"><input id="brc" type="checkbox" checked> Include my Java code (helps reproduce it)</label>
<div style="display:flex;gap:8px;flex-wrap:wrap"><span id="brs" class="b" style="background:#1f6f43;padding:7px 12px;border-radius:6px;cursor:pointer;font-weight:700">Send report</span>
<span id="bry" style="background:#2b3036;padding:7px 12px;border-radius:6px;cursor:pointer">Copy</span><span id="brd" style="background:#2b3036;padding:7px 12px;border-radius:6px;cursor:pointer">Download</span>
<span id="brx" style="background:#2b3036;padding:7px 12px;border-radius:6px;cursor:pointer;margin-left:auto">Close</span></div>
<div id="brm" style="margin-top:8px;font-size:13px;color:#ffcf4a"></div>`;
    document.body.appendChild(box);
    const $ = s => box.querySelector(s), msg = t => { $('#brm').textContent = t; };
    box.addEventListener('keydown', e => e.stopPropagation());   // (typing must not drive the robot; a key let go in here must still count as let go)
    if (this.ctx.keys) this.ctx.keys.down.clear();
    const report = () => ({ note: $('#brn').value.trim().slice(0, 4000), ...this.collect($('#brc').checked) });
    $('#brx').onclick = () => { box.remove(); this.box = null; };
    $('#bry').onclick = async () => { try { await navigator.clipboard.writeText(JSON.stringify(report(), null, 1)); msg('Copied. Paste it to whoever looks after the sim.'); } catch (e) { msg('Copy failed: use Download.'); } };
    $('#brd').onclick = () => { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([JSON.stringify(report(), null, 1)], { type: 'application/json' })); a.download = 'drivecr_bug_' + Date.now() + '.json'; a.click(); };
    $('#brs').onclick = async () => {
      const r = report(); if (!r.note) { msg('Please write a short note first.'); return; }
      msg('Sending...');
      try {
        const use = window.claude && window.claude.use; if (!use) throw new Error('no database on this page view');
        const db = await Promise.race([use('db'), new Promise(res => setTimeout(() => res(null), 10000))]);
        if (!db) throw new Error('the page database is not available (signed out, or a view-only link)');
        const id = 'r' + Date.now().toString(36) + Math.random().toString(36).slice(2, 6);
        await db.doc('bugs/' + id).set({ ...r, status: 'new' });
        msg('Sent. Thank you! (report ' + id + ')'); $('#brn').value = '';
      } catch (e) { msg('Could not send it here (' + (e && e.message ? e.message : e) + '). Use Copy or Download and send it to whoever looks after the sim.'); }
    };
    setTimeout(() => $('#brn').focus(), 0);
  }
}
