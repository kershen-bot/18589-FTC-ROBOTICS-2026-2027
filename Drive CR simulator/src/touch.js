// Touch controls for phones and tablets: a drive stick on the left (forward / back / strafe), a turn stick on the right,
// gamepad1's buttons and D-pad (held while touched), BACK and MENU (START is in the Driver Station bar).
// Shown only on touch screens. Multi-touch: each finger is tracked by its pointer id.
export class TouchControls {
  constructor(opts = {}) {
    this.state = { fwd: 0, strafe: 0, turn: 0, down: new Set() };
    this.onMenu = opts.onMenu || (() => {});
    this.active = false;
    const css = document.createElement('style');
    css.textContent = `.tc-stick{position:fixed;bottom:18px;width:150px;height:150px;border-radius:50%;background:rgba(255,255,255,.10);border:2px solid rgba(255,255,255,.35);z-index:20;touch-action:none}
.tc-knob{position:absolute;left:50%;top:50%;width:62px;height:62px;margin:-31px 0 0 -31px;border-radius:50%;background:rgba(255,207,74,.75);pointer-events:none}
.tc-btn{position:fixed;z-index:20;min-width:74px;height:54px;border-radius:27px;border:2px solid rgba(255,255,255,.5);background:rgba(20,24,28,.65);color:#fff;font:bold 14px system-ui,sans-serif;touch-action:none;user-select:none;-webkit-user-select:none}
.tc-pad{min-width:46px;width:46px;height:46px;border-radius:23px;padding:0}.tc-btn.on{background:rgba(47,111,90,.9);border-color:#52c59c}.tc-label{position:fixed;z-index:20;color:rgba(255,255,255,.7);font:11px system-ui,sans-serif;pointer-events:none}
@media(max-width:389px){.tc-dpad{transform:translateY(-104px)}}`;
    document.head.appendChild(css);
    this.els = [];
    const stick = (side, label, cb) => {
      const el = document.createElement('div'); el.className = 'tc-stick'; el.style[side] = '18px';
      const k = document.createElement('div'); k.className = 'tc-knob'; el.appendChild(k);
      const lb = document.createElement('div'); lb.className = 'tc-label'; lb.textContent = label; lb.style[side] = '24px'; lb.style.bottom = '172px';
      let id = null;
      const move = (e) => {
        const r = el.getBoundingClientRect(), R = r.width / 2;
        let x = (e.clientX - r.left - R) / R, y = (e.clientY - r.top - R) / R; const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; }
        k.style.transform = `translate(${x * R * 0.6}px,${y * R * 0.6}px)`; cb(x, y);
      };
      el.addEventListener('pointerdown', e => { id = e.pointerId; el.setPointerCapture(id); move(e); e.preventDefault(); });
      el.addEventListener('pointermove', e => { if (e.pointerId === id) { move(e); e.preventDefault(); } });
      const up = e => { if (e.pointerId !== id) return; id = null; k.style.transform = ''; cb(0, 0); };
      el.addEventListener('pointerup', up); el.addEventListener('pointercancel', up);
      this.els.push(el, lb); return el;
    };
    const dz = v => Math.abs(v) < 0.12 ? 0 : Math.sign(v) * ((Math.abs(v) - 0.12) / 0.88) ** 2;   // (dead zone + squared, like the gamepad)
    stick('left', 'DRIVE', (x, y) => { this.state.fwd = dz(-y); this.state.strafe = dz(x); });
    stick('right', 'TURN', (x, y) => { this.state.turn = dz(x); this.state.ry = dz(y); });
    const btn = (txt, right, bottom, down, up) => {
      const b = document.createElement('button'); b.className = 'tc-btn'; b.textContent = txt; b.style.right = right + 'px'; b.style.bottom = bottom + 'px';
      b.addEventListener('pointerdown', e => { try { b.setPointerCapture(e.pointerId); } catch (er) { /* pointer already up */ } down(b); e.preventDefault(); });
      if (up) { b.addEventListener('pointerup', () => up(b)); b.addEventListener('pointercancel', () => up(b)); }
      b.addEventListener('contextmenu', e => e.preventDefault());
      this.els.push(b); return b;
    };
    const pad = (txt, right, bottom, i) => { const b = btn(txt, right, bottom, b => { this.state.down.add(i); b.classList.add('on'); }, b => { this.state.down.delete(i); b.classList.remove('on'); }); b.classList.add('tc-pad'); return b; };
    [['LT', 6], ['RT', 7], ['LB', 4], ['RB', 5]].forEach(([t, i], k) => pad(t, 18 + 54 * (3 - k), 252, i));   // (a gamepad's button numbers)
    [['X', 2], ['Y', 3], ['A', 0], ['B', 1]].forEach(([t, i], k) => pad(t, 18 + 54 * (3 - k), 200, i));
    [['▲', 12, 66, 248], ['◀', 14, 18, 200], ['▼', 13, 66, 200], ['▶', 15, 114, 200]].forEach(([t, i, left, bottom]) => { const b = pad(t, 0, bottom, i); b.style.right = 'auto'; b.style.left = left + 'px'; b.classList.add('tc-dpad'); });
    { const mid = (b, w) => { b.style.right = 'auto'; b.style.left = `calc(50% - ${w / 2}px)`; b.style.minWidth = b.style.width = w + 'px'; b.style.padding = '0'; b.style.fontSize = '10px'; b.style.height = '44px'; }; mid(btn('MENU', 0, 18, () => this.onMenu()), 46); mid(pad('BACK', 0, 70, 8), 46); }
    for (const e of this.els) { e.style.display = 'none'; document.body.appendChild(e); }
  }
  show(on) { this.active = on; document.body.classList.toggle('touch', !!on); for (const e of this.els) e.style.display = on ? '' : 'none'; }
  // what an OpMode's gamepad1 sees from the touch sticks (left stick y is + down, like a real gamepad)
  pad() { const s = this.state; return { axes: [s.strafe, -s.fwd, s.turn, s.ry || 0], buttons: Array.from({ length: 17 }, (_, i) => ({ pressed: s.down.has(i), value: s.down.has(i) ? 1 : 0 })), connected: true }; }
}
