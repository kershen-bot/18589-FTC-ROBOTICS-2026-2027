// Drive CR (Mojoko) in the browser: window, cameras, mouse, keys, HUD and the frame loop. UNVERIFIED for real-robot use.
import { loadHudFont } from './hudfont.js';
import * as THREE from '../vendor/three/three.module.js';
import { loadAll } from './loader.js';
import { World3D, parseVisuals } from './scene.js';

THREE.ColorManagement.enabled = false;
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

// the app's two fixed free cameras (ref/camera_poses.json) and the chase camera
export const FIELD_CAM = { lookat: [0.6, 0, 0], distance: 3.6235341863986874, azimuth: 180, elevation: -50.59933933652057, fovy: 65 };
export const DRIVER_CAM = { lookat: [0.45, 0.95, 0.2], distance: 2.3305364189387814, azimuth: 169.17254689617462, elevation: -36.92148626428182, fovy: 80 };

const FONT = '"DriveCR Mono", "Courier New", FreeMono, "Nimbus Mono PS", "Courier 10 Pitch", Courier, monospace';

loadHudFont();
export class CamRig {
  constructor(world, chassisBody, modelFovy) {
    this.world = world; this.chassis = chassisBody; this.modelFovy = modelFovy;
    this.cam = { type: 'free', lookat: [0, 0, 0], distance: 3, azimuth: 180, elevation: -50, fovy: 65 };
    this.k = 1; this.set(1);
  }
  set(k, data) {
    this.k = k;
    const c = this.cam;
    if (k === 1 || k === 4) {
      const v = k === 1 ? FIELD_CAM : DRIVER_CAM;
      c.type = 'free'; c.lookat = [...v.lookat]; this.freeLookat = [...v.lookat]; c.distance = v.distance; c.azimuth = v.azimuth; c.elevation = v.elevation; c.fovy = v.fovy;
    } else if (k === 2) {
      c.type = 'tracking'; c.distance = 1.7; c.elevation = -36; c.azimuth = 180; c.fovy = this.modelFovy;
    } else if (k === 3) {
      if (c.type === 'tracking') { c.lookat = [...(this.freeLookat || FIELD_CAM.lookat)]; }   // (the app's free camera keeps its own look-at point, not the robot)
      c.type = 'free';
    }
  }
  com(data) { const a = data.subtree_com, b = 3 * this.chassis; return [a[b], a[b + 1], a[b + 2]]; }
  drag(button, dx, dy, hpx, data) {
    const c = this.cam;
    if (button === 0) {
      if (this.k === 1 || this.k === 4) this.k = 3;
      c.azimuth -= 180 * dx / hpx;
      c.elevation = Math.max(-89, Math.min(89, c.elevation - 180 * dy / hpx));
    } else {
      if (this.k !== 3) this.set(3, data);
      const az = c.azimuth * Math.PI / 180, el = c.elevation * Math.PI / 180;
      const fwd = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
      const right = [Math.sin(az), -Math.cos(az), 0];
      const up = [right[1] * fwd[2] - right[2] * fwd[1], right[2] * fwd[0] - right[0] * fwd[2], right[0] * fwd[1] - right[1] * fwd[0]];
      const k = 2 * c.distance * Math.tan(c.fovy * Math.PI / 360) / hpx;
      for (let i = 0; i < 3; i++) c.lookat[i] += -right[i] * dx * k + up[i] * dy * k;
    }
  }
  zoom(wheel) {
    if (this.k === 1 || this.k === 4) this.k = 3;
    this.cam.distance = Math.max(0.2, Math.min(20, this.cam.distance * Math.pow(0.88, wheel)));
  }
  pose(data) {
    const c = this.cam;
    const lookat = c.type === 'tracking' ? this.com(data) : c.lookat;
    return { lookat, distance: c.distance, azimuth: c.azimuth, elevation: c.elevation, fovy: c.fovy };
  }
}

// keyboard like the app's Inputs.read: W/S forward, A/D strafe, Q/E turn (full turn 0.65), a 0.25 s ramp, Shift halves
export const KEY_RAMP_S = 0.25, TURN_MAX = 0.65;
export class KeyInputs {
  constructor() {
    this.down = new Set(); this.now = { forward: 0, strafe: 0, turn: 0 }; this.t = null; this.shift = false;
    addEventListener('keydown', e => { if (!e.repeat) this.down.add(e.code); this.shift = e.shiftKey; this.onKey && this.onKey(e); if (this.swallow(e)) e.preventDefault(); });
    addEventListener('keyup', e => { this.down.delete(e.code); this.shift = e.shiftKey; });
    addEventListener('blur', () => this.down.clear());
  }
  swallow(e) { return /^(Space|Tab|F[1-4]|F[6-9]|F10|Arrow.*)$/.test(e.code); }
  k(...codes) { return codes.some(c => this.down.has(c)) ? 1 : 0; }
  read(nowMs) {
    const sc = this.shift ? 0.5 : 1;
    const want = {
      forward: sc * (this.k('KeyW', 'ArrowUp') - this.k('KeyS', 'ArrowDown')),
      strafe: sc * (this.k('KeyD', 'ArrowRight') - this.k('KeyA', 'ArrowLeft')),
      turn: sc * TURN_MAX * (this.k('KeyE') - this.k('KeyQ')),
    };
    const dt = this.t === null ? 0 : Math.min(0.1, (nowMs - this.t) / 1000); this.t = nowMs;
    for (const key of Object.keys(want)) {
      const w = want[key]; let cur = this.now[key];
      if (w === 0 || cur * w < 0) cur = 0;
      if (w !== 0) cur = Math.sign(w) * Math.min(Math.abs(w), Math.abs(cur) + dt / KEY_RAMP_S);
      this.now[key] = cur;
    }
    return { ...this.now, intake: false, hold: true, slow: sc < 1, gamepad: false, assist: false, shoot: this.down.has('Space'), events: new Set() };
  }
}

// the 2D overlay drawn over the 3D view (the app's draw_single / draw_corner_hud, same colours)
export class Hud {
  constructor(canvas) { this.cv = canvas; this.g = canvas.getContext('2d'); }
  resize(w, h, dpr) { this.cv.width = Math.round(w * dpr); this.cv.height = Math.round(h * dpr); this.cv.style.width = w + 'px'; this.cv.style.height = h + 'px'; this.dpr = dpr; this.w = w; this.h = h; }
  font(px, bold = true) { this.g.font = `${bold ? 'bold ' : ''}${px}px ${FONT}`; }
  shade(x, y, w, h, a = 170) { this.g.fillStyle = `rgba(10,12,11,${a / 255})`; this.g.fillRect(x, y, w, h); }
  text(s, x, y, col) { const g = this.g; g.fillStyle = col; g.textBaseline = 'top'; g.fillText(s, x, y); }
  draw(st) {
    const g = this.g; g.setTransform(this.dpr, 0, 0, this.dpr, 0, 0); g.clearRect(0, 0, this.w, this.h);
    const ui = Math.max(0.6, Math.min(this.w / 1280, this.h / 720));
    const pd = 8 * ui, big = Math.round(28 * ui), mid = Math.round(17 * ui);
    const rgb = c => `rgb(${c[0]},${c[1]},${c[2]})`;
    let box = null;
    if (st.hud === 'corner') {
      const left = st.clockLeft;
      const t = st.practice ? `PRACTICE ${Math.floor(left / 60)}:${String(Math.floor(left % 60)).padStart(2, '0')}` : `${Math.floor(left / 60)}:${String(Math.floor(left % 60)).padStart(2, '0')}`;
      const col = st.practice ? [140, 210, 255] : (left < 15 ? [255, 90, 80] : [240, 240, 240]);
      const sub = `${st.pts} pts   ${st.nCell} in CELL   ${st.side}`;
      this.font(big); const a = g.measureText(t).width; const midT = 16.5 * ui; this.font(midT); const b = g.measureText(sub).width;
      const w = Math.max(a, b) + 2 * pd, lineA = big * 1.0, lineB = midT * 1.0;
      const x = this.w - w - pd, y = pd; box = { x, y: y + lineA + lineB + pd };
      this.shade(x, y, w, lineA + lineB + pd, 150);
      this.font(big); this.text(t, x + pd, y + pd / 2, rgb(col));
      this.font(midT); this.text(sub, x + pd, y + pd / 2 + lineA, 'rgb(250,210,70)');
    }
    // banners, top centre (on a narrow screen under the score box, not over it)
    let y = pd;
    this.font(mid);
    for (const [s, c] of st.banners) {
      const w = g.measureText(s).width;
      let x = (this.w - w) / 2 - pd; const h = mid * 1.15 + pd, bar = st.bar; if (box && x + w + 2 * pd > box.x) y = Math.max(y, box.y + 3 * ui);
      if (bar && y + h > bar.top && y < bar.bottom && x < bar.right && x + w + 2 * pd > bar.left) { y = bar.bottom + 4 * ui; x = Math.max(x, bar.left); }
      if (st.cam && x < st.cam.right + 6 && y < st.cam.bottom) x = st.cam.right + 6;   // (nor behind the camera view)   // (not behind the Driver Station bar)
      this.shade(x, y, w + 2 * pd, h, 160); this.text(s, x + pd, y + pd / 2, rgb(c)); y += h + 4 * ui;
    }
    // bottom left: message and hint
    const m2 = 10 * ui; let by = this.h - m2;
    this.font(mid);
    const room = (st.msgRight || this.w) - m2 - 2 * pd - 6 * ui;   // (up to the buttons at the bottom right: a long message gets smaller letters, then a second line)
    for (const [s, c] of [...st.msgs].reverse()) {
      let px = mid; this.font(px); while (px > 11 && g.measureText(s).width > room) this.font(--px);
      const lines = ['']; for (const q of s.split(' ')) { const n = lines[lines.length - 1] ? lines[lines.length - 1] + ' ' + q : q; if (lines[lines.length - 1] && g.measureText(n).width > room) lines.push(q); else lines[lines.length - 1] = n; }
      const many = lines.length > 1; if (many && by === this.h - m2) by = this.h - 3;
      for (const l of lines.reverse()) { const w = g.measureText(l).width, h = px * 1.15 + (many ? 2 : pd / 2); by -= h; this.shade(m2, by, w + 2 * pd, h, 160); this.text(l, m2 + pd, by + (many ? 1 : pd / 4), rgb(c)); }
      by -= 2 * ui;
    }
    this.msgTop = by;
  }
}
