// Drive CR browser copy: tools for the main menu (replay recorder, telemetry panel, graphics settings). UNVERIFIED for real-robot use.
export class Recorder {
  constructor(model, seconds = 30, fps = 30) {
    this.nb = model.nbody; this.cap = seconds * fps; this.dt = 1 / fps; this.acc = 0;
    this.xp = new Float32Array(this.cap * this.nb * 3); this.xm = new Float32Array(this.cap * this.nb * 9); this.sc = new Float32Array(this.cap * this.nb * 3);
    this.t = new Float32Array(this.cap); this.n = 0; this.head = 0; this.playing = false;
  }
  tick(data, wall, simTime) {
    this.acc += wall; if (this.acc < this.dt) return; this.acc %= this.dt;
    const i = this.head, nb = this.nb;
    this.xp.set(data.xpos.subarray(0, 3 * nb), i * nb * 3); this.xm.set(data.xmat.subarray(0, 9 * nb), i * nb * 9); this.sc.set(data.subtree_com.subarray(0, 3 * nb), i * nb * 3);
    this.t[i] = simTime; this.head = (i + 1) % this.cap; this.n = Math.min(this.n + 1, this.cap);
  }
  get length() { return this.n; }
  index(k) { return (this.head - this.n + k + this.cap * 2) % this.cap; }     // k = 0 is the oldest frame
  frame(k) {
    const i = this.index(Math.max(0, Math.min(this.n - 1, k))), nb = this.nb;
    return { xpos: this.xp.subarray(i * nb * 3, (i + 1) * nb * 3), xmat: this.xm.subarray(i * nb * 9, (i + 1) * nb * 9), subtree_com: this.sc.subarray(i * nb * 3, (i + 1) * nb * 3), time: this.t[i] };
  }
  clear() { this.n = 0; this.head = 0; this.acc = 0; }
}

export class Telemetry {
  constructor() {
    this.el = document.createElement('div');
    Object.assign(this.el.style, { position: 'fixed', left: '8px', top: '8px', display: 'none', zIndex: 4, background: 'rgba(10,12,11,.72)', color: '#dfe6e2', font: 'bold 13px "Courier New",Courier,FreeMono,monospace', padding: '8px 12px', borderRadius: '6px', whiteSpace: 'pre', pointerEvents: 'none', lineHeight: '17px' });
    document.body.appendChild(this.el); this.on = false; this.last = 0; this.frames = 0; this.fps = 0; this.fpsT = performance.now(); this.speed = 1;
  }
  toggle() { this.on = !this.on; this.el.style.display = this.on ? 'block' : 'none'; return this.on; }
  frame(now, mt, extra) {
    this.frames++;
    if (now - this.fpsT >= 1000) { this.fps = this.frames * 1000 / (now - this.fpsT); this.frames = 0; this.fpsT = now; this.speed = (mt.time - (this.simT0 ?? mt.time)) / ((now - this.fpsT) / 1000 + 1) ; this.simT0 = mt.time; }
    if (!this.on || now - this.last < 100) return; this.last = now;
    const [x, y, h] = mt.pose(), d = mt.d, ch = mt.chassis;
    const vx = d.cvel ? d.cvel[6 * ch + 3] : 0, vy = d.cvel ? d.cvel[6 * ch + 4] : 0;
    const nc = mt.bluePoints()[1], pts = mt.officialScore().total;
    const L = [
      'SIM TRUTH: the physics engine\'s own numbers, NOT on the robot (H hides)',
      `time        ${mt.time.toFixed(2)} s   (${extra.mode})`,
      `pose        x ${x.toFixed(3)}  y ${y.toFixed(3)}  hdg ${h.toFixed(1)}`,
      `speed       ${Math.hypot(vx, vy).toFixed(2)} m/s`,
      `wheels rpm  ${mt.wheels.map(w => (d.qvel[w.joint.vadr] * 9.5493).toFixed(0).padStart(4)).join(' ')}`,
      `shooter     ${mt.shooterRpm().toFixed(0)} rpm   turret ${mt.turretDeg().toFixed(1)} deg`,
      `held POLLEN ${mt.heldCount()}   blade ${mt.wedgePresetNow()}`,
      `score       ${pts} pts   ${nc} in CELL   tips ${mt.tips}   target ${mt.side()}`,
      `physics     ${mt.physicsMode}   dt ${(mt.dt * 1000).toFixed(3)} ms`,
      `frame rate  ${this.fps.toFixed(0)} fps   sim x${extra.slow}`,
    ];
    this.el.textContent = L.join('\n');
  }
}
