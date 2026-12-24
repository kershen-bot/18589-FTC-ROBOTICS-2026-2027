// Drive CR browser copy: the menu and the controls screen (F3, F1), drawn in HTML over the 3D view. UNVERIFIED for real-robot use.
const css = `
#ui{position:fixed;inset:0;display:none;font:15px "DejaVu Sans",Verdana,Arial,sans-serif;color:#e6e8ea;z-index:30}
#ui.on{display:block}#ui .bg{position:absolute;inset:0;background:#181b20}#ui.glass .bg{background:rgba(14,16,18,.72)}
#ui .pn{position:absolute;background:#20252c;border:1px solid #3a4048;border-radius:10px}
#ui h1{margin:0;font-size:27px;color:#ffcf4a}#ui h2{margin:0 0 10px;font-size:17px;color:#e6e8ea}
#ui .dim{color:#9aa0a8}#ui .gold{color:#ffcf4a;font-weight:bold}#ui .warn{color:#ff9a78}
#ui .pill{display:inline-block;padding:9px 16px;margin:4px 8px 4px 0;border-radius:8px;border:1px solid #4a525c;background:#2c333c;color:#f0f2f4;font-weight:bold;cursor:pointer;user-select:none}
#ui .pill:hover{background:#38414c}#ui .pill.on{background:#2f6f5a;border-color:#52c59c}#ui .pill.go{background:#4f8a6a;border-color:#7fd1a3}
#ui .card{padding:9px 12px;margin:6px 0;border-radius:9px;border:1px solid #3a4048;background:#272d34;cursor:pointer}
#ui .card.sel{background:#28594d;border-color:#52c59c}#ui .card b{font-size:16px}#ui .card small{display:block;color:#b8c0c8;margin-top:2px}
#ui .key{display:inline-block;box-sizing:border-box;min-width:36px;height:36px;line-height:34px;padding:0;margin:2px;text-align:center;border-radius:6px;background:#242a31;border:1px solid #444c56;color:#7c838c;font-size:12px;font-weight:bold}
#ui .key.hot{background:#3a444f;color:#fff;border-color:#78828e}
#ui .row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
#ui .tile{position:absolute;bottom:90px;width:156px;height:168px;background:#20252c;border:1px solid #3a4048;border-radius:9px;text-align:center;padding-top:8px;box-sizing:border-box}
#ui .tile .t{font-weight:bold;font-size:13px}#ui .tile .b{position:absolute;bottom:9px;left:0;right:0;font-size:13px}
#ui .tog{display:inline-block;width:44px;height:22px;border-radius:11px;background:#2a9460;position:relative}#ui .tog:after{content:"";position:absolute;right:3px;top:3px;width:16px;height:16px;border-radius:8px;background:#fff}
#ui img{max-width:100%}
#ui table.cfg{border-collapse:collapse;width:100%;font-size:13px}#ui .cfg th{text-align:left;color:#9aa0a8;font-weight:normal;padding:4px 10px;border-bottom:1px solid #3a4048}#ui .cfg td{padding:5px 10px;border-bottom:1px solid #2c333c}
`;
export class UI {
  constructor(mt, hooks) {
    this.mt = mt; this.h = hooks; this.screen = null; this.sel = 0;
    const st = document.createElement('style'); st.textContent = css; document.head.appendChild(st);
    this.root = document.createElement('div'); this.root.id = 'ui'; document.body.appendChild(this.root);
    this.root.addEventListener('mousedown', e => e.stopPropagation());
    this.root.addEventListener('wheel', e => e.stopPropagation());
  }
  get open() { return this.screen !== null; }
  show(name) { this.screen = name; this.render(); }
  close() { this.screen = null; this.root.className = ''; this.root.innerHTML = ''; this.h.onClose && this.h.onClose(); }
  key(e) {   // returns true if the key was used by a screen
    const k = e.code;
    if (!this.open) {
      if (k === 'Escape' || k === 'KeyM') { this.show('menu'); return true; }
      if (k === 'F1' || k === 'F3' || k === 'Tab') { this.from = null; this.show('controls'); return true; }
      if (k === 'F4') { this.from = null; this.show('config'); return true; }
      return false;
    }
    if (k === 'Escape') { (this.screen === 'about' || ((this.screen === 'controls' || this.screen === 'config') && this.from === 'menu')) ? this.show('menu') : this.close(); return true; }
    if (this.screen === 'controls' && /^(Enter|F1|F3|Tab)$/.test(k)) { this.close(); return true; }
    if (this.screen === 'menu') {
      const map = { Digit1: ['cam', 1], Digit2: ['cam', 2], Digit3: ['cam', 3], Digit4: ['cam', 4], KeyP: ['pause'], KeyH: ['telemetry'], KeyB: ['hud'] };
      if (map[k]) { this.h.act(...map[k]); this.render(); return true; }
      if (k === 'KeyR') { this.h.restart(); this.close(); return true; }
    }
    return true;
  }
  pill(label, on, fn, cls = '') { return { label, on, fn, cls }; }
  el(html) { const d = document.createElement('div'); d.innerHTML = html; return d; }
  bind(node, sel, fn) { node.querySelector(sel).addEventListener('click', fn); }
  render() {
    const mt = this.mt, r = this.root; r.className = 'on' + (this.screen === 'menu' || this.screen === 'about' ? ' glass' : '');
    if (this.screen === 'menu') {
      const st = this.h.state(), act = (n, v) => { this.h.act(n, v); this.render(); };
      r.innerHTML = `<div class="bg"></div><div class="pn" style="left:50%;top:3%;bottom:3%;transform:translateX(-50%);width:min(94vw,1020px);padding:18px 26px;overflow:auto">
        <div class="row" style="justify-content:space-between"><h1>DRIVE CR &nbsp;<span style="font-size:17px;color:#e6e8ea">main menu</span></h1><span class="dim">UNVERIFIED for real-robot use</span></div>
        <div id="sec"></div></div>`;
      const sec = r.querySelector('#sec');
      const group = (title, note) => { const g = document.createElement('div'); g.innerHTML = `<h2 class="gold" style="margin:16px 0 4px">${title}</h2>${note ? `<div class="dim" style="margin-bottom:4px;font-size:13px">${note}</div>` : ''}`; sec.appendChild(g); return g; };
      const pill = (g, label, on, fn, cls = '') => { const p = document.createElement('span'); p.className = 'pill ' + (on ? 'on ' : '') + cls; p.textContent = label; p.onclick = fn; g.appendChild(p); return p; };
      let g = group('DRIVE');
      pill(g, 'Resume (Esc)', false, () => this.close(), 'go'); pill(g, 'Restart (R)', false, () => { this.h.restart(); this.close(); });
      pill(g, st.paused ? 'Paused: carry on (P)' : 'Pause (P)', st.paused, () => { act('pause'); });
      g = group('GAME');
      pill(g, 'Practice: no time limit', st.mode === 'practice', () => act('mode', 'practice')); pill(g, 'Full match: AUTO 0:30 + 0:08 + TELEOP 2:00', st.mode === 'match', () => { this.close(); this.h.act('mode', 'match'); });
      g.appendChild(document.createElement('br'));
      pill(g, 'POLLEN: ' + ({ teleop: '2 FLOWERs + floor', true: 'all on floor', false: 'all in FLOWERs' })[st.floor] + '  (click to change)', true, () => act('floor'));
      g.appendChild(this.el('<div class="dim">Full contact physics · 0.5 ms step</div>'));
      g = group('ROBOT', 'The team robot: CR Flat-plate blade. Only the .java files you load move it. Load them in the Driver Station bar at the top.');
      g = group('CAMERA');
      [[1, 'Field (1)'], [2, 'Chase robot (2)'], [3, 'Free: drag, wheel zoom (3)'], [4, 'Driver eyes (4)']].forEach(([k, l]) => pill(g, l, st.cam === k, () => act('cam', k)));
      g = group('TOOLS', 'Replay keeps the last 30 s. Slow motion helps to watch a shot.');
      pill(g, 'Simulator numbers (H), hidden while your code runs: ' + (st.telemetry ? 'on' : 'off'), st.telemetry, () => act('telemetry'));
      pill(g, 'Replay the last 30 s (' + st.replayLen.toFixed(0) + ' s recorded)', false, () => { this.close(); this.h.act('replay'); });
      pill(g, 'HUD (B): ' + st.hud, false, () => act('hud'));
      g.appendChild(document.createElement('br'));
      [1, 0.5, 0.25].forEach(v => pill(g, 'Speed x' + v, st.slow === v, () => act('slow', v)));
      pill(g, 'Compare a real-robot log (F10)', false, () => { this.close(); this.h.act('compare'); });
      pill(g, 'Copy pose + score to clipboard', false, () => act('copy'));
      g = group('GRAPHICS', 'If the page runs slowly or a tab crashes, turn shadows off and lower the sharpness.');
      pill(g, 'Shadows: ' + (st.shadows ? 'on' : 'off'), st.shadows, () => act('shadows'));
      [[1, 'Sharpness: full'], [0.75, 'Sharpness: 3/4'], [0.5, 'Sharpness: 1/2']].forEach(([v, l]) => pill(g, l, st.res === v, () => act('res', v)));
      g = group('DRIVER', 'Your drives are saved under your name in this browser.');
      pill(g, 'Who is driving: ' + (this.h.driverName ? this.h.driverName() : '') + ' (change)', false, () => this.h.pickDriver && this.h.pickDriver());
      pill(g, 'Driving Review (map, shots, time, better paths)', false, () => this.h.openReview && this.h.openReview());
      g = group('YOUR CODE', 'Change the robot settings or upload your own .java OpMode to test.');
      pill(g, 'Robot files & your Java code', false, () => this.h.openCode && this.h.openCode());
      g = group('HELP');
      pill(g, 'Keys and gamepad (F3)', false, () => { this.from = 'menu'; this.show('controls'); });
      pill(g, 'Robot config (F4)', false, () => { this.from = 'menu'; this.show('config'); });
      pill(g, 'Report a bug', false, () => { this.close(); this.h.act('bug'); });
      pill(g, 'About this copy', false, () => this.show('about'));
    } else if (this.screen === 'about') {
      r.innerHTML = `<div class="bg"></div><div class="pn" style="left:50%;top:6%;transform:translateX(-50%);width:min(92vw,760px);padding:22px 28px"><h1>About this copy</h1>
        <p>A browser simulator of the BIOBUZZ field and the team robot. MuJoCo runs the physics at a fixed 0.5 ms step.</p>
        <p><b class="gold">What moves the robot:</b> only the .java files you load. With no file loaded, the robot sits still.</p>
        <p><b class="gold">What your code can read:</b> the parts on the robot. Those are the Pinpoint odometry, motor encoders, hub IMU, colour sensors, battery voltage and the Limelight. The Limelight result is worked out from the simulated camera picture.</p>
        <p><b class="gold">Not tested on the robot yet:</b> the 18 mm TPU feeder wheels, and every number marked ESTIMATE on the code screen.</p>
        <p class="warn">UNVERIFIED for real-robot use. Private to the team.</p><span class="pill go" id="ok">Back</span></div>`;
      r.querySelector('#ok').onclick = () => this.show('menu');
    } else if (this.screen === 'controls') {
      const table = (h, rows) => `<table class="cfg"><tr>${h.map(x => `<th>${x}</th>`).join('')}</tr>${rows.map(a => `<tr>${a.map((c, i) => `<td${i ? '' : ' class="gold"'}>${c}</td>`).join('')}</tr>`).join('')}</table>`;
      const pad = [['W A S D or arrows', 'left_stick_x, left_stick_y', 'Left stick'], ['Q / E', 'right_stick_x', 'Right stick'], ['Shift (hold)', 'left stick at half', ''], ['Space', 'right_trigger', 'RT'], ['I', 'left_trigger', 'LT'], ['O', 'left_bumper', 'LB'], ['Z', 'right_bumper', 'RB'],
        ['J', 'a', 'A'], ['V', 'b', 'B'], ['X', 'x', 'X'], ['T', 'y', 'Y'], ['R / F / G / H', 'dpad_up / down / left / right', 'D-pad'], ['Backspace', 'back', 'Back'], ['Enter (after START)', 'start', 'Start']];
      const sim = [['Enter', 'START on the Driver Station (after INIT)'], ['F9', 'load an autonomous and INIT it'], ['F6', 'your keyboard or controller becomes gamepad2 (press again: gamepad1)'], ['1 2 3 4', 'camera: field, chase, free, driver'], ['P', 'pause; . steps 10 ms while paused'], ['R', 'restart the field (when no code runs)'], ['N', 'practice on / off (when no code runs)'], ['B', 'clock and score on / off'], ['H', 'simulator numbers (when no code runs)'],
        ['F2', 'key list on / off'], ['F4', 'robot configuration'], ['F7 / F8', 'Limelight details / picture'], ['F10', 'compare a real-robot log with the simulator'], ['Esc', 'menu']];
      r.innerHTML = `<div class="bg"></div><div style="position:absolute;inset:0;overflow:auto;padding:16px 22px 80px;box-sizing:border-box"><h1>Keys and gamepad</h1>
        <div class="dim" style="margin:6px 0 10px">Your OpMode decides what each button does. These keys are gamepad1 in your code. A real controller works too: press any button on it once. A second controller is gamepad2.</div>
        <div style="display:flex;gap:28px;flex-wrap:wrap;align-items:flex-start"><div style="flex:1 1 360px"><h2 class="gold">Gamepad 1 for your code</h2>${table(['Key', 'In your code', 'Controller'], pad)}</div><div style="flex:1 1 360px"><h2 class="gold">The simulator</h2>${table(['Key', 'Does'], sim)}</div></div></div>
        <div style="position:absolute;left:16px;bottom:18px" class="row"><span class="pill go" id="b">&lt; Back (Esc)</span></div>`;
      r.querySelector('#b').onclick = () => this.from === 'menu' ? this.show('menu') : this.close();
    } else if (this.screen === 'config') {
      const T = (h, rows, cols) => `<table class="cfg"><tr>${h.map(x => `<th>${x}</th>`).join('')}</tr>${rows.map(r => `<tr>${r.map((c, i) => `<td${i === 0 ? ' class="gold"' : ''}>${c}</td>`).join('')}</tr>`).join('')}</table>`;
      const motors = [['left_front_drive', 'Control Hub', '0', 'REVERSE', 'drive, front left'], ['left_back_drive', 'Control Hub', '2', 'REVERSE', 'drive, back left'],
        ['right_front_drive', 'Expansion Hub', '1', 'FORWARD', 'drive, front right'], ['right_back_drive', 'Expansion Hub', '0', 'FORWARD', 'drive, back right'],
        ['intake', 'Control Hub', '3 (to confirm)', 'FORWARD', 'intake wheels, power 1.0'], ['ramp', 'Control Hub', '1', 'REVERSE', 'ramp, power 1.0'],
        ['launcher', 'Expansion Hub', '2', 'REVERSE', 'flywheel, 28 ticks/rev, RPM-controlled by the solver, D-pad L/R trim +-5%']];
      const servos = [['left_intake_servo', 'Servo Hub', '4 or 5 (to confirm)', 'normal', 'feed servo, ramp to launcher'], ['right_intake_servo', 'Servo Hub', '4 or 5 (to confirm)', 'REVERSED', 'feed servo, ramp to launcher'],
        ['feed_servo_1', 'Servo Hub', 'to confirm', 'normal', 'launch-angle flap, continuous, D-pad up/down'], ['lazy_susan_right', 'Servo Hub', '1', 'normal', 'turns the turret, power 1.0 (lazy_susan_left is not used)'],
        ['celtics', 'Control Hub', '0', 'positional', 'sign: down 0.05, up 0.8 (the only positional servo)']];
      const other = [['limelight', 'Limelight 3A', 'USB / Ethernet Devices on the Control Hub (port to confirm)', 'pipeline 0 (AprilTags, family 36h11), polled at 50 Hz, LIMELIGHT_UPSIDE_DOWN = false (turn on the 180 deg Orientation in the Limelight web page instead)'], ['imu', 'Control Hub built-in IMU', '-', 'logo UP, USB FORWARD, used for field-centric and turret feedforward'],
        ['rgb_control, rgb_expansion', 'goBILDA RGB indicators', 'servo port 0 of each hub', 'from the 12-03 diagram, not used by V15']];
      const ball = [['Camera lens height', '0.245 m'], ['Camera up-tilt', '28 deg'], ['AprilTag cluster height', '1.0065 m'], ['Camera to goal offset', '0.17 m'], ['Shooter exit height', '0.405 m'], ['Goal entry height', '1.24 m'],
        ['Launch angle', '64 deg'], ['Flywheel radius', '0.038 m (76 mm wheel)'], ['Ball transfer efficiency', '0.50'], ['Flywheel RPM limits', '1800 to 5600 (fallback 2800, motor free speed 6000)'],
        ['Flywheel trim gain (kP)', '0.00045'], ['Ready tolerances', 'RPM within 120, turret tx within 2 deg'], ['Auto ballistics / auto-shoot on R2', 'on / on']];
      const aim = [['Tag IDs', 'blue 38 to 45, red 30 to 37 (code starts on RED (START_BLUE = false), Pad 2 Y switches; ID ranges unverified)'], ['Turret servo', 'lazy_susan_right, power up to 0.65 (min 0.16), kP 0.045, kD 0.0025, deadband 1.5 deg'], ['Turret angle', 'estimated only (no sensor): 90 deg/s at full power is a guess, 30 deg limit off'], ['Turret feedforward', 'gain 0.55 from the right stick and IMU']];
      const ctl = [['Left stick', 'Pad 1', 'drive and strafe (A held = slow)'], ['Right stick X', 'Pad 1', 'turn'], ['Back / Share', 'Pad 1', 'set the front and switch field-centric on'],
        ['Right trigger (R2)', 'Pad 1 or 2', 'flywheel to the solver RPM; auto-feeds when RPM and aim are both ready'], ['D-pad left / right', 'Pad 1 or 2', 'flywheel RPM trim -5% / +5%'],
        ['Left trigger (L2)', 'Pad 1 or 2', 'intake and ramp in'], ['Left bumper (L1)', 'Pad 1 or 2', 'feed servos run into the turret (manual feed)'], ['X / Square', 'Pad 1 or 2', 'intake and feeders out'], ['B / Circle', 'Pad 1 or 2', 'ramp reverse'],
        ['D-pad up / down (hold)', 'Pad 1 or 2', 'launch-angle flap'], ['Right stick X', 'Pad 2', 'turret by hand (overrides auto aim)'], ['Right stick press (R3)', 'Pad 2', 'release the locked AprilTag'], ['Y / Triangle', 'Pad 2', 'switch RED / BLUE target tags'], ['A / Cross', 'Pad 2', 'sign down / up (celtics)']];
      const kv = (rows) => `<table class="cfg">${rows.map(([a, b]) => `<tr><td class="gold" style="width:300px">${a}</td><td>${b}</td></tr>`).join('')}</table>`;
      r.innerHTML = `<div class="bg"></div><div style="position:absolute;inset:0;overflow:auto;padding:16px 22px 80px;box-sizing:border-box">
        <h1 style="display:inline">Robot configuration</h1> <span class="dim" style="margin-left:14px">Reference: the names and buttons in the team's Limelight V15 TeleOp</span>
        <div class="dim" style="font-size:12px;margin:6px 0 10px">Names, directions, powers and constants are read from TeleOp_Limelight_V15.java. Hub ports are not in the code (they are set in Configure Robot on the Driver Hub): they come from the 12-03 wiring diagram and the 12-05 servo renames, so check anything marked "to confirm" on the robot. UNVERIFIED for real-robot use.</div>
        <h2 class="gold">Motors</h2>${T(['Config name', 'Hub', 'Port', 'Direction', 'Job'], motors)}
        <h2 class="gold" style="margin-top:16px">Servos</h2>${T(['Config name', 'Hub', 'Port', 'Direction', 'Job'], servos)}
        <h2 class="gold" style="margin-top:16px">Sensors and other</h2>${T(['Config name', 'Device', 'Connection', 'Notes'], other)}
        <h2 class="gold" style="margin-top:16px">Robot controls (Limelight V15 on the Driver Hub)</h2>${T(['Button', 'Pad', 'Does'], ctl)}
        <div class="dim" style="font-size:12px;margin-top:6px">Your own file may use other buttons. F3 shows which key is which gamepad button.</div>
        <h2 class="gold" style="margin-top:16px">Auto aim</h2>${kv(aim)}
        <h2 class="gold" style="margin-top:16px">Ballistic shooter solver</h2>${kv(ball)}
        <div class="dim" style="font-size:12px;margin-top:12px">Left side drive motors are REVERSE because they are mounted mirrored. All motors run without encoders (RUN_WITHOUT_ENCODER). The ballistic numbers are the team's own settings and have not been measured on the real robot.</div>
        </div><div style="position:absolute;left:16px;bottom:18px" class="row"><span class="pill" id="b">&lt; Back (Esc)</span></div>`;
      r.querySelector('#b').onclick = () => this.from === 'menu' ? this.show('menu') : this.close();
    }
  }
}
