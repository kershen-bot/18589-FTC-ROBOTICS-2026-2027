// Phase 3 WP3.5 collision checks (spec 15): wall hit, corner contact, sliding along a wall, random driving. SIMULATED only.
import { makeSim, idle, wheelCmds } from './lib/headless.mjs';
import { check, note, finish } from './lib/check.mjs';
const WALL = 1.8288;
async function sim() { const S = await makeSim({ floorStart: false, root: process.env.SIM_ROOT || undefined }); S.mt.balls.forEach((b, i) => S.mt.setBall(b, [3 + 0.2 * i, 3, 0.05])); S.mt.codeMode = true; return S; }
// robot-wall contacts: deepest penetration (m, positive = into the wall) and count
function wallContacts(S) {
  const { mt, model: m, data: d, mj } = S; const root = m.body_rootid[mt.chassis];
  if (!S.wallG) { S.wallG = new Set(); for (let g = 0; g < m.ngeom; g++) if (/^wall/.test(mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM.value, g) || '')) S.wallG.add(g); }
  let pen = 0, n = 0; const con = d.contact;
  try { for (let i = 0; i < Math.min(d.ncon, con.size()); i++) { const c = con.get(i); const g1 = c.geom1, g2 = c.geom2, dist = c.dist; c.delete();
    const r1 = m.body_rootid[m.geom_bodyid[g1]], r2 = m.body_rootid[m.geom_bodyid[g2]];
    if ((S.wallG.has(g1) && r2 === root) || (S.wallG.has(g2) && r1 === root)) { n++; pen = Math.max(pen, -dist); } } } finally { con.delete(); }
  return { pen, n };
}
// kinetic energy of the whole robot subtree (translation + rotation of every robot body), J
function robotKE(S) {
  const { mt, model: m, data: d } = S; let ke = 0; const root = m.body_rootid[mt.chassis];
  for (let b = 1; b < m.nbody; b++) { if (m.body_rootid[b] !== root) continue;
    const mass = m.body_mass[b]; const cv = d.cvel, sc = d.subtree_com; const rx = d.xipos[3 * b] - sc[3 * root], ry = d.xipos[3 * b + 1] - sc[3 * root + 1], rz = d.xipos[3 * b + 2] - sc[3 * root + 2];
    const ax = cv[6 * b], ay = cv[6 * b + 1], az = cv[6 * b + 2]; const vx = cv[6 * b + 3] + ay * rz - az * ry, vy = cv[6 * b + 4] + az * rx - ax * rz, vz = cv[6 * b + 5] + ax * ry - ay * rx;
    ke += 0.5 * mass * (vx * vx + vy * vy + vz * vz); const I = m.body_inertia; ke += 0.5 * (I[3 * b] + I[3 * b + 1] + I[3 * b + 2]) / 3 * (ax * ax + ay * ay + az * az); }
  return ke;
}
// 1. head-on wall hit at about 1.5 m/s: full power toward the +x wall, FLOAT + zero power just before contact (no motor energy in the hit)
{
  const S = await sim(), mt = S.mt, c = idle(); mt.placeRobot(0.2, -1.0, -90);   // heading -90: facing +x
  for (const w of mt.wheels) w.zeroPower = 'FLOAT';
  let pen = 0, vImpact = 0, keBefore = 0, keMaxAfter = 0, hit = false, tHit = 0, settled = null;
  for (let i = 0; i < 300; i++) {
    const near = mt.pose()[0] > WALL - 0.36;
    for (const w of mt.wheels) w.command = near || hit ? 0 : 1;
    const before = robotKE(S); mt.advance(0.01, c);
    const wc = wallContacts(S); pen = Math.max(pen, wc.pen);
    if (wc.n && !hit) { hit = true; tHit = mt.time; vImpact = Math.hypot(...mt.velocity().slice(0, 2)); keBefore = before; }
    if (hit) { keMaxAfter = Math.max(keMaxAfter, robotKE(S)); if (settled === null && Math.hypot(...mt.velocity().slice(0, 2)) < 0.01) settled = mt.time - tHit; }
  }
  check('head-on wall hit: max penetration < 5 mm', hit && pen < 0.005, `impact ${vImpact.toFixed(2)} m/s (coasting, FLOAT), penetration ${(1000 * pen).toFixed(2)} mm`);
  check('head-on wall hit: robot kinetic energy never rises above its value just before contact (no energy gain)', keMaxAfter <= keBefore * 1.001, `KE before ${keBefore.toFixed(3)} J, max after ${keMaxAfter.toFixed(3)} J`);
  check('head-on wall hit: robot settles (< 1 cm/s) within 0.5 s, stays out of the wall', settled !== null && settled < 0.5 && mt.pose()[0] < WALL, `settled after ${settled === null ? 'never' : settled.toFixed(2) + ' s'}; x ${mt.pose()[0].toFixed(3)} m`);
}
// 2. pushing into the wall at full power for 2 s (motors stalled against it): no jitter, no creeping in
{
  const S = await sim(), mt = S.mt, c = idle(); mt.placeRobot(1.2, -1.0, -90);
  let pen = 0; const xs = [];
  for (let i = 0; i < 300; i++) { for (const w of mt.wheels) w.command = 1; mt.advance(0.01, c); pen = Math.max(pen, wallContacts(S).pen); if (i >= 200) xs.push(mt.pose()[0]); }
  const jitter = Math.max(...xs) - Math.min(...xs);
  check('full power into the wall for 2 s: penetration < 5 mm', pen < 0.005, `${(1000 * pen).toFixed(2)} mm`);
  check('full power into the wall for 2 s: position jitter < 1 mm over the last second (no contact jitter)', jitter < 0.001, `x range ${(1000 * jitter).toFixed(3)} mm (penetration ${(1000 * pen).toFixed(2)} mm), bus ${mt.busVolts().toFixed(2)} V, battery ${mt.ampsTotal.toFixed(1)} A`);
}
// 3. sliding along the wall: drive at 30 deg into the +x wall, the robot should slide along it (tangential motion), not stick or bounce
{
  const S = await sim(), mt = S.mt, c = idle(); mt.placeRobot(1.2, -1.0, -60);   // heading -60: facing mostly +x, partly +y
  let pen = 0, ys = [];
  for (let i = 0; i < 150; i++) { for (const w of mt.wheels) w.command = 1; mt.advance(0.01, c); pen = Math.max(pen, wallContacts(S).pen); ys.push(mt.pose()[1]); }
  check('glancing hit: penetration < 5 mm', pen < 0.005, `${(1000 * pen).toFixed(2)} mm`);
  check('glancing hit: the robot keeps moving along the wall', ys[ys.length - 1] - ys[50] > 0.05, `penetration ${(1000 * pen).toFixed(2)} mm, slid ${(ys[ys.length - 1] - ys[50]).toFixed(3)} m along the wall in the last second, heading ${mt.pose()[2].toFixed(1)} deg`);
}
// 4. corner: diagonal drive into the +x/-y corner
{
  const S = await sim(), mt = S.mt, c = idle(); mt.placeRobot(1.0, -1.0, -135);   // facing the +x,-y corner
  let pen = 0;
  for (let i = 0; i < 200; i++) { for (const w of mt.wheels) w.command = 1; mt.advance(0.01, c); pen = Math.max(pen, wallContacts(S).pen); }
  const p = mt.pose();
  check('corner contact: penetration < 5 mm', pen < 0.005, `${(1000 * pen).toFixed(2)} mm`);
  check('corner contact: robot inside the field, finite state', p.every(Number.isFinite) && Math.abs(p[0]) < WALL && Math.abs(p[1]) < WALL, `penetration ${(1000 * pen).toFixed(2)} mm, pose ${p.map(x => x.toFixed(3)).join(', ')}`);
}
// 4b. every side of the robot at speed (sideways and backwards: given 1.6 m/s just before the wall)
{
  const S = await sim(), mt = S.mt, c = idle(), adr = S.model.jnt_dofadr[S.model.body_jntadr[mt.chassis]];
  for (const [name, hd, half] of [['front', -90, 0.246], ['back', 90, 0.186], ['left', 180, 0.222], ['right', 0, 0.222], ['corner first', -45, 0.331]]) {
    mt.placeRobot(WALL - half - 0.03, -1.0, hd); for (const w of mt.wheels) w.command = 0;
    for (let i = 0; i < 5; i++) mt.advance(0.01, c);
    S.data.qvel[adr] = 1.6; let pen = 0, vHit = 0, vBack = 0, reach = 0; const vx = () => S.data.qvel[adr];
    for (let i = 0; i < 160; i++) { const v = vx(); mt.advance(0.0025, c); const p = wallContacts(S).pen; if (p && !vHit) vHit = v; pen = Math.max(pen, p); vBack = Math.min(vBack, vx()); reach = Math.max(reach, mt.pose()[0]); }
    if (name === 'left' || name === 'right') check(`${name}: the body touches the wall, not the round wheel shapes`, Math.abs(WALL - reach - 0.2221) < 0.005, `centre stops ${(1000 * (WALL - reach)).toFixed(1)} mm from the wall, CAD half width 222 mm`);
    check(`${name} into the wall: penetration < 5 mm, bounces back slower than it came`, vHit > 0.8 && pen < 0.005 && -vBack < vHit * 0.6, `hit ${vHit.toFixed(2)} m/s, ${(1000 * pen).toFixed(2)} mm, back ${(-vBack).toFixed(2)} m/s`);
  }
}
// 4c. every side of the robot into the HIVE frame and a FLOWER at about 1.35 m/s: the body stops there, and the round wheel shapes never touch them
{
  const S = await sim(), mt = S.mt, c = idle(), { model: m, data: d, mj } = S, adr = m.jnt_dofadr[m.body_jntadr[mt.chassis]], root = m.body_rootid[mt.chassis];
  const nm = g => mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM.value, g) || '', half = { front: 0.246, back: 0.186, left: 0.222, right: 0.222 };
  const touch = () => { let pen = 0, n = 0, wheel = 0; const con = d.contact; try { for (let i = 0; i < Math.min(d.ncon, con.size()); i++) { const k = con.get(i), a = k.geom1, b = k.geom2, dist = k.dist; k.delete();
    const ra = m.body_rootid[m.geom_bodyid[a]] === root, rb = m.body_rootid[m.geom_bodyid[b]] === root; if (ra === rb || !/^field_(c_)?p/.test(nm(ra ? b : a))) continue; n++; if (/^contact_/.test(nm(ra ? a : b))) wheel++; pen = Math.max(pen, -dist); } } finally { con.delete(); } return { pen, n, wheel }; };
  for (const [part, face, fix, k, dir, hds] of [['FLOWER', 1.653, -0.594, 1, 1, [0, 180, -90, 90]], ['HIVE rail', 0.650, 0.15, 0, -1, [90, -90, 0, 180]], ['HIVE foot', 0.516, 0.603, 1, -1, [180, 0, 90, -90]]]) {
    let worst = 0, slow = 9, bounce = 0, wheel = 0; const each = [];
    ['front', 'back', 'left', 'right'].forEach((side, j) => {
      const s = face - dir * (half[side] + 0.04); mt.placeRobot(k ? fix : s, k ? s : fix, hds[j]); for (const w of mt.wheels) w.command = 0;
      for (let i = 0; i < 5; i++) mt.advance(0.01, c);
      d.qvel[adr + k] = 1.6 * dir; let pen = 0, v = 0, back = 0;
      for (let i = 0; i < 160; i++) { const v0 = dir * d.qvel[adr + k]; mt.advance(0.0025, c); const t = touch(); if (t.n && !v) v = v0; pen = Math.max(pen, t.pen); wheel += t.wheel; back = Math.min(back, dir * d.qvel[adr + k]); }
      worst = Math.max(worst, pen); slow = Math.min(slow, v); bounce = Math.max(bounce, -back / v); each.push(`${side} ${(1000 * pen).toFixed(2)}`);
    });
    check(`${part}, all four sides: penetration < 5 mm, bounces back slower than it came, no wheel shape touches it`, slow > 1 && worst < 0.005 && bounce < 0.6 && wheel === 0, `slowest hit ${slow.toFixed(2)} m/s, ${each.join(', ')} mm`);
  }
}
// 5. random driving (seeded), 120 s sim: no NaN, no escape, no runaway speed. (The audit asked for 1 h; 120 s is what fits in the fast gate.)
{
  const S = await sim(), mt = S.mt, c = idle(); mt.placeRobot(0.98, 0, 180);
  let seed = 12345; const rnd = () => (seed = (seed * 1103515245 + 12345) % 2147483648) / 2147483648;
  let cmd = wheelCmds(0, 0, 0), vmax = 0, wmax = 0, ok = true;
  for (let i = 0; i < 12000; i++) {
    if (i % 50 === 0) cmd = wheelCmds(rnd() * 2 - 1, rnd() * 2 - 1, rnd() * 2 - 1);
    for (const w of mt.wheels) w.command = cmd[w.name]; mt.advance(0.01, c);
    const p = mt.pose(), v = mt.velocity(); vmax = Math.max(vmax, Math.hypot(v[0], v[1])); wmax = Math.max(wmax, Math.abs(v[2]));
    if (!p.every(Number.isFinite) || Math.abs(p[0]) > WALL || Math.abs(p[1]) > WALL) { ok = false; break; }
  }
  check('120 s random driving (all wheel commands, walls, field elements): finite, inside the field, speed never above the no-load limit', ok && vmax < 1.75 && wmax < 600, `max speed ${vmax.toFixed(2)} m/s (wheel no-load surface speed 1.70 m/s), max yaw rate ${wmax.toFixed(0)} deg/s, sim ${mt.time.toFixed(0)} s`);
}
finish('collision');
