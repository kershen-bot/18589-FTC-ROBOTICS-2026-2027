// Robot profile loader (spec 6.2 / 17.1, Phase 2 WP2.2). dist/robot_profile.json is the ONE place the robot's physical parameters live.
// There are no fallback numbers in the code: a missing required entry is an error, not a silent default.
export const CLASSES = ['CONFIRMED', 'MEASURED', 'CODE', 'MANUFACTURER', 'SIMULATED', 'ESTIMATED', 'UNVERIFIED', 'UNKNOWN'];
export const CALIBRATION = ['none', 'fit-pending', 'fitted', 'n/a'];
// entries the simulator reads (value must be a finite number, or the given type)
export const REQUIRED = {
  robot_mass_kg: 'number', robot_footprint_half_m: 'number', wheel_radius_m: 'number', drive_motor_part: 'string', drive_gear_ratio: 'number',
  drive_gear_efficiency: 'number', drive_friction_frac_of_stall: 'number', drive_friction_smoothing_radps: 'number', drive_encoder_ticks_per_rev: 'number',
  wheel_tile_mu: 'number', motor_stall_current_A: 'number', motor_free_current_A: 'number', motors: 'object', positional_servo_speed_dps: 'number',
  lazy_susan_crservo_dps: 'number', battery_open_circuit_V: 'number', battery_internal_resistance_ohm: 'number', bus_voltage_filter_tau_s: 'number',
  idle_current_A: 'number', imu_yaw_scale: 'number', imu_bias_deg_per_min: 'number', imu_noise_deg_per_sqrt_s: 'number', physics_timestep_s: 'number',
  precise_timestep_s: 'number', control_tick_s: 'number',
};
// keys that used to live in tuning.json (some only as hidden `??` defaults in sim.js) -> profile key. An old saved tuning override still works.
export const LEGACY_TUNING = { battery_V: 'battery_open_circuit_V', battery_sag_ohm: 'battery_internal_resistance_ohm', drive_gear_efficiency: 'drive_gear_efficiency',
  drive_friction_frac: 'drive_friction_frac_of_stall', servo_speed_deg_s: 'positional_servo_speed_dps', };

// A { ... } kept in the browser's storage; anything else in there (null, a list, broken text) counts as nothing saved.
export function storedObject(key) { try { const o = JSON.parse(localStorage.getItem(key) || '{}'); return o && typeof o === 'object' && !Array.isArray(o) ? o : {}; } catch (e) { return {}; } }
// numbers the simulator divides by or steps with: zero or less can never work
const POSITIVE = ['robot_mass_kg', 'robot_footprint_half_m', 'wheel_radius_m', 'drive_gear_ratio', 'drive_gear_efficiency', 'drive_friction_smoothing_radps', 'drive_encoder_ticks_per_rev', 'motor_stall_current_A',
  'positional_servo_speed_dps', 'lazy_susan_crservo_dps', 'battery_open_circuit_V', 'bus_voltage_filter_tau_s', 'physics_timestep_s', 'precise_timestep_s', 'control_tick_s'];
// Problems with a profile (empty list = valid): every entry needs value, unit, source, class, calibration, used_by.
export function checkProfile(prof) {
  const bad = [];
  if (!prof || typeof prof !== 'object' || !prof.params) return ['no params object'];
  for (const [k, e] of Object.entries(prof.params)) {
    if (!e || typeof e !== 'object' || !('value' in e)) { bad.push(k + ': no value field'); continue; }
    for (const f of ['unit', 'source', 'class', 'calibration', 'used_by']) if (typeof e[f] !== 'string' || !e[f]) bad.push(k + ': missing ' + f);
    if (typeof e.class === 'string' && !CLASSES.some(c => e.class.startsWith(c))) bad.push(k + ': class "' + e.class + '" is not a spec 4.1 class');
    if (typeof e.calibration === 'string' && !CALIBRATION.includes(e.calibration)) bad.push(k + ': calibration "' + e.calibration + '" unknown');
    if (e.value === null && !String(e.class).startsWith('UNKNOWN')) bad.push(k + ': value null but class is not UNKNOWN');
  }
  for (const [k, t] of Object.entries(REQUIRED)) {
    const e = prof.params[k];
    if (!e) { bad.push(k + ': required entry missing'); continue; }
    if (t === 'number' ? !(typeof e.value === 'number' && Number.isFinite(e.value)) : typeof e.value !== t || e.value === null) bad.push(k + ': value must be a ' + t);
    else if (POSITIVE.includes(k) && !(e.value > 0)) bad.push(k + ': value must be more than 0');
    else if (k === 'control_tick_s' && e.value !== 0.01) bad.push(k + ': the simulator runs your program every 0.01 s; this cannot be changed');
  }
  return bad;
}
// Flat { key: value } for the simulator. Throws on an invalid profile (no silent defaults).
// legacyTuning: a tuning.json object (base or the user's saved override) whose old keys still win, as before Phase 2.
export function resolveProfile(prof, legacyTuning = null) {
  const bad = checkProfile(prof);
  if (bad.length) throw new Error('robot_profile.json is not valid: ' + bad.slice(0, 6).join('; '));
  const P = {}; for (const [k, e] of Object.entries(prof.params)) P[k] = e.value;
  P.__legacy = [];
  if (legacyTuning) for (const [old, key] of Object.entries(LEGACY_TUNING)) if (typeof legacyTuning[old] === 'number' && Number.isFinite(legacyTuning[old])) { P[key] = legacyTuning[old]; P.__legacy.push(old + ' -> ' + key); }
  P.__name = prof.name; P.__version = prof.version;
  return P;
}
// Bodies of the robot: every body whose parent chain reaches the chassis.
export function robotBodies(m, chassis) {
  const out = [];
  for (let b = 0; b < m.nbody; b++) { let r = b; while (r !== 0 && r !== chassis) r = m.body_parentid[r]; if (r === chassis) out.push(b); }
  return out;
}
// Applies the profile values that live in the compiled MuJoCo model. Values equal to the model's own change nothing (bit-identical physics).
// Returns a list of what was changed (for the change log / UI).
export function applyProfileToModel(mj, m, d, P, ids) {
  const changed = [];
  // robot mass: scale every robot body's mass and inertia (keeps the CAD mass distribution and CoM)
  const bodies = robotBodies(m, ids.chassis); let cad = 0; for (const b of bodies) cad += m.body_mass[b];
  if (Math.abs(P.robot_mass_kg - cad) > 1e-9 * cad) {
    const k = P.robot_mass_kg / cad;
    for (const b of bodies) { m.body_mass[b] *= k; for (let i = 0; i < 3; i++) m.body_inertia[3 * b + i] *= k; }
    mj.mj_setConst(m, d);
    changed.push(`robot mass ${cad.toFixed(4)} -> ${P.robot_mass_kg} kg (x${k.toFixed(5)} on ${bodies.length} bodies)`);
  }
  for (const g of ids.wheelGeoms) if (m.geom_friction[3 * g] !== P.wheel_tile_mu) { changed.push(`wheel geom ${g} mu ${m.geom_friction[3 * g]} -> ${P.wheel_tile_mu}`); m.geom_friction[3 * g] = P.wheel_tile_mu; }
  if (m.opt.timestep !== P.physics_timestep_s) { changed.push(`timestep ${m.opt.timestep} -> ${P.physics_timestep_s} s`); m.opt.timestep = P.physics_timestep_s; }
  return changed;
}
export function robotMassKg(m, chassis) { let s = 0; for (const b of robotBodies(m, chassis)) s += m.body_mass[b]; return s; }
