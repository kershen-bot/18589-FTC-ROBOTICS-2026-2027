// Units for the Drive CR simulator (spec 6.3, Phase 2 WP2.3).
// INTERNAL UNITS ARE SI: metres, m/s, m/s^2, kg, N, N m, rad, rad/s, s, V, A, W, J. Battery capacity is in A h (named *_Ah).
// The sim's public pose API (Match.pose()) still reports heading in DEGREES for the existing UI and tools; every function that does
// so says so in its name or comment. Use these helpers instead of writing 25.4, 0.0254, 180/PI, 60/(2 PI) ... inline.
export const M_PER_IN = 0.0254;            // exact (international inch)
export const M_PER_FT = 0.3048;            // exact
export const MM_PER_M = 1000;
export const D2R = Math.PI / 180, R2D = 180 / Math.PI;
export const RADPS_PER_RPM = 2 * Math.PI / 60;
export const G0 = 9.80665;                 // standard gravity (the MuJoCo model uses 9.81, see robot_profile.json gravity note)

export const inToM = (v) => v * M_PER_IN, mToIn = (v) => v / M_PER_IN;
export const ftToM = (v) => v * M_PER_FT, mToFt = (v) => v / M_PER_FT;
export const mmToM = (v) => v / MM_PER_M, mToMm = (v) => v * MM_PER_M;
export const degToRad = (v) => v * D2R, radToDeg = (v) => v * R2D;
export const rpmToRadps = (v) => v * RADPS_PER_RPM, radpsToRpm = (v) => v / RADPS_PER_RPM;

// FTC SDK DistanceUnit / AngleUnit names -> SI factor (value_in_unit * factor = SI value)
export const DISTANCE_UNIT_M = { MM: 0.001, CM: 0.01, METER: 1, INCH: M_PER_IN };
export const DISTANCE_UNIT_MM = { MM: 1, CM: 10, METER: 1000, INCH: 25.4 };
export const ANGLE_UNIT_RAD = { RADIANS: 1, DEGREES: D2R };

// Encoder conversions. ticksPerRev = encoder counts per OUTPUT-shaft revolution (e.g. goBILDA 19.2:1 = 537.7, bare motor = 28).
export const ticksToRad = (ticks, ticksPerRev) => ticks * 2 * Math.PI / ticksPerRev;
export const radToTicks = (rad, ticksPerRev) => rad * ticksPerRev / (2 * Math.PI);
export const tpsToRpm = (tps, ticksPerRev) => tps * 60 / ticksPerRev;            // ticks/s -> rev/min
export const rpmToTps = (rpm, ticksPerRev) => rpm * ticksPerRev / 60;
export const tpsToRadps = (tps, ticksPerRev) => tps * 2 * Math.PI / ticksPerRev;
// distance a wheel of radius r (m) rolls for a tick count (no slip)
export const ticksToWheelM = (ticks, ticksPerRev, r) => ticksToRad(ticks, ticksPerRev) * r;
export const wheelMToTicks = (m, ticksPerRev, r) => radToTicks(m / r, ticksPerRev);

// Angles. wrapPi: (-pi, pi]; wrap180: (-180, 180]; both exact for whole turns (+-360, -720, ...).
export function wrapPi(a) { let r = a % (2 * Math.PI); if (r <= -Math.PI) r += 2 * Math.PI; else if (r > Math.PI) r -= 2 * Math.PI; return r; }
export function wrap180(a) { let r = a % 360; if (r <= -180) r += 360; else if (r > 180) r -= 360; return r; }
export const angleDiffDeg = (a, b) => wrap180(a - b);          // shortest signed a - b

// Controller input ranges: FTC gamepad sticks and triggers are -1..1 / 0..1 (stick Y is NEGATIVE when pushed forward).
export const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
export const clampUnit = (v) => clamp(v, -1, 1);
// V87-style dead zone: zero inside |v| < z, rescaled so |v| = z..1 maps to 0..1 (TeleOp_V87Robot: sign(v)(|v|-z)/(1-z))
export const deadzoneRescale = (v, z) => Math.abs(v) < z ? 0 : Math.sign(v) * (Math.abs(v) - z) / (1 - z);
