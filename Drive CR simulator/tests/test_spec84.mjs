// Phase 3 WP3.4: the spec 8.4 drive calibration suite (16 tests + 3 variants), headless, written to tests/results/spec84_after.json/.csv.
// Checks that every run is clean (touches nothing but the floor, no NaN), deterministic, and states the key SIMULATED numbers.
// The "before" numbers are kept outside this folder.
import fs from 'fs'; import path from 'path';
import { ROOT } from './lib/headless.mjs';
import { runSuite, SPEC84, SAMPLE_COLS84, simFor, runTest } from './lib/spec84.mjs';
import { check, note, finish } from './lib/check.mjs';
const res = await runSuite(ROOT);
const out = path.join(ROOT, 'tests/results/spec84_after.json');
fs.writeFileSync(out, JSON.stringify({ evidence: 'SIMULATED (spec 4.1): simulator output, not robot measurements', when: new Date().toISOString(), columns: SAMPLE_COLS84, tests: res }));
const keys = ['total_distance_m', 'robot_fwd_m', 'robot_right_m', 'heading_change_deg', 'peak_speed_mps', 't_to_90pct_speed_s', 'peak_accel_mps2', 'stopping_distance_m', 'stopping_time_s', 'stopping_heading_change_deg', 'peak_yaw_rate_dps', 'overshoot_deg', 'min_bus_V', 'peak_current_A', 'energy_J', 'max_robot_contacts'];
fs.writeFileSync(out.replace(/\.json$/, '.csv'), ['n,key,' + keys.join(',')].concat(res.map(r => [r.n, r.key, ...keys.map(k => r.metrics[k] ?? '')].join(','))).join('\n') + '\n');
const M = Object.fromEntries(res.map(r => [r.key, r.metrics]));
const drive = res.filter(r => !r.opts.preload);
check(`all ${drive.length} drivetrain tests touch nothing but the floor (empty robot)`, drive.every(r => r.metrics.max_robot_contacts === 0), drive.filter(r => r.metrics.max_robot_contacts).map(r => r.key).join(', ') || 'none touched');
check('no NaN / Infinity in any sample of any test', res.every(r => r.samples.every(s => s.every(Number.isFinite))), 'all finite');
check('every test records distance, heading, speed, acceleration, stopping distance, encoders, current and energy', res.every(r => ['total_distance_m', 'heading_change_deg', 'peak_speed_mps', 'peak_accel_mps2', 'encoder_ticks_end', 'peak_current_A', 'energy_J'].every(k => r.metrics[k] !== undefined)), `${res.length} tests x ${SAMPLE_COLS84.length} columns every 10 ms -> ${path.relative(ROOT, out)} (+ .csv)`);
// determinism: two tests again on fresh engines
let same = true; for (const key of ['strafeR', 'reverse']) { const T = SPEC84.find(t => t.key === key); const R = runTest(await simFor(T), T); same &&= R.hash === res.find(r => r.key === key).hash; }
check('repeat run identical (strafe right, reversing: fresh engines, same full-state hash)', same, same ? 'identical' : 'DIFFERENT');
check('BRAKE vs FLOAT: FLOAT stops later and further from full speed (test 13 vs 13.1)', M.stopMaxFloat.stopping_distance_m > M.stopMax.stopping_distance_m, `BRAKE ${M.stopMax.stopping_distance_m} m / ${M.stopMax.stopping_time_s} s; FLOAT ${M.stopMaxFloat.stopping_distance_m} m / ${M.stopMaxFloat.stopping_time_s} s`);
check('full rotation in place: net translation < 1 cm per revolution (test 10)', M.turn360.net_translation_m < 0.01, `${(100 * M.turn360.net_translation_m).toFixed(2)} cm after ${-M.turn360.heading_change_deg} deg`);
check('weaker battery -> slower robot (test 16: 13.0 / 12.0 / 11.0 V OCV)', M.batt13.peak_speed_mps > M.batt12.peak_speed_mps && M.batt12.peak_speed_mps > M.batt11.peak_speed_mps, `${M.batt13.peak_speed_mps} > ${M.batt12.peak_speed_mps} > ${M.batt11.peak_speed_mps} m/s`);
note('strafe / forward ratios (SIMULATED; mecanum strafe efficiency is NOT measured)', `peak speed ${(M.strafeR.peak_speed_mps / M.fwd1s.peak_speed_mps).toFixed(3)}, distance in the 1 s drive ${(M.strafeR.distance_at_stop_cmd_m / M.fwd1s.distance_at_stop_cmd_m).toFixed(3)}, peak accel ${(M.strafeR.peak_accel_mps2 / M.fwd1s.peak_accel_mps2).toFixed(3)}`);
note('forward vs backward 1 s', `fwd ${M.fwd1s.total_distance_m} m / ${M.fwd1s.heading_change_deg} deg; back ${M.back1s.total_distance_m} m / ${M.back1s.heading_change_deg} deg; back WITH preloads ${M.back1sPreload.total_distance_m} m / ${M.back1sPreload.heading_change_deg} deg (a preload jams under the intake and lifts the front wheels)`);
for (const r of res) note(`${r.n} ${r.key}`, JSON.stringify(r.metrics));
finish('spec84');
