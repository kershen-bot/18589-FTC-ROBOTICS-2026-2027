// Minimal test reporter: PASS/FAIL lines with the measured numbers, and one machine-readable JSON line for tests/run_all.mjs.
const results = []; const t0 = Date.now();
export function check(name, ok, info = '', data = undefined) {
  results.push({ name, ok: !!ok, info, ...(data !== undefined ? { data } : {}) });
  console.log((ok ? 'PASS ' : 'FAIL ') + name + (info ? '  | ' + info : ''));
  return !!ok;
}
// An acceptance criterion that is known NOT to be met yet: reported with its numbers on every run, listed in the summary, but it does not
// stop the regression gate (it is a documented open item, not a pass).
export function open(name, ok, info = '') { results.push({ name, ok: ok ? true : null, open: !ok, info }); console.log((ok ? 'PASS ' : 'OPEN-FAIL ') + name + (info ? '  | ' + info : '')); return !!ok; }
export function note(name, info, data) { results.push({ name, ok: null, info, ...(data !== undefined ? { data } : {}) }); console.log('INFO ' + name + '  | ' + info); }
export function finish(suite) {
  const pass = results.filter(r => r.ok === true).length, fail = results.filter(r => r.ok === false).length, openN = results.filter(r => r.open).length;
  console.log(`== ${suite}: ${pass} passed, ${fail} failed${openN ? ', ' + openN + ' open (known, not met)' : ''} (${((Date.now() - t0) / 1000).toFixed(1)} s)`);
  console.log('##RESULT ' + JSON.stringify({ suite, pass, fail, open: openN, seconds: (Date.now() - t0) / 1000, results }));
  process.exitCode = fail ? 1 : 0;
}
