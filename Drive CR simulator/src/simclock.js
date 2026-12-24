// Fixed-step simulation clock (spec 7.1, Phase 2 WP2.4). Rendering and physics are decoupled: each rendered frame adds its real
// (wall) time to an accumulator, and the simulation advances in whole control ticks (robot_profile.json control_tick_s, 10 ms) of SIM
// time. Everything the robot does (physics at physics_timestep_s, the OpMode loop, the built-in driving control) runs inside a tick, so
// the result for a given input recording (inputs as a function of SIM time) does not depend on the frame rate (tests/test_fps.mjs).
// Backlog: at most maxBacklogS of wall time is carried; anything beyond it is DROPPED (the sim then runs slower than real time) and
// counted in droppedS / dropEvents, so the HUD can say so instead of hiding it.
export class SimClock {
  constructor({ tickS, maxBacklogS = 0.1, budgetMs = 12 } = {}) {
    if (!(tickS > 0)) throw new Error('SimClock needs tickS');
    this.tickS = tickS; this.maxBacklogS = maxBacklogS; this.budgetMs = budgetMs;
    this.acc = 0; this.ticks = 0; this.droppedS = 0; this.dropEvents = 0; this.budgetCuts = 0; this.lastFrameTicks = 0;
  }
  // One rendered frame. wallDtS: seconds of wall time to simulate (already x the slow-motion factor). tick(): runs ONE control tick;
  // return false from it to stop early (e.g. the Limelight frame is not ready). opts.now(): ms clock for the per-frame CPU budget.
  frame(wallDtS, tick, opts = {}) {
    const now = opts.now || (() => performance.now());
    let a = this.acc + wallDtS;
    if (a > this.maxBacklogS) { this.droppedS += a - this.maxBacklogS; this.dropEvents++; a = this.maxBacklogS; }
    this.acc = Math.max(0, a);
    const t1 = now(); let n = 0;
    while (this.acc >= this.tickS) {
      if (now() - t1 >= this.budgetMs) { this.budgetCuts++; break; }
      if (tick() === false) break;
      this.acc -= this.tickS; n++;
    }
    this.ticks += n; this.lastFrameTicks = n;
    return n;
  }
  // Single-step while paused: exactly one control tick, the accumulator untouched.
  stepOnce(tick) { if (tick() !== false) { this.ticks++; return 1; } return 0; }
  reset() { this.acc = 0; }
}
