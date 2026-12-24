// Drive CR browser copy: Java's rule that a local variable must have a value before it is read (definite assignment, Java Language Specification chapter 16).
// checkFlow(body, err) walks one method's tree. A state is the set of variables that surely have a value here; null = this point cannot be reached.
// opts.final: [[name, field]] = final fields without a value, followed through a constructor; returns the variables that have a value at its end.
export function checkFlow(body, err, opts = {}) {
  let vars = new Map(), id = 0; const told = new Set(), ctx = [];
  const join = (a, b) => a === null ? b : b === null ? a : new Set([...a].filter(x => b.has(x))), plus = (s, x) => s === null ? null : new Set(s).add(x);
  const read = (n, s, e) => { const v = vars.get(n); if (!v || s === null || s.has(v) || told.has(v)) return; told.add(v); err(`${n} may have no value here: give it one where it is declared (for example = 0 or = null)`, e); };
  const fin = new Set(), seeds = []; let out = null; const slot = l => l.k === 'name' ? vars.get(l.n) : l.k === 'field' && l.o.k === 'this' && !l.o.q ? vars.get('this.' + l.n) : undefined;
  const strip = e => { while (e && e.k === 'par') e = e.e; return e; };
  const cond = (e, s) => {   // -> [state when true, state when false]
    e = strip(e); if (e.kv !== undefined) return e.kv ? [s, null] : [null, s]; if (e.k === 'cond') { const [t, f] = cond(e.c, s), [at, af] = cond(e.a, t), [bt, bf] = cond(e.b, f); return [join(at, bt), join(af, bf)]; } if (e.k === 'lit') return e.v === true ? [s, null] : e.v === false ? [null, s] : [s, s]; if (e.k === 'un' && e.op === '!') return cond(e.e, s).reverse();
    if (e.k === 'bin' && e.op === '&&') { const [t, f] = cond(e.l, s), [t2, f2] = cond(e.r, t); return [t2, join(f, f2)]; } if (e.k === 'bin' && e.op === '||') { const [t, f] = cond(e.l, s), [t2, f2] = cond(e.r, f); return [join(t, t2), f2]; }
    s = ex(e, s); return [s, s]; };
  const list = (l, s) => { for (const x of l || []) s = ex(x, s); return s; };
  const scoped = f => { const was = vars; vars = new Map(vars); const r = f(); vars = was; return r; };
  const hide = (l, f) => scoped(() => { for (const n of l) vars.delete(n); return f(); });
  const members = (l, s) => hide(l.flatMap(m => m.k === 'field' ? m.vars.map(v => v.n) : []), () => members1(l, s)), members1 = (l, s) => { for (const m of l) { if (m.k === 'field') { for (const v of m.vars) if (v.init) hide([v.n], () => ex(v.init, s)); } else if (m.k === 'init') inner(m.body, s); else if (m.body) hide((m.params || []).map(p => p.n), () => inner(m.body, s)); else if (m.k === 'class') members(m.members, s); } };
  const inner = (b, s) => { const c = ctx.splice(0), o = out; b.k === 'block' ? scoped(() => st(b, s)) : ex(b, s); ctx.push(...c); out = o; };
  let maybe = new Set(); const set = [];   // finals that the try { } before this catch may have set
  const put = (l, s, e) => { const v = slot(l); if (!v) return s; if (fin.has(v)) set.push(v); if (fin.has(v) && s !== null && (s.has(v) || maybe.has(v)) && e.op === '=') err(`${l.n} is final and already has a value here: it cannot be set twice`, e); return plus(s, v); };
  function ex(e, s) {
    if (!e) return s;
    switch (e.k) {
      case 'name': read(e.n, s, e); return s; case 'par': case 'cast': return ex(e.e, s); case 'inst': s = ex(e.e, s); if (e.bind) vars.delete(e.bind); return s;
      case 'bin': if (e.op === '&&' || e.op === '||') { const [a, b] = cond(e, s); return join(a, b); } return ex(e.r, ex(e.l, s));
      case 'un': if (e.op === '!') { const [a, b] = cond(e, s); return join(a, b); } return ex(e.e, s); case 'post': return ex(e.e, s);
      case 'cond': { const [t, f] = cond(e.c, s); return join(ex(e.a, t), ex(e.b, f)); }
      case 'asg': { const l = strip(e.l); if (l.k === 'name') { if (e.op !== '=') read(l.n, s, e); s = ex(e.r, s); return put(l, s, e); } if (slot(l)) return put(l, ex(e.r, s), e); return ex(e.r, ex(l, s)); }
      case 'call': return list(e.a, e.o && e.o.k !== 'type' ? ex(e.o, s) : s); case 'field': return ex(e.o, s); case 'idx': return ex(e.i, ex(e.a, s)); case 'mref': return e.o.k === 'type' ? s : ex(e.o, s);
      case 'new': s = list(e.a, ex(e.outer, s)); if (e.body) hide(seeds, () => members(e.body, s)); return s; case 'newarr': return ex(e.init, list(e.dx, s)); case 'arrinit': return list(e.els, s);
      case 'lam': hide(e.ps.map(p => p.n), () => inner(e.b, s)); return s; case 'switch': return sw(e, s, true);
    } return s; }
  function sw(e, s, value) {
    s = ex(e.e, s); const c = { sw: true, brk: null }; ctx.push(c); let out = null, prev = null;
    scoped(() => { for (const k of e.cases) { let q = e.arrow ? s : join(s, prev); for (const x of k.s) q = st(x, q, value); if (e.arrow) out = join(out, value && k.s[0].k === 'block' ? null : q); prev = q; } });
    ctx.pop(); if (!e.arrow) out = value ? null : prev; out = join(out, c.brk); return value || e.cases.some(k => k.def) ? out : join(out, s); }
  const loop = (labels, f) => { const c = { loop: true, brk: null, cont: null, labels }; ctx.push(c); const r = f(c); ctx.pop(); return join(r, c.brk); };
  let lab = [];
  function st(n, s, value) {
    if (!n) return s; const L = lab; lab = [];
    switch (n.k) {
      case 'block': return scoped(() => { for (const x of n.s) s = st(x, s); return s; });
      case 'local': for (const v of n.vars) { if (v.init) { s = ex(v.init, s); vars.delete(v.n); } else { vars.set(v.n, ++id); if (n.final) fin.add(id); } } return s;
      case 'expr': return ex(n.e, s); case 'arrowval': return ex(n.e, s); case 'yield': { s = ex(n.e, s); const c = ctx.findLast(x => x.sw); if (c) c.brk = join(c.brk, s); return null; }
      case 'if': { const [t, f] = cond(n.c, s); return join(scoped(() => st(n.a, t)), n.b ? scoped(() => st(n.b, f)) : f); }
      case 'while': return loop(L, () => { const [t, f] = cond(n.c, s); scoped(() => st(n.s, t)); return f; });
      case 'do': return loop(L, c => { const a = join(scoped(() => st(n.s, s)), c.cont); return cond(n.c, a)[1]; });
      case 'for': return scoped(() => { for (const x of n.init) s = st(x, s); return loop(L, c => { const [t, f] = n.c ? cond(n.c, s) : [s, null]; list(n.u, join(scoped(() => st(n.s, t)), c.cont)); return f; }); });
      case 'foreach': s = ex(n.e, s); return loop(L, () => { hide([n.n], () => st(n.s, s)); return s; });
      case 'return': s = ex(n.e, s); out = join(out, s); return null; case 'throw': ex(n.e, s); return null;
      case 'break': { const c = n.n ? ctx.findLast(x => x.labels && x.labels.includes(n.n)) : ctx.findLast(x => x.loop || x.sw); if (c) c.brk = join(c.brk, s); return null; }
      case 'continue': { const c = n.n ? ctx.findLast(x => x.labels && x.labels.includes(n.n)) : ctx.findLast(x => x.loop); if (c) c.cont = join(c.cont, s); return null; }
      case 'try': return scoped(() => { let q = s; for (const r of n.res) { q = ex(r.e, q); if (r.n) vars.delete(r.n); } const at = set.length, m0 = maybe; let out = scoped(() => st(n.b, q)); maybe = new Set([...m0, ...set.slice(at)]); for (const c of n.cs) out = join(out, hide([c.n], () => st(c.b, s))); if (n.f) maybe = new Set([...m0, ...set.slice(at)]); else maybe = m0; if (n.f) { const f = st(n.f, s); maybe = m0; if (f === null) return null; if (out !== null) for (const x of f) out = plus(out, x); } return out; });
      case 'switchs': return sw(n, s, false); case 'sync': return st(n.s, ex(n.e, s)); case 'empty': if (n.c) cond(n.c, s); return s;
      case 'label': { if (['while', 'do', 'for', 'foreach', 'label'].includes(n.s.k)) { lab = [...L, n.n]; return st(n.s, s); } const c = { brk: null, labels: [n.n] }; ctx.push(c); const r = st(n.s, s); ctx.pop(); return join(r, c.brk); }
      case 'localclass': hide(seeds, () => members(n.d.members, s)); return s;
    } return s; }
  const s0 = new Set(); for (const [n, f] of opts.final || []) { vars.set('this.' + n, ++id); fin.add(id); f.slot = id; if (opts.has && opts.has.has(f)) s0.add(id); if (!(opts.params || []).includes(n)) { vars.set(n, id); seeds.push(n); } seeds.push('this.' + n); }
  const end = join(st(body, s0), out); return end;
}
