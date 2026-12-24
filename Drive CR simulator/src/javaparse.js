// Drive CR browser copy: reads Java source into a tree (tokens, then a recursive-descent parser). Used by javac.js.
export class JavaError extends Error { constructor(msg, line, file) { super(msg); this.line = line; this.file = file; } }
const PRIM = new Set(['int', 'long', 'double', 'float', 'boolean', 'char', 'byte', 'short', 'void']);
const KEY = new Set('abstract assert boolean break byte case catch char class const continue default do double else enum extends final finally float for goto if implements import instanceof int interface long native new package private protected public return short static strictfp super switch synchronized this throw throws transient try void volatile while true false null'.split(' '));
const MODS = new Set(['public', 'private', 'protected', 'static', 'final', 'abstract', 'native', 'synchronized', 'transient', 'volatile', 'strictfp', 'default', 'sealed']);
const SEAL = new Set(['class', 'interface', 'abstract', 'public', 'static', 'private', 'protected', 'strictfp']);
const OPS = ['>>>=', '<<=', '...', '->', '::', '++', '--', '&&', '||', '==', '!=', '<=', '+=', '-=', '*=', '/=', '%=', '&=', '|=', '^=', '<<'];
const ESC = { n: '\n', t: '\t', r: '\r', b: '\b', f: '\f', s: ' ', 0: '\0', '"': '"', "'": "'", '\\': '\\' };

export function lexJava(src, file) {
  const T = []; T.newer = []; let i = 0, line = 1; const n = src.length, err = m => { throw new JavaError(m, line, file); };
  const esc = () => { const c = src[++i]; if (c === 'u') { while (src[i] === 'u') i++; const h = src.slice(i, i + 4); if (!/^[0-9a-fA-F]{4}$/.test(h)) err('bad \\u escape'); i += 4; return String.fromCharCode(parseInt(h, 16)); } if (/[0-7]/.test(c)) { const m = /^[0-3]?[0-7]?[0-7]/.exec(src.slice(i, i + 3))[0]; i += m.length; return String.fromCharCode(parseInt(m, 8)); } if (!(c in ESC)) err('illegal escape \\' + c); i++; return ESC[c]; };
  while (i < n) {
    const c = src[i];
    if (c === '\n') { line++; i++; continue; } if (/\s/.test(c) || c === '\uFEFF') { i++; continue; }
    if (c === '/' && src[i + 1] === '/') { while (i < n && src[i] !== '\n') i++; continue; }
    if (c === '/' && src[i + 1] === '*') { const l0 = line; i += 2; while (i < n && !(src[i] === '*' && src[i + 1] === '/')) { if (src[i] === '\n') line++; i++; } if (i >= n) throw new JavaError('this /* comment is never closed', l0, file); i += 2; continue; }
    if (/[\p{L}_$]/u.test(c)) { const m = /^[\p{L}\p{N}_$]+/u.exec(src.slice(i, i + 200))[0]; T.push({ k: KEY.has(m) ? 'kw' : 'id', v: m, line }); i += m.length; continue; }
    if (/\d/.test(c) || (c === '.' && /\d/.test(src[i + 1] || ''))) {
      const hf = /^0[xX]([\da-fA-F_]*)\.?([\da-fA-F_]*)[pP]([-+]?\d+)([fFdD]?)/.exec(src.slice(i, i + 80)); if (hf) { i += hf[0].length; const d = hf[2].replace(/_/g, ''), v = parseInt(hf[1].replace(/_/g, '') + d || '0', 16) * 2 ** (+hf[3] - 4 * d.length), f = /f/i.test(hf[4]); T.push({ k: 'num', v: f ? Math.fround(v) : v, t: f ? 'float' : 'double', line }); continue; }
      const m = /^(?:0[xX][\da-fA-F_]+|0[bB][01_]+|(?:\d[\d_]*)?\.?(?:\d[\d_]*)?(?:[eE][-+]?\d+)?)/.exec(src.slice(i, i + 80))[0]; i += m.length; let t = 'int', s = m.replace(/_/g, '');
      if (/^0[xXbB]/.test(s)) { if (/[lL]/.test(src[i] || '')) { t = 'long'; i++; } let b = BigInt(s); if (b >= (t === 'long' ? 1n << 64n : 1n << 32n)) err('the number ' + m + ' is too large'); b = BigInt.asIntN(t === 'long' ? 64 : 32, b); T.push({ k: 'num', v: Number(b), t, line }); continue; }
      const x = src[i] || ''; if (/[.eE]/.test(s)) t = 'double'; if (/[lL]/.test(x)) { t = 'long'; i++; } else if (/[fF]/.test(x)) { t = 'float'; i++; } else if (/[dD]/.test(x)) { t = 'double'; i++; }
      if (/[\p{L}_$]/u.test(src[i] || '')) err('bad number: ' + m + src[i]);
      if ((t === 'int' || t === 'long') && /^0\d*[89]\d*$/.test(s)) err('the number ' + m + ' starts with 0, so it is octal: only the digits 0 to 7 are possible');
      let v = (t === 'int' || t === 'long') && /^0[0-7]+$/.test(s) ? parseInt(s, 8) : Number(s); if (t === 'int' && v > 2147483648 || t === 'long' && v > 2 ** 63) err('the number ' + m + ' is too large' + (t === 'int' ? ' for an int (add L for a long)' : '')); if (t === 'float') v = Math.fround(v);
      T.push({ k: 'num', v, t, line }); continue;
    }
    if (src.startsWith('"""', i)) { const l0 = line; T.newer.push(['a text block', l0]); i += 3; while (src[i] !== '\n') i++; i++; line++; let s = ''; while (i < n && !src.startsWith('"""', i)) { if (src[i] === '\\') s += src[i++]; if (src[i] === '\n') line++; s += src[i++]; } i += 3; const L = s.split('\n'), ind = Math.min(...L.filter((x, j) => x.trim() || j === L.length - 1).map(x => /^[ \t]*/.exec(x)[0].length)); T.push({ k: 'str', v: L.map(x => x.slice(ind).replace(/[ \t]+$/, '')).join('\n').replace(/\\(\n|u+[0-9a-fA-F]{4}|[0-3][0-7]{0,2}|[4-7][0-7]?|[^])/g, (_, c) => c === '\n' ? '' : /^u+[0-9a-fA-F]{4}$/.test(c) ? String.fromCharCode(parseInt(c.slice(-4), 16)) : /^[0-7]/.test(c) ? String.fromCharCode(parseInt(c, 8)) : c in ESC ? ESC[c] : err('illegal escape \\' + c)), line: l0 }); continue; }
    if (c === '"') { let s = ''; i++; while (src[i] !== '"') { if (i >= n || src[i] === '\n') err('this "text" is never closed'); if (src[i] === '\\') s += esc(); else s += src[i++]; } i++; T.push({ k: 'str', v: s, line }); continue; }
    if (c === "'") { i++; let s; if (src[i] === '\\') s = esc(); else s = src[i++]; if (src[i] !== "'") err("a 'character' must be one letter (use \" \" for text)"); i++; T.push({ k: 'chr', v: s.charCodeAt(0), line }); continue; }
    const op = OPS.find(o => o[0] !== '>' && src.startsWith(o, i)) || c;
    if (!/^[-+*/%=<>!&|^~?:;,.(){}[\]@]/.test(op)) err('unexpected character ' + c);
    T.push({ k: 'op', v: op, line, adj: src[i + op.length] }); i += op.length;
  }
  T.push({ k: 'eof', v: '<end of file>', line }); return T;
}

const BIN = { '||': 1, '&&': 2, '|': 3, '^': 4, '&': 5, '==': 6, '!=': 6, '<': 7, '>': 7, '<=': 7, '>=': 7, instanceof: 7, '<<': 8, '>>': 8, '>>>': 8, '+': 9, '-': 9, '*': 10, '/': 10, '%': 10 };
const ASG = new Set(['=', '+=', '-=', '*=', '/=', '%=', '&=', '|=', '^=', '<<=', '>>=', '>>>=']);
export function parseJava(src, file) {
  const T = lexJava(src, file); let p = 0;
  const cur = () => T[p], is = v => T[p].v === v && T[p].k !== 'str' && T[p].k !== 'chr' && T[p].k !== 'num', at = (o, v) => { const t = T[p + o]; return !!t && t.v === v && (t.k === 'op' || t.k === 'kw' || t.k === 'id'); };
  const show = t => t.k === 'str' ? '"' + t.v + '"' : t.k === 'chr' ? "'" + String.fromCharCode(t.v) + "'" : t.v;
  const fail = (m, t = cur()) => { throw new JavaError(m, t.line, file); };
  const eat = v => { if (!is(v)) { const pr = T[p - 1]; fail(v === ';' ? `';' is missing after ${show(pr)}` : `'${v}' expected, but found ${show(cur())}`, v === ';' && pr ? pr : cur()); } return T[p++]; };
  const opt = v => is(v) ? (p++, true) : false;
  const ident = () => { const t = cur(); if (t.k !== 'id') fail(`a name is expected, but found ${show(t)}`); p++; return t.v; };
  const spec = f => { const q = p; try { const r = f(); if (r) return r; } catch (e) { if (!(e instanceof JavaError)) throw e; } p = q; return null; };
  const args = () => { eat('('); const a = []; if (!is(')')) do a.push(expr()); while (opt(',')); eat(')'); return a; };
  const targs = () => { eat('<'); const a = []; if (!is('>')) do { while (is('@')) anno(); if (opt('?')) { const w = opt('extends') ? 'extends' : opt('super') ? 'super' : ''; a.push(w ? { ...type(), w } : { parts: [{ n: 'Object' }], dims: 0, line: cur().line, w: '?' }); } else a.push(type()); } while (opt(',')); eat('>'); return a; };
  function type() {
    while (is('@')) anno(); const line = cur().line; let parts;
    if (T[p].k === 'kw' && PRIM.has(T[p].v)) parts = [{ n: T[p++].v }];
    else { parts = []; do { const q = { n: ident() }; if (is('<')) q.a = targs(); parts.push(q); } while (is('.') && T[p + 1].k === 'id' && (p++, true)); }
    let dims = 0; while (is('[') && at(1, ']')) { p += 2; dims++; }
    return { parts, dims, line };
  }
  function anno() { eat('@'); let n = ident(); while (opt('.')) n = ident(); if (is('(')) { let d = 0; do { if (is('(')) d++; if (is(')')) d--; if (cur().k === 'eof') fail("')' is missing"); p++; } while (d); } return n; }
  function mods() { const m = { ann: [] }; for (;;) { if (is('@') && !at(1, 'interface')) m.ann.push(anno()); else if (is('sealed') && T[p + 1].k === 'kw' && SEAL.has(T[p + 1].v)) { newer('sealed'); p++; } else if (is('non') && at(1, '-') && at(2, 'sealed')) p += 3; else if (MODS.has(cur().v) && (cur().k === 'kw' && !(is('default') && (at(1, ':') || at(1, '->'))) )) m[T[p++].v] = true; else { if (!!m.public + !!m.protected + !!m.private > 1) fail('only one of public, protected and private is possible'); return m; } } }
  const NEW = new Map(T.newer), newer = (w, l = cur().line) => { if (!NEW.has(w)) NEW.set(w, l); };   // Java words that came after version 8
  const tparams = () => { const a = []; if (!is('<')) return a; p++; do { while (is('@')) anno(); const n = ident(), more = []; let b = null; if (opt('extends')) { b = type(); while (opt('&')) more.push(type()); } a.push({ n, b, more }); } while (opt(',')); eat('>'); return a; };
  const typeList = () => { const a = []; do a.push(type()); while (opt(',')); return a; };
  const isTypeDecl = () => is('class') || is('interface') || is('enum') || (is('@') && at(1, 'interface')) || (is('record') && T[p + 1].k === 'id' && (at(2, '(') || at(2, '<')));
  function typeDecl(m) {
    const line = cur().line; if (is('@')) { p++; } const kind = T[p++].v, d = { k: 'class', kind, line, mods: m, name: ident(), file, sup: null, ifs: [], members: [] };
    d.tparams = tparams();
    if (kind === 'record') { newer('record', line); d.comps = params(); }
    if (opt('extends')) { if (kind === 'interface') d.ifs = typeList(); else d.sup = type(); } if (opt('implements')) d.ifs = typeList(); if (is('permits')) { p++; typeList(); }
    eat('{'); if (kind === 'enum') { d.consts = []; while (cur().k === 'id' || is('@')) { while (is('@')) anno(); const c = { line: cur().line, n: ident() }; c.args = is('(') ? args() : []; if (is('{')) { p++; c.body = bodyOf(d.name, 'class'); } d.consts.push(c); if (!opt(',')) break; } if (!opt(';') && !is('}')) fail(`',', ';' or '}' expected in the enum, but found ${show(cur())}`); }
    d.members = bodyOf(d.name, kind); return d;
  }
  function params() { eat('('); const a = []; if (!is(')')) do { const m = mods(), t = type(), va = opt('...'); if (va) t.dims++; if (is('this')) { p++; continue; } const line = cur().line, n = ident(); while (is('[')) { p++; eat(']'); t.dims++; } a.push({ n, t, va, final: m.final, line }); } while (opt(',')); eat(')'); return a; }
  function bodyOf(cname, kind) {   // members up to and with the closing }
    const out = [];
    while (!is('}')) {
      if (cur().k === 'eof') fail(`the class ${cname} is never closed: a '}' is missing`);
      if (opt(';')) continue;
      const line = cur().line; if (is('{') || (is('static') && at(1, '{'))) { const st = opt('static'); out.push({ k: 'init', static: st, line, body: block() }); continue; }
      const m = mods(); if (isTypeDecl()) { const d = typeDecl(m); if (kind === 'interface') d.mods.static = true; out.push(d); continue; }
      const tp = tparams();
      if (cur().k === 'id' && cur().v === cname && (at(1, '(') || at(1, '{'))) { p++; const ps = is('(') ? params() : null, thr = opt('throws') ? typeList() : []; out.push({ k: 'ctor', thr, line, mods: m, tparams: tp, params: ps, body: is('{') ? block() : (eat(';'), null) }); continue; }
      const t = type(); if (is('(')) fail('this method has no return type (or a constructor name that is not ' + cname + ')'); const nl = cur().line, n = ident();
      if (is('(')) { const ps = params(); while (is('[')) { p++; eat(']'); t.dims++; } const thr = opt('throws') ? typeList() : []; if (opt('default')) expr(); if (kind === 'interface' && m.private) newer('a private method in an interface', nl); const b = is('{') ? block() : (eat(';'), null); out.push({ k: 'method', thr, line: nl, mods: m, tparams: tp, ret: t, n, params: ps, body: b }); continue; }
      out.push({ k: 'field', line, mods: kind === 'interface' ? { ...m, static: true, final: true } : m, vars: declarators(t, n, nl) }); eat(';');
    }
    p++; return out;
  }
  function declarators(t, n, line) { const vs = []; for (;;) { let dims = t.dims; while (is('[')) { p++; eat(']'); dims++; } vs.push({ n, t: { ...t, dims }, line, init: opt('=') ? (is('{') ? arrinit() : expr()) : null }); if (!opt(',')) return vs; line = cur().line; n = ident(); } }
  function arrinit() { const line = eat('{').line, els = []; while (!is('}')) { els.push(is('{') ? arrinit() : expr()); if (!opt(',')) break; } eat('}'); return { k: 'arrinit', els, line }; }
  function block() { const line = eat('{').line, s = []; while (!is('}')) { if (cur().k === 'eof') fail("a '}' is missing (this '{' is never closed)", { line }); s.push(stmt()); } p++; return { k: 'block', s, line }; }
  const isDecl = () => { const q = p, r = (() => { try { if (cur().k === 'kw' && !PRIM.has(cur().v)) return false; type(); return cur().k === 'id' && !is('instanceof') && ['=', ';', ',', ':', '['].some(v => at(1, v)); } catch (e) { return false; } })(); p = q; return r; };
  function localDecl(m) { const t = type(), line = cur().line; for (const w of ['static', 'public', 'private', 'protected']) if (m[w]) fail(`${w} is not possible inside a method`); if (t.parts[0].n === 'var') newer('var', line); return { k: 'local', line, final: m.final, vars: declarators(t, ident(), line) }; }
  function stmt() {
    const t = cur(), line = t.line, S = o => ({ line, ...o });
    if (is('{')) return block(); if (opt(';')) return S({ k: 'empty' });
    if (t.k === 'id' && at(1, ':') && !at(1, '::')) { p += 2; return S({ k: 'label', n: t.v, s: stmt() }); }
    if (is('@') || is('final') || is('abstract') || is('static') || isTypeDecl()) { const m = mods(); if (isTypeDecl()) { if (is('enum') || is('interface')) newer('an enum or interface inside a method', line); return S({ k: 'localclass', d: typeDecl(m) }); } const d = localDecl(m); eat(';'); return d; }
    if (t.k === 'kw') switch (t.v) {
      case 'if': { p++; eat('('); const c = expr(); eat(')'); const a = stmt(), b = opt('else') ? stmt() : null; return S({ k: 'if', c, a, b }); }
      case 'while': { p++; eat('('); const c = expr(); eat(')'); return S({ k: 'while', c, s: stmt() }); }
      case 'do': { p++; const s = stmt(); eat('while'); eat('('); const c = expr(); eat(')'); eat(';'); return S({ k: 'do', c, s }); }
      case 'for': { p++; eat('('); const q = p, m = mods(); if (isDecl()) { const ty = type(), l2 = cur().line, n = ident(); if (opt(':')) { if (ty.parts[0].n === 'var') newer('var', l2); const e = expr(); eat(')'); return S({ k: 'foreach', t: ty, n, final: m.final, e, s: stmt() }); } p = q; }
        let init = []; if (!is(';')) { const m2 = mods(); if (isDecl()) init = [localDecl(m2)]; else do init.push({ k: 'expr', line: cur().line, e: expr() }); while (opt(',')); } eat(';'); const c = is(';') ? null : expr(); eat(';'); const u = []; if (!is(')')) do u.push(expr()); while (opt(',')); eat(')'); return S({ k: 'for', init, c, u, s: stmt() }); }
      case 'return': { p++; const e = is(';') ? null : expr(); eat(';'); return S({ k: 'return', e }); }
      case 'break': case 'continue': { p++; const n = cur().k === 'id' ? ident() : null; eat(';'); return S({ k: t.v, n }); }
      case 'throw': { p++; const e = expr(); eat(';'); return S({ k: 'throw', e }); }
      case 'assert': { p++; const c = expr(), m = opt(':') ? expr() : null; eat(';'); return S({ k: 'empty', c, m }); }
      case 'synchronized': { p++; eat('('); const e = expr(); eat(')'); return S({ k: 'sync', e, s: block() }); }
      case 'try': { p++; const res = []; if (opt('(')) { while (!is(')')) { mods(); if (isDecl()) { const ty = type(), n = ident(); if (ty.parts[0].n === 'var') newer('var', line); eat('='); res.push({ t: ty, n, e: expr(), line }); } else { newer('try (name)', line); res.push({ e: expr(), line }); } if (!opt(';')) break; } eat(')'); } const b = block(), cs = []; while (is('catch')) { const l = T[p++].line; eat('('); mods(); const ts = [type()]; while (opt('|')) ts.push(type()); const n = ident(); eat(')'); cs.push({ ts, n, b: block(), line: l }); } const f = opt('finally') ? block() : null; if (!cs.length && !f && !res.length) fail("'try' without 'catch' or 'finally'", t); return S({ k: 'try', res, b, cs, f }); }
      case 'switch': { const e = switchBody(); if (is('.') ) fail('a switch expression needs ( ) here'); return S({ ...e, k: 'switchs' }); }
      case 'case': case 'default': fail(`'${t.v}' outside a switch (is a '{' or '}' in the wrong place?)`); break;
      case 'else': fail("'else' without 'if' (is a '}' or ';' in the wrong place?)"); break; case 'catch': case 'finally': fail(`'${t.v}' without 'try'`);
    }
    if (t.k === 'id' && t.v === 'yield' && !['=', '.', '(', '++', '--', '['].some(v => at(1, v))) { p++; const e = expr(); eat(';'); return S({ k: 'yield', e }); }
    if (isDecl()) { const d = localDecl({}); eat(';'); return d; }
    const e = expr(); if (!['call', 'asg', 'new', 'post', 'switch'].includes(e.k) && !(e.k === 'un' && /\+\+|--/.test(e.op))) { if (!is(';')) eat(';'); fail('this is not a statement', t); } eat(';'); return S({ k: 'expr', e });
  }
  function switchBody() {
    const line = eat('switch').line; eat('('); const e = expr(); eat(')'); eat('{'); const cases = []; let arrow = false;
    while (!is('}')) { const c = { line: cur().line, labels: [], s: [] }; if (cur().k === 'eof') fail("this switch is never closed: a '}' is missing", { line });
      if (opt('default')) c.def = true; else { eat('case'); do { if (opt('default')) c.def = true; else c.labels.push(tern()); } while (opt(',')); }
      if (c.labels.length > 1) newer('case A, B', c.line); if (opt('->')) { newer('case ->', c.line); arrow = true; if (is('{')) c.s = [block()]; else if (is('throw')) c.s = [stmt()]; else { const l = cur().line, x = expr(); eat(';'); c.s = [{ k: 'arrowval', line: l, e: x }]; } }
      else { eat(':'); while (!is('case') && !is('}') && !(is('default') && (at(1, ':') || at(1, '->')))) c.s.push(stmt()); }
      cases.push(c); }
    p++; return { k: 'switch', line, e, cases, arrow };
  }
  // ---- expressions
  const isLambda = () => { if (cur().k === 'id' && at(1, '->')) return true; if (!is('(')) return false; let d = 0, q = p; do { const t = T[q]; if (t.k === 'op') { if (t.v === '(') d++; else if (t.v === ')') d--; } if (t.k === 'eof') return false; q++; } while (d); return T[q].k === 'op' && T[q].v === '->'; };
  function lambda() { const line = cur().line; let ps = []; if (cur().k === 'id') ps = [{ n: ident(), line }]; else { eat('('); if (!is(')')) do { if (cur().k === 'id' && (at(1, ',') || at(1, ')'))) ps.push({ n: ident(), line }); else { mods(); const t = type(); if (t.parts[0].n === 'var') newer('var', line); ps.push({ t: t.parts[0].n === 'var' ? undefined : t, n: ident(), line }); } } while (opt(',')); eat(')'); } eat('->'); return { k: 'lam', ps, line, b: is('{') ? block() : expr() }; }
  function expr() {
    if (isLambda()) return lambda(); const l = tern(); if (cur().k !== 'op') return l;
    let op = cur().v, n = 1; if (op === '>') { let s = '>', q = p; while (T[q].adj === '>' || T[q].adj === '=') { q++; s += T[q].v; n++; if (T[q].v[0] === '=') break; } op = s; }
    if (ASG.has(op)) { const line = cur().line; p += n; if (!['name', 'field', 'idx'].includes(l.k)) fail('only a variable can be on the left of ' + op, { line }); return { k: 'asg', op, l, r: is('{') ? arrinit() : expr(), line }; }
    return l;
  }
  function tern() { const c = binary(1); if (is('?')) { const line = T[p++].line, a = isLambda() ? lambda() : tern(); eat(':'); const b = isLambda() ? lambda() : tern(); return { k: 'cond', c, a, b, line }; } return c; }
  function binop() { const t = cur(); if (t.k === 'kw') return t.v === 'instanceof' ? [t.v, 1] : null; if (t.k !== 'op') return null; if (t.v === '>') { let s = '>', q = p; while ((T[q].adj === '>' || T[q].adj === '=') && s.length < 4) { q++; s += T[q].v; if (T[q].v[0] === '=') break; } return s in BIN ? [s, s === '>=' && T[p + 1].v === '==' ? 1 : q - p + 1] : null; } return t.v in BIN ? [t.v, 1] : null; }
  function binary(min) {
    let l = unary();
    for (;;) { const o = binop(); if (!o || BIN[o[0]] < min) return l; const line = cur().line; p += o[1];
      if (o[0] === 'instanceof') { opt('final'); const t = type(); l = { k: 'inst', e: l, t, bind: cur().k === 'id' ? ident() : null, line }; if (l.bind) newer('instanceof with a new name', line); } else l = { k: 'bin', op: o[0], l, r: binary(BIN[o[0]] + 1), line }; }
  }
  function unary() {
    const t = cur(), line = t.line;
    if (t.k === 'op') {
      if (t.v === '-' && T[p + 1].k === 'num' && !at(2, '.')) { const x = T[p + 1]; if (x.t !== 'long' || true) { p += 2; if (x.v === 2147483648 && x.t === 'int') return post({ k: 'lit', t: 'int', v: -2147483648, line }); return post({ k: 'lit', t: x.t, v: x.t === 'int' || x.t === 'long' ? 0 - x.v : -x.v, line }); } }
      if (['+', '-', '!', '~', '++', '--'].includes(t.v)) { p++; return { k: 'un', op: t.v, e: unary(), line }; }
      if (t.v === '(') {
        if (isLambda()) return lambda();
        const c = spec(() => { p++; const ty = type(); while (opt('&')) type(); if (!opt(')')) return null; const n = cur(); if (PRIM.has(ty.parts[0].n) && !ty.dims) return ty; return n.k === 'id' || n.k === 'num' || n.k === 'str' || n.k === 'chr' || ['(', '!', '~'].includes(n.v) || (n.k === 'kw' && /^(new|this|super|true|false|null|switch|int|double|float|long|char|byte|short|boolean)$/.test(n.v)) ? ty : null; });
        if (c) return { k: 'cast', t: c, e: isLambda() ? lambda() : unary(), line };
      }
    }
    return post(primary());
  }
  function post(e) {
    for (;;) { const line = cur().line;
      if (is('.')) { p++; if (is('new')) { const n = creator(); n.outer = e; e = n; continue; } if (is('class')) { p++; e = { k: 'cls', e, line }; continue; } if (is('this')) { p++; e = { k: 'this', q: e, line }; continue; } if (is('super')) { p++; e = { k: 'super', q: e, line }; continue; }
        let ta; if (is('<')) ta = targs(); const n = ident(), l2 = T[p - 1].line; e = is('(') ? { k: 'call', o: e, n, a: args(), ta, line: l2 } : { k: 'field', o: e, n, line: l2 }; continue; }
      if (is('[')) { if (at(1, ']')) break; p++; const i = expr(); eat(']'); e = { k: 'idx', a: e, i, line }; continue; }
      if (is('++') || is('--')) { e = { k: 'post', op: T[p++].v, e, line }; continue; }
      if (is('::')) { p++; const n = opt('new') ? 'new' : ident(); e = { k: 'mref', o: e, n, line }; continue; }
      return e; }
    return e;
  }
  function creator() {
    const line = eat('new').line, t0 = cur(); while (is('@')) anno(); let t; { const parts = []; if (t0.k === 'kw' && PRIM.has(t0.v)) { p++; parts.push({ n: t0.v }); } else do { const q = { n: ident() }; if (is('<')) q.a = targs(); parts.push(q); } while (opt('.')); t = { parts, dims: 0, line }; }
    if (is('[')) { const dx = []; let dims = 0; while (is('[')) { p++; if (is(']')) { p++; dims++; } else { if (dims) fail('array size missing'); dx.push(expr()); eat(']'); } } return { k: 'newarr', t, dx, dims: dims + dx.length, init: is('{') ? (dx.length ? fail('an array has a size or a list { }, not both') : arrinit()) : dx.length ? null : fail('array size missing'), line }; }
    const n = { k: 'new', t, a: args(), line }; if (is('{')) { const q = t.parts.at(-1).a; if (q && !q.length) newer('new X<>() { }', line); p++; n.body = bodyOf('', 'class'); } return n;
  }
  function primary() {
    const t = cur(), line = t.line;
    if (t.k === 'num') { p++; if (t.v === 2147483648 && t.t === 'int') fail('the number 2147483648 is too large for an int (add L for a long)', t); return { k: 'lit', t: t.t, v: t.v, line }; } if (t.k === 'str') { p++; return { k: 'lit', t: 'String', v: t.v, line }; } if (t.k === 'chr') { p++; return { k: 'lit', t: 'char', v: t.v, line }; }
    if (t.k === 'id') {
      const g = spec(() => { const ty = type(); return is('::') && (ty.dims || ty.parts.some(x => x.a)) ? ty : (is('.') && at(1, 'class') && ty.dims) ? ty : null; }); if (g) return { k: 'type', t: g, line };
      p++; return is('(') ? { k: 'call', o: null, n: t.v, a: args(), line } : { k: 'name', n: t.v, line };
    }
    if (t.v === '(' && t.k === 'op') { p++; const e = expr(); eat(')'); return { k: 'par', e, line }; }
    if (t.k === 'kw') { if (t.v === 'true' || t.v === 'false') { p++; return { k: 'lit', t: 'boolean', v: t.v === 'true', line }; } if (t.v === 'null') { p++; return { k: 'lit', t: 'null', v: null, line }; }
      if (t.v === 'this' || t.v === 'super') { p++; return is('(') ? { k: 'call', o: null, n: t.v, a: args(), ctor: true, line } : { k: t.v, line }; }
      if (t.v === 'new') return creator(); if (t.v === 'switch') { newer('a switch that gives a value', line); return switchBody(); }
      if (PRIM.has(t.v)) { const ty = type(); return { k: 'type', t: ty, line }; } }
    fail(t.k === 'eof' ? "the file ends too early: a '}' or ')' is missing" : `${show(t)} is not expected here`, t);
  }
  // ---- the file
  const F = { file, imports: [], types: [] }; while (is('@')) { if (isTypeDecl()) break; const q = p; mods(); if (is('package')) break; p = q; break; }
  if (opt('package')) { F.pkg = ''; while (!is(';')) { if (cur().k === 'eof') fail("';' is missing after package"); F.pkg += T[p++].v; } p++; }
  while (opt(';')) ; while (opt('import')) { const st = opt('static'), line = cur().line, a = [ident()]; let star = false; while (opt('.')) { if (opt('*')) { star = true; break; } a.push(ident()); } eat(';'); while (opt(';')) ; F.imports.push({ st, star, a, line }); }
  while (cur().k !== 'eof') { if (opt(';')) continue; const m = mods(); if (!isTypeDecl()) fail(is('}') ? "there is one '}' too many (or a '{' is missing above)" : `class expected, but found ${show(cur())}`); F.types.push(typeDecl(m)); }
  F.ids = new Set(T.filter(t => t.k === 'id').map(t => t.v)); F.newer = [...NEW]; return F;
}
