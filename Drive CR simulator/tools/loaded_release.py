"""Build ../loaded_release: the page that only runs loaded .java files, with no comments in the published code. python3.12 tools/loaded_release.py"""
from pathlib import Path
import re, shutil, subprocess
root = Path(__file__).resolve().parents[1]
out = root.parent / 'loaded_release'
skip = {'gamecode', 'gamephysics', 'physworker', 'gamerender', 'aishot', 'shotnet_weights'}
for name in ['dist', 'dist2', 'dist3', 'vendor']:
    for a in (root / name).rglob('*'):
        if a.is_dir() or a.name == '.DS_Store': continue
        b = out / a.relative_to(root); st = a.stat()
        if b.exists() and b.stat().st_size == st.st_size and abs(b.stat().st_mtime - st.st_mtime) < 1: continue
        b.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(a, b)
for name in ['index.html', 'game.html']:
    html = (root / name).read_text()
    html = re.sub(r'(?m)^\s*//[^\n]*', '', html)
    (out / name).write_text(re.sub(r'/\*.*?\*/|<!--.*?-->', '', html, flags=re.S))
dest = out / 'src'; dest.mkdir(exist_ok=True)
files = sorted(p for p in (root / 'src').glob('*.js') if p.stem not in skip)
extra = {p.name for p in dest.glob('*.js')} - {p.name for p in files}
if extra: raise ValueError(f'Unexpected deployment files {extra}')
# one Node process for all files, with terser kept in a cache folder (npm's own start-up took over a minute on a busy Mac)
cache = Path.home() / '.cache' / 'drivecr-terser'
uv = ['uv', 'run', '--no-project', '--with', 'nodejs-wheel==22.14.0']
if not (cache / 'node_modules/terser/dist/bundle.min.js').exists():
    cache.mkdir(parents=True, exist_ok=True)
    subprocess.run([*uv, 'npm', 'install', '--prefix', str(cache), '--no-audit', '--no-fund', 'terser@5.39.0'], check=True)
js = """const fs = require('fs'), path = require('path'), [cache, dest, ...files] = process.argv.slice(1), terser = require(cache + '/node_modules/terser');
Promise.all(files.map(async f => { let s = fs.readFileSync(f, 'utf8'); if (path.basename(f) === 'javarun.js') s = s.split('export const EXAMPLE =')[0];
  const r = await terser.minify(s, { module: true, compress: false, mangle: false, format: { comments: false, beautify: true } }); fs.writeFileSync(path.join(dest, path.basename(f)), r.code + '\\n'); })).then(() => console.log(files.length + ' files built'), e => { console.error(e); process.exit(1); });"""
subprocess.run([*uv, 'node', '-e', js, str(cache), str(dest), *map(str, files)], check=True)
