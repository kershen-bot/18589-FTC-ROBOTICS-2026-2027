#!/bin/bash
# Builds vendor/mujoco from the official MuJoCo 4.0.1 source with link-time optimisation and wasm SIMD (Tue, Dec 15, 2026).
# The official web package builds with link-time optimisation OFF. This build gives the same numbers bit for bit
# (checked with tests/test_engine.mjs) and runs about 1.34x faster. Do NOT add -ffast-math, -mavx or relaxed SIMD:
# they change the order of additions and so the results. The official build is kept in vendor/mujoco/official.
# Needs: git, python 3.10+, uv. Run from an empty work folder: bash build_mujoco_fast.sh /path/to/latest_dev
set -e
OUT="$1/vendor/mujoco"
git clone -q --depth 1 --branch 4.0.1 https://github.com/google-deepmind/mujoco
git clone -q --depth 1 https://github.com/emscripten-core/emsdk
export EMSDK_PYTHON="$(python3.12 -c 'import sys,os;print(os.path.realpath(sys.executable))')"
export PATH="$(dirname "$EMSDK_PYTHON"):$PATH"
./emsdk/emsdk install 4.0.10 && ./emsdk/emsdk activate 4.0.10 && source emsdk/emsdk_env.sh   # (4.0.10: the version MuJoCo's own build uses)
uv venv -q tools && uv pip install -q --python tools/bin/python cmake ninja && export PATH="$PWD/tools/bin:$PATH"
python3.12 - <<'PY'
p = 'mujoco/wasm/CMakeLists.txt'; s = open(p).read()
for a, b in [('"-s ASSERTIONS=1"', '"-s ASSERTIONS=0"\n    "-O3"\n    "-flto"'), ('"-gsource-map"\n    "-g"', '"--profiling-funcs"'),
             ('${EMCC_LINKER_FLAGS} "--emit-tsd mujoco.d.ts")', '${EMCC_LINKER_FLAGS})'), ('-fexceptions")', '-fexceptions -msimd128")')]:
    assert a in s, a
    s = s.replace(a, b, 1)
open(p, 'w').write(s)
PY
cd mujoco
emcmake cmake -B build_fast -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON -DMUJOCO_WASM_THREADS=OFF \
  -DMUJOCO_BUILD_TESTS_WASM=OFF -DMUJOCO_ENABLE_AVX=OFF -DMUJOCO_ENABLE_AVX_INTRINSICS=OFF "-DCMAKE_C_FLAGS=-msimd128 -ffile-prefix-map=${PWD%/*}=/build" "-DCMAKE_CXX_FLAGS=-ffile-prefix-map=${PWD%/*}=/build"   # (keeps this computer's folder names out of the engine file, which is published)
cmake --build build_fast --target mujoco_wasm --parallel 6
cp wasm/dist/mujoco.js wasm/dist/mujoco.wasm "$OUT/"
