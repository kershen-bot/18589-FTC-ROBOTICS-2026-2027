// The camera sensor model of src/llworker.js (motion blur + noise), compiled to WebAssembly with SIMD.
// Same double arithmetic, same noise generator, same order: the bytes are identical to the JavaScript form
// (tests/test_sensor.mjs). Build: tools/build_sensor.sh. No fast-math (it would change the rounding).
#include <stddef.h>
#include <stdint.h>
#include <wasm_simd128.h>

static inline uint32_t next(uint32_t *s) { uint32_t x = *s; x ^= x << 13; x ^= x >> 17; x ^= x << 5; *s = x; return x & 65535u; }
static inline uint8_t clip(double v) { return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)(int32_t)(v + 0.5); }

// rgba rows are bottom-up (WebGL); rgb comes out top-down
void sensor_plain(const uint8_t *rgba, uint8_t *rgb, int w, int h, double noise, uint32_t seed, const float *gn) {
  uint32_t s = seed ? seed : 1;
  for (int y = 0; y < h; y++) {
    const uint8_t *row = rgba + (size_t)(h - 1 - y) * w * 4;
    for (int x = 0; x < w; x++, rgb += 3) {
      const uint8_t *p = row + 4 * x;
      rgb[0] = clip((double)p[0] + noise * (double)gn[next(&s)]);
      rgb[1] = clip((double)p[1] + noise * (double)gn[next(&s)]);
      rgb[2] = clip((double)p[2] + noise * (double)gn[next(&s)]);
    }
  }
}

// sx[x*T+k], sy[y*T+k]: byte offsets of the k-th blur sample (computed by the caller in JavaScript)
void sensor_blur(const uint8_t *rgba, uint8_t *rgb, int w, int h, const int32_t *sx, const int32_t *sy, int T, double noise, uint32_t seed, const float *gn) {
  uint32_t s = seed ? seed : 1;
  const double t = (double)T;
  for (int y = 0; y < h; y++) {
    const int32_t *py = sy + (size_t)y * T;
    const int32_t *px = sx;
    for (int x = 0; x < w; x++, rgb += 3, px += T) {
      v128_t sum = wasm_i16x8_splat(0);   // at most 25 samples of 255: fits 16 bits
      for (int k = 0; k < T; k++) sum = wasm_i16x8_add(sum, wasm_u16x8_extend_low_u8x16(wasm_v128_load32_zero(rgba + py[k] + px[k])));
      rgb[0] = clip((double)wasm_u16x8_extract_lane(sum, 0) / t + noise * (double)gn[next(&s)]);
      rgb[1] = clip((double)wasm_u16x8_extract_lane(sum, 1) / t + noise * (double)gn[next(&s)]);
      rgb[2] = clip((double)wasm_u16x8_extract_lane(sum, 2) / t + noise * (double)gn[next(&s)]);
    }
  }
}
