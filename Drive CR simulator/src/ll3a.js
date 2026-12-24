// Limelight 3A: the real camera's numbers and a timing model, so every AI in the sim sees what the real camera would see,
// as late and as often as the real camera would deliver it. Sources (checked 2026-12-13):
//   docs.limelightvision.io hardware comparison + Limelight 3A quick-start: OV5647 colour rolling shutter, H 54.5 x V 42 deg,
//     colour 90 fps @ 640x480, AprilTag 50 fps @ 640x480 (2x downscale) / 20 fps @ 1280x960, 4 W, USB-C, neural nets run on
//     the CPU only (no Google Coral on the 3A).
//   goBILDA product page: quad-core Cortex-A72 @ 1.5 GHz.
//   huggingface.co/ftc8565/replitedet-s0: the 3A loads only full-INT8 .tflite with uint8 NHWC input; a 320x320 0.86 M-param
//     detector took 52.8 ms per frame on a 3A; SSD-MobileNetV2 (320) took 86.5 ms.
//   PhotonVision e2e-latency notes: frame timestamps are ~11 ms behind the true exposure on a similar USB rolling-shutter cam.
// ESTIMATES (marked est): exposure, readout, USB/SDK hop, the per-MAC speed and the fixed neural overhead.

export const LL3A = {
  name: 'Limelight 3A', sensor: 'OV5647 colour, rolling shutter', hfovDeg: 54.5, vfovDeg: 42.0,
  cpu: '4x Cortex-A72 @ 1.5 GHz', accelerator: 'none (CPU only, no Coral)', power_W: 4, mass_kg: 0.091,
  modelFormat: 'full INT8 .tflite, uint8 NHWC input (float / fp16 / weight-only rejected)',
  pipelines: {
    apriltag:     { label: 'AprilTag 640x480',  w: 640,  h: 480, fps: 50 },
    apriltag_hi:  { label: 'AprilTag 1280x960', w: 1280, h: 960, fps: 20 },
    color:        { label: 'Colour blob',       w: 640,  h: 480, fps: 90 },
    neural:       { label: 'Neural detector (CPU)', w: 640, h: 480, fps: null },   // fps comes from the model's cost
  },
  exposureMs: 3.0,          // est: short exposure, as FTC teams tune for AprilTags
  readoutMs: 8.0,           // est: OV5647 640x480 rows read top to bottom (rolling shutter)
  usbSdkMs: 3.0,            // est: USB-C hop to the Control Hub + SDK JSON parse
  pixelNoise: 0.25,         // est: AprilTag corner noise, pixels (1 sigma)
  imuYawNoiseDeg: 0.15,     // est: BHI260 IMU heading error fed to MegaTag2 (1 sigma)
  // neural speed, from two models measured on a real 3A (52.8 ms and 86.5 ms): est 9.5 GMAC/s INT8 + 6 ms resize/NMS
  neuralFixedMs: 6.0, neuralGmacPerS: 9.5,
};

// The model the sim runs when a neural pipeline is picked (filled in by detector.js if the custom detector is loaded).
export function neuralLatencyMs(gmac) { return LL3A.neuralFixedMs + 1000 * gmac / LL3A.neuralGmacPerS; }

// Reference points so the speed model can be checked on screen
export const NEURAL_REFERENCE = [
  { name: 'SSD-MobileNetV2 320 (Limelight default style)', gmac: 0.78, measuredMs: 86.5 },
  { name: 'RepLiteDet-S0 320 (FTC 8565)', gmac: null, measuredMs: 52.8 },
];

// Timing of one frame on the 3A. t = sim time the exposure starts. Returns when each stage happens.
export function frameTiming(pipe, t, procMs) {
  const p = LL3A.pipelines[pipe] || LL3A.pipelines.apriltag;
  const frameMs = 1000 / (p.fps || (1000 / procMs));
  const proc = procMs ?? frameMs;                                           // CPU-bound: one frame of work per frame time
  const mid = t + (LL3A.exposureMs / 2 + LL3A.readoutMs / 2) / 1000;        // the moment the picture "is" (middle of exposure + readout)
  const captureMs = LL3A.exposureMs + LL3A.readoutMs;                       // what getCaptureLatency() reports (est)
  const ready = t + (captureMs + proc + LL3A.usbSdkMs) / 1000;              // when the Control Hub can read it
  return { mid, ready, captureMs, targetingMs: proc, frameMs };
}

// Small seeded random numbers so a run with the same inputs repeats exactly (no drift between runs of the sim itself)
export function seeded(seed = 1) {
  let s = seed >>> 0;
  const u = () => { s = (s + 0x6D2B79F5) >>> 0; let t = s; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  const g = () => { let a = 0; while (a === 0) a = u(); return Math.sqrt(-2 * Math.log(a)) * Math.cos(2 * Math.PI * u()); };
  return { u, g };
}
