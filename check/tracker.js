/* tracker.js — head-coupled perspective tracker: front camera + gyroscope, fused and predicted.
 *
 *   import { startTracking, stopTracking, recenter } from './tracker.js';
 *   button.addEventListener('click', () => {            // MUST be called straight from a tap (see "Permissions")
 *     startTracking(pose => { ... }, options).then(status => { ... });
 *   });
 *
 * ── What onPose receives (once per display frame, plus an optional late update, see lateUpdate) ──────────────
 *   x, y, z   eye position (midpoint between the two pupils) in MILLIMETRES, in the SCREEN FRAME:
 *               origin  = centre of the physical screen
 *               +x      = towards the right edge of the screen as the user sees it
 *               +y      = towards the TOP edge of the screen (note: CSS y points down; negate for CSS)
 *               +z      = out of the glass towards the user; z is the viewing distance from the screen plane
 *             x and y are measured from the calibrated neutral direction, so "looking straight at the screen"
 *             is x = y = 0 (see "Neutral").  z is always the absolute distance.
 *   xn,yn,zn  the same in screen-widths (x / screenWidthMm …) for resolution-independent consumers.
 *   t         the time the pose is predicted FOR (performance.now() clock, ms): rAF timestamp + displayLatencyMs.
 *   tracking  true while the camera sees the face.   state: 'calibrating' | 'tracking' | 'coasting' | 'easing' | 'gyro' | 'idle'
 *   ax, ay    absolute (un-neutralised) position in mm from pure geometry, for debugging.
 *
 * ── Geometry (assumptions are explicit and overridable) ──────────────────────────────────────────────────────
 *   Pinhole camera in the screen plane, optical axis along +z, no lens distortion.
 *   focal length in pixels   f = (max(videoW, videoH) / 2) / tan(fovLongDeg / 2)
 *   viewing distance         Z = f · ipdMm / ipdPixels                (ipdMm default 63, adult mean)
 *   camera-relative position X = -(px - W/2) · Z / f ,  Y = -(py - H/2) · Z / f
 *       (the frames getUserMedia delivers are NOT mirrored and are upright for the current UI orientation:
 *        a point towards the screen's right edge appears on the image's left, a point above appears at the top)
 *   eye in screen frame      E = cameraOffset + (X, Y, Z)
 *   Note X = -(px - W/2) · ipdMm / ipdPixels: the lateral position does not depend on the field of view at all
 *   (the face is its own ruler). Only Z does. A 10 % error in fovLongDeg is a 10 % error in distance.
 *   ASSUMED: fovLongDeg = 72 (iPhone 11-16 front camera, 23 mm-equivalent, ≈74° across the long side of the
 *   4:3 sensor, minus a small video crop). Older Face-ID iPhones (X/XS/XR, 32 mm-equiv) are ≈57°.
 *   Verify once per device with setFovFromKnownDistance(mm): hold the phone a ruler-measured distance away.
 *   ASSUMED: camera position = horizontally centred, 5 mm below the top edge of the display (inside the
 *   Dynamic Island / notch), i.e. cameraOffsetMm = [0, screenHeightMm/2 - 5]. The true lens is 5-10 mm left or
 *   right of centre depending on the model; neutral calibration absorbs that.
 *   ASSUMED: physical screen size from CSS pixels: iPhone @3x = 460 ppi (0.1657 mm per CSS px), @2x = 326 ppi.
 *
 * ── Neutral ──────────────────────────────────────────────────────────────────────────────────────────────────
 *   Over the first calibrateMs (500 ms) of stable tracking the mean eye direction is taken as "straight on" and
 *   subtracted (in tangent space), so the user's habitual hold reads x = y = 0 regardless of camera offset,
 *   principal-point error or a tilted grip. recenter() repeats this on demand. Pass calibrate:false for pure
 *   geometry (x = y = 0 only when the eye is truly on the screen normal through the centre).
 *
 * ── Gyroscope (W3C DeviceOrientation Event spec, "orientation-event", §3.1 device frame, §3.2 rotation rate) ─
 *   Device frame: x in the screen plane towards the right of the screen, y towards the top, z out of the screen.
 *   rotationRate.alpha / beta / gamma are the rotation rates about the device X / Y / Z axes respectively
 *   (NOT the Z-X'-Y'' order of deviceorientation), in deg/s, right-hand rule (positive = clockwise when looking
 *   along the positive axis). In portrait the device frame is exactly the screen frame above.
 *   A world-fixed point P seen from a body rotating with angular velocity ω moves as dP/dt = -ω × P, so for the
 *   eye direction u = x/z, v = y/z:
 *        du/dt = -ωy (1 + u²) + ωx u v + ωz v
 *        dv/dt = +ωx (1 + v²) - ωy u v - ωz u
 *   Sanity: tipping the top of the phone towards you is +ωx; the screen normal swings down, the eye ends up
 *   above it: dv/dt = +ωx > 0.  Turning the right edge away from you is +ωy; the eye ends up left: du/dt < 0.
 *   For other UI orientations the device-frame vector is rotated about z by screen.orientation.angle.
 *   Fusion: the gyro-induced change of (u, v) is integrated continuously and its history kept. Each camera
 *   frame is compared with the estimate AT ITS CAPTURE TIME (arrival time minus the camera latency). What the
 *   gyro cannot explain (head or phone translation) is tracked by a constant-velocity Kalman filter in
 *   steady-state (alpha-beta) form whose bandwidth opens with the innovation relative to the measurement noise
 *   (noise is learned online). The pose handed out is that estimate propagated to "frame time + display
 *   latency": + gyro integral since capture (+ last rate held for the few ms beyond the newest sample)
 *             + filtered translation velocity x elapsed time.
 *   There is no other smoothing stage. The only extra element is a short slew (slewMs) that pays out each
 *   camera correction over about one display frame instead of stepping it, so 30 Hz corrections do not judder.
 *   Runtime consistency check: camera frame-to-frame motion is correlated against the gyro prediction over a
 *   bank of candidate delays. The best delay IS the measured camera latency (used for prediction); the
 *   regression gain should be ≈1. If the correlation is clearly negative or the gain is far from 1 (wrong
 *   sign, wrong axis, rad/s instead of deg/s) the gyro is switched off and status.gyro.ok becomes false.
 *
 * ── Permissions (iOS) ────────────────────────────────────────────────────────────────────────────────────────
 *   startTracking() calls DeviceMotionEvent.requestPermission() and getUserMedia() synchronously, before its
 *   first await. Call it directly inside the click/touchend handler, with nothing awaited before it.
 *   Call preload() earlier (page load) so the detector is already compiled when the user taps.
 *
 * ── Fallbacks ────────────────────────────────────────────────────────────────────────────────────────────────
 *   camera refused / missing (e.g. Claude's viewer)  → gyro-only: tilt drives the pose, eased back to neutral
 *   motion refused / missing                         → camera-only (still filtered and velocity-predicted)
 *   neither                                          → status.mode 'none'; onPose is called once with neutral
 *   face lost  → coasts on the gyro for coastMs, then eases to neutral; re-acquisition is blended, not snapped
 *   page hidden → everything pauses; resumes (and re-plays the video) when visible
 *   orientation change → geometry and gyro mapping are recomputed, neutral is re-learned
 */

const DEG = Math.PI / 180;
const CDN = 'https://cdn.jsdelivr.net/npm/';
/* Options (all optional) — startTracking(onPose, { ... })
 *   fovLongDeg, ipdMm, cameraOffsetMm [x, y] (device frame, portrait), screenWidthMm, screenHeightMm, defaultZmm   geometry, see above
 *   videoWidth, videoHeight, frameRate   getUserMedia ideals (480x360 @ 60; the detector only needs a 128 px crop of the face)
 *   stream                               use this MediaStream instead of opening the camera (tests)
 *   cameraLatencyMs                      assumed capture-to-callback delay until it has been measured (65)
 *   measureLatency                       adopt the delay measured by the gyro/camera correlation (true)
 *   backend 'auto' | 'litert' | 'mediapipe', litertUrl, litertWasmUrl, mediapipeUrl, mediapipeWasmUrl, modelUrl
 *   roi, roiScale                        detect on a square crop roiScale x the face box around the last face (halves the noise)
 *   minBandHz, maxBandHz, bandGain, innovGate, attack, release, measNoise (0 = learn)   filter, see Fusion
 *   predict, maxPredictMs, displayLatencyMs (rAF-to-photons, 17), slewMs, blendMs, lateUpdate
 *   useGyro, calibrate, calibrateMs, calibrateSpread, lostAfterMs, coastMs, easeMs, gyroOnlyReturnMs, maxAngleTan
 *   onStatus(status)                     called when mode / camera / motion / detector / gyro health changes
 */
const DEFAULTS = {
  // geometry
  fovLongDeg: 72, ipdMm: 63, cameraOffsetMm: null, screenWidthMm: null, screenHeightMm: null, defaultZmm: 350,
  // camera
  videoWidth: 480, videoHeight: 360, frameRate: 60, stream: null, cameraLatencyMs: 65, measureLatency: true,
  // detector
  backend: 'auto',                 // 'auto' | 'litert' | 'mediapipe'
  litertUrl: CDN + '@litertjs/core@2.6.0/+esm',
  litertWasmUrl: CDN + '@litertjs/core@2.6.0/wasm/',
  mediapipeUrl: CDN + '@mediapipe/tasks-vision@0.10.21/vision_bundle.mjs',
  mediapipeWasmUrl: CDN + '@mediapipe/tasks-vision@0.10.21/wasm',
  modelUrl: 'https://storage.googleapis.com/mediapipe-models/face_detector/blaze_face_short_range/float16/1/blaze_face_short_range.tflite',
  minScore: 0.55, roi: true, roiScale: 2.3,
  // filter / prediction
  measNoise: 0, minBandHz: 0.8, maxBandHz: 7, bandGain: 2.5, innovGate: 2, attack: 0.3, release: 0.1, zCutoffHz: 0.5, zBeta: 0.01,
  predict: true, maxPredictMs: 150, displayLatencyMs: 17, slewMs: 22, blendMs: 80, lateUpdate: true,
  // behaviour
  useGyro: true, calibrate: true, calibrateMs: 500, calibrateSpread: 0.04, lostAfterMs: 280, coastMs: 1200,
  easeMs: 450, gyroOnlyReturnMs: 2500, maxAngleTan: 1.2,
  onStatus: null,
};

/* ═════════════════════════════════ gyro history: cumulative integral of the gyro-induced (du, dv) ═══════════ */
class GyroTrack {
  constructor(n = 512) {
    this.n = n; this.t = new Float64Array(n); this.gu = new Float64Array(n); this.gv = new Float64Array(n);
    this.reset();
  }
  reset() { this.head = -1; this.count = 0; this.Gu = 0; this.Gv = 0; this.ru = 0; this.rv = 0; this.tLast = -1; this.ou = 0; this.ov = 0; }
  /* ru, rv: tan-units per second at time t (ms) */
  push(t, ru, rv) {
    if (this.tLast >= 0) {
      let dt = (t - this.tLast) / 1000;
      if (dt <= 0) { this.ru = ru; this.rv = rv; return; }
      if (dt > 0.1) dt = 0;                                   // a gap (page was hidden, events stalled): do not integrate across it
      this.Gu += 0.5 * (ru + this.ru) * dt; this.Gv += 0.5 * (rv + this.rv) * dt;
    }
    this.ru = ru; this.rv = rv; this.tLast = t;
    this.head = (this.head + 1) % this.n; if (this.count < this.n) this.count++;
    this.t[this.head] = t; this.gu[this.head] = this.Gu; this.gv[this.head] = this.Gv;
  }
  /* cumulative integral at time t → this.ou, this.ov. Future times extrapolate the last rate for at most 50 ms. */
  at(t) {
    if (this.count === 0) { this.ou = 0; this.ov = 0; return; }
    if (t >= this.tLast) {
      const e = Math.min(t - this.tLast, 50) / 1000;
      this.ou = this.Gu + this.ru * e; this.ov = this.Gv + this.rv * e; return;
    }
    let i = this.head, k = 1;
    while (k < this.count && this.t[i] > t) { i = (i - 1 + this.n) % this.n; k++; }
    if (this.t[i] > t) { this.ou = this.gu[i]; this.ov = this.gv[i]; return; }      // older than the history
    const j = (i + 1) % this.n, span = this.t[j] - this.t[i], a = span > 0 ? (t - this.t[i]) / span : 0;
    this.ou = this.gu[i] + (this.gu[j] - this.gu[i]) * a; this.ov = this.gv[i] + (this.gv[j] - this.gv[i]) * a;
  }
}

/* ═════════════════════════════════ fusion core (pure: no DOM, unit-tested in node) ══════════════════════════ */
const LAGS = 25, LAG_STEP = 10;            // candidate camera delays 0…240 ms
const alphaFor = (cut, dt) => { const r = 2 * Math.PI * cut * dt; return r / (r + 1); };
/* critically damped spring towards zero, integrated exactly: s = [x, y, vx, vy], dt in ms, tau = 1/omega in ms.
   Starts with zero velocity (no kick), no overshoot, settles in about 5 tau. */
function springToZero(s, dt, tau) {
  const w = 1 / tau, e = Math.exp(-w * dt);
  for (let i = 0; i < 2; i++) { const x = s[i], v = s[i + 2], c = v + w * x; s[i] = (x + c * dt) * e; s[i + 2] = (v - c * w * dt) * e; }
}
const smooth01 = x => x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x);

class Fusion {
  constructor(o = {}) {
    this.o = Object.assign({}, DEFAULTS, o);
    this.g = new GyroTrack();            // what the fusion uses (zero when the gyro is distrusted)
    this.gr = new GyroTrack();           // always the raw spec-mapped prediction: feeds the consistency check
    this.latency = this.o.cameraLatencyMs; this.latencySource = 'assumed';
    this.u0 = 0; this.v0 = 0; this.hasNeutral = false;
    this.gyroOk = true; this.gyroSeen = false;
    this.lag = { sdd: 0, sgg: new Float64Array(LAGS), sdg: new Float64Array(LAGS), pu: new Float64Array(LAGS), pv: new Float64Array(LAGS), has: false, corr: 0, gain: 1, energy: 0, bestMs: NaN, bad: 0, good: 0 };
    this.out = { u: 0, v: 0, z: this.o.defaultZmm, ru: 0, rv: 0, state: 'idle', tracking: false };
    this.s2 = 0.0015 * 0.0015; this.qf = this.s2; this.qn = 0;            // measurement noise variance (tan²), learned online
    this.resetFilter(); this.startCalibration();
  }
  resetFilter() {
    this.has = false; this.uh = 0; this.vh = 0; this.zh = this.out ? this.out.z : this.o.defaultZmm; this.du = 0; this.dv = 0; this.dz = 0;
    this.tRef = -1; this.aLast = -1e9; this.nl = 0; this.bw = this.o.minBandHz; this.speed = 0;
    this.of = [0, 0]; this.os = [0, 0, 0, 0]; this.rs = [0, 0, 0, 0]; this.tOff = -1;   // os, rs: [u, v, du/dt, dv/dt] springs
    this.free = false; this.uf = 0; this.vf = 0; this.tFree = -1; this.tLost = -1;
    this.cu = this.out ? this.out.u : 0; this.cv = this.out ? this.out.v : 0;
    this.lag.has = false; this.mHas = false;
  }
  startCalibration() { this.calib = !!this.o.calibrate; this.cal = []; this.calT0 = -1; }
  setLatency(ms, source) { this.latency = ms; this.latencySource = source; }

  /* angular velocity in rad/s, already expressed in the screen frame; t in ms */
  gyro(t, wx, wy, wz) {
    this.gyroSeen = true;
    const u = this.cu, v = this.cv, ru = -wy * (1 + u * u) + wx * u * v + wz * v, rv = wx * (1 + v * v) - wy * u * v - wz * u;
    this.gr.push(t, ru, rv);
    if (!this.gyroOk || !this.o.useGyro) this.g.push(t, 0, 0); else this.g.push(t, ru, rv);
  }

  /* one camera measurement. tArrive: when the frame reached us (ms). u, v: absolute eye direction tangents
     (x/z, y/z in the screen frame). z: distance in mm. */
  camera(tArrive, u, v, z) {
    const o = this.o, g = this.g;
    this._lagUpdate(tArrive, u, v);
    const tCap = tArrive - this.latency;
    const reacquire = !this.has || this.free || tCap - this.tRef > 400;
    if (reacquire) {
      this.uh = u; this.vh = v; this.du = 0; this.dv = 0; this.nl = 0; this.bw = o.minBandHz; this.speed = 0; this.d1ok = false;
      if (!this.has) { this.zh = z; this.dz = 0; }
      this.has = true;
    } else {
      const dt = Math.max(0.004, (tCap - this.tRef) / 1000);
      g.at(tCap); const gu1 = g.ou, gv1 = g.ov; g.at(this.tRef);
      // constant-velocity Kalman filter in steady-state (alpha-beta) form, on what the gyro cannot explain.
      // Its bandwidth opens with the size of the innovation relative to the measurement noise (a manoeuvre),
      // so it is quiet at rest, has no lag on steady motion at any bandwidth, and catches up fast on a jerk.
      const pu = this.uh + this.du * dt + (gu1 - g.ou), pv = this.vh + this.dv * dt + (gv1 - g.ov);
      // measurement noise, learned online from the second difference of the raw (gyro-compensated) samples:
      // quick to fall (quiet moments are pure noise), slow to rise (motion must not pass for noise)
      const d1u = u - this.pmu - (gu1 - g.ou), d1v = v - this.pmv - (gv1 - g.ov);
      if (this.d1ok && dt < 0.08) {
        const q = ((d1u - this.d1u) ** 2 + (d1v - this.d1v) ** 2) / 12;
        this.qf += 0.1 * (q - this.qf);
        if (++this.qn > 12) { this.s2 += (this.qf < this.s2 || this.qn < 75 ? 0.1 : 0.004) * (this.qf - this.s2); this.s2 = Math.max(3.6e-7, Math.min(3.6e-5, this.s2)); }
      }
      this.d1u = d1u; this.d1v = d1v; this.d1ok = true;
      const sigma = o.measNoise > 0 ? o.measNoise : 1.15 * Math.sqrt(this.s2);
      const eu = u - pu, ev = v - pv, n = Math.hypot(eu, ev) / sigma;
      this.nl += (n > this.nl ? o.attack : o.release) * (n - this.nl);
      this.bw = Math.min(o.maxBandHz, o.minBandHz + o.bandGain * Math.max(0, this.nl - o.innovGate));
      const r = Math.exp(-2 * Math.PI * this.bw * dt), al = 1 - r * r, be = (1 - r) * (1 - r);
      this.uh = pu + al * eu; this.vh = pv + al * ev; this.du += be * eu / dt; this.dv += be * ev / dt;
      this.speed = Math.hypot(this.du, this.dv);
      const az0 = alphaFor(1.0, dt); this.dz += az0 * ((z - this.zh) / dt - this.dz);
      const az = alphaFor(o.zCutoffHz + o.zBeta * Math.abs(this.dz), dt); this.zh += az * (z - this.zh);
    }
    this.pmu = u; this.pmv = v; this.tRef = tCap; this.aLast = tArrive;
    if (this.free) { this.free = false; }
    if (this.calib) this._calibrate(tCap);
    if (this.outValid) {                                                        // keep the output continuous across the correction:
      const after = this._predict(this.tPoseLast);                              // whatever step the new frame causes is paid out over
      const tu = this.out.u - after[0], tv = this.out.v - after[1];             // slewMs (ordinary frame) or ~110 ms (re-acquisition)
      if (reacquire) { this.os[0] = tu; this.os[1] = tv; this.os[2] = this.os[3] = 0; this.of[0] = this.of[1] = 0; }
      else { this.of[0] = tu - this.os[0]; this.of[1] = tv - this.os[1]; }
    }
  }

  _calibrate(t) {
    const o = this.o, c = this.cal;
    if (this.calT0 < 0) this.calT0 = t;
    c.push([t, this.uh, this.vh]);
    for (;;) {
      let a = Infinity, b = -Infinity, e = Infinity, f = -Infinity;
      for (const s of c) { if (s[1] < a) a = s[1]; if (s[1] > b) b = s[1]; if (s[2] < e) e = s[2]; if (s[2] > f) f = s[2]; }
      if (c.length > 1 && (b - a > o.calibrateSpread || f - e > o.calibrateSpread)) c.shift(); else break;
    }
    const span = t - c[0][0], timedOut = t - this.calT0 > 3000;
    if ((span >= o.calibrateMs && c.length >= 5) || timedOut) {
      let su = 0, sv = 0, n = 0;
      for (const s of c) if (!timedOut || t - s[0] <= o.calibrateMs) { su += s[1]; sv += s[2]; n++; }
      const nu = su / n, nv = sv / n;
      // the relative output must not step when the neutral changes: carry the difference in rs and let it decay
      if (this.outValid) { const cu = this.hasNeutral ? this.out.u - this.u0 : this.out.u - this.uh, cv = this.hasNeutral ? this.out.v - this.v0 : this.out.v - this.vh;
        this.rs[0] += cu - (this.out.u - nu); this.rs[1] += cv - (this.out.v - nv); }
      this.u0 = nu; this.v0 = nv; this.hasNeutral = true; this.calib = false; this.cal = [];
    }
  }

  /* camera-vs-gyro consistency: correlate frame-to-frame camera motion with the gyro-predicted motion over a bank of delays */
  _lagUpdate(a, u, v) {
    const L = this.lag, g = this.gr;
    if (!this.gyroSeen) return;
    const fresh = this.mHas && a - this.mA < 150;
    const du = u - this.mu, dv = v - this.mv;
    let e0 = 0;
    for (let j = 0; j < LAGS; j++) {
      g.at(a - j * LAG_STEP); const cu = g.ou, cv = g.ov;
      if (fresh && L.has) {
        const gu = cu - L.pu[j], gv = cv - L.pv[j];
        L.sgg[j] = L.sgg[j] * 0.985 + gu * gu + gv * gv; L.sdg[j] = L.sdg[j] * 0.985 + gu * du + gv * dv;
        if (j === 0) e0 = gu * gu + gv * gv;
      }
      L.pu[j] = cu; L.pv[j] = cv;
    }
    if (fresh && L.has) L.sdd = L.sdd * 0.985 + du * du + dv * dv;
    L.has = true; this.mHas = true; this.mA = a; this.mu = u; this.mv = v;
    if (!fresh) return;
    // evaluate
    let bj = 0, bc = -2, wc = 2, emax = 0;
    for (let j = 0; j < LAGS; j++) {
      const c = L.sdg[j] / Math.sqrt(L.sdd * L.sgg[j] + 1e-18);
      if (c > bc) { bc = c; bj = j; } if (c < wc) wc = c; if (L.sgg[j] > emax) emax = L.sgg[j];
    }
    L.energy = emax; L.corr = bc;
    if (emax < 0.004) return;                                  // not enough rotation yet to say anything (≈ a few degrees of tilting)
    if (bc > 0.6) {
      let lagMs = bj * LAG_STEP;
      if (bj > 0 && bj < LAGS - 1) {                           // parabolic refinement of the correlation peak
        const c = j => L.sdg[j] / Math.sqrt(L.sdd * L.sgg[j] + 1e-18), y0 = c(bj - 1), y1 = bc, y2 = c(bj + 1), den = y0 - 2 * y1 + y2;
        if (den < 0) lagMs += LAG_STEP * 0.5 * (y0 - y2) / den;
      }
      L.gain = L.sdg[bj] / (L.sgg[bj] + 1e-18); L.bestMs = lagMs;
      if (L.gain > 0.4 && L.gain < 2.5) {
        L.good++; L.bad = 0;
        if (this.o.measureLatency && L.good > 8 && bj < LAGS - 1) {
          const tgt = Math.max(0, Math.min(230, lagMs));
          this.latency += (this.latencySource === 'gyro-xcorr' ? 0.04 : 0.25) * (tgt - this.latency);
          if (Math.abs(tgt - this.latency) < 6) this.latencySource = 'gyro-xcorr';
        }
        if (!this.gyroOk && L.good > 30) this.gyroOk = true;
      } else if (++L.bad > 45) this.gyroOk = false;              // right direction, absurd magnitude: units or axis problem
    } else if (wc < -0.6 && bc < 0.2) { if (++L.bad > 20) this.gyroOk = false; }   // camera and gyro disagree on direction
  }

  _predict(tp) {
    const g = this.g; g.at(tp); const gu = g.ou, gv = g.ov; g.at(this.tRef);
    let u = this.uh + (gu - g.ou), v = this.vh + (gv - g.ov);
    if (this.o.predict) {
      const h = Math.max(0, Math.min(this.o.maxPredictMs, tp - this.tRef)) / 1000;
      u += this.du * h; v += this.dv * h;
    }
    return [u, v];
  }

  /* pose predicted for time tp (ms). now: current time (ms). Result in this.out. */
  pose(tp, now = tp) {
    const o = this.o, out = this.out, M = o.maxAngleTan;
    const dtOff = this.tOff < 0 ? 0 : Math.max(0, now - this.tOff); this.tOff = now;
    if (dtOff > 0) {
      const kf = Math.exp(-dtOff / o.slewMs);
      this.of[0] *= kf; this.of[1] *= kf; springToZero(this.os, dtOff, o.blendMs); springToZero(this.rs, dtOff, o.blendMs);
    }
    const seen = this.has && now - this.aLast <= o.lostAfterMs;
    let u, v, state;
    if (seen) {
      const p = this._predict(tp); u = p[0]; v = p[1];
      state = this.calib ? 'calibrating' : 'tracking';
    } else {
      if (!this.free) {                                          // entering free flight: start from where the output is
        this.free = true; this.tLost = now; this.tFree = tp;
        this.uf = this.outValid ? out.u : this.u0; this.vf = this.outValid ? out.v : this.v0;
        if (this.calib && !this.hasNeutral && this.has) { this.u0 = this.uf; this.v0 = this.vf; }   // lost before neutral was learned
        this.of[0] = this.of[1] = 0; this.os.fill(0);
        this.g.at(tp); this.fu = this.g.ou; this.fv = this.g.ov;
      }
      this.g.at(tp);
      const dt = Math.max(0, Math.min(0.1, (tp - this.tFree) / 1000)); this.tFree = tp;
      let lam;
      if (!this.has) { lam = 1000 / o.gyroOnlyReturnMs; state = this.gyroSeen ? 'gyro' : 'idle'; }
      else { const s = now - this.tLost - o.coastMs; lam = s <= 0 ? 0 : smooth01(s / 300) * 1000 / o.easeMs; state = s <= 0 ? 'coasting' : 'easing'; }
      this.uf += (this.g.ou - this.fu) - lam * (this.uf - this.u0) * dt; this.vf += (this.g.ov - this.fv) - lam * (this.vf - this.v0) * dt;
      this.fu = this.g.ou; this.fv = this.g.ov;
      u = this.uf; v = this.vf;
      if (this.has && state === 'easing' && now - this.tLost > o.coastMs + 6000) { this.has = false; }   // long gone: become plain gyro mode
    }
    const pin = this.calib && seen && !this.hasNeutral;          // first calibration: pinned to neutral while it is being learned
    u += this.of[0] + this.os[0]; v += this.of[1] + this.os[1];
    u = Math.max(-M, Math.min(M, u)); v = Math.max(-M, Math.min(M, v));
    out.u = u; out.v = v; out.z = this.zh; this.cu = u; this.cv = v;
    if (!o.calibrate) { out.ru = u; out.rv = v; }
    else if (pin) { out.ru = this.rs[0]; out.rv = this.rs[1]; }
    else { out.ru = u - this.u0 + this.rs[0]; out.rv = v - this.v0 + this.rs[1]; }
    out.state = state; out.tracking = seen; this.outValid = true; this.tPoseLast = tp;
    return out;
  }

  recenter() {
    if (!this.o.calibrate) return;
    // "here is straight on", immediately (eased over ~110 ms, never stepped), then refined over calibrateMs of stable tracking
    if (this.outValid) { this.rs[0] = this.out.ru; this.rs[1] = this.out.rv; this.rs[2] = this.rs[3] = 0; this.u0 = this.out.u; this.v0 = this.out.v; this.hasNeutral = true; }
    this.startCalibration();
  }
}

/* ═════════════════════════════════ geometry ═════════════════════════════════════════════════════════════════ */
/* eye-midpoint pixel (px, py) and inter-pupil pixel distance in an upright, un-mirrored W×H frame → eye position.
   cam = [cx, cy] camera position in the screen frame, mm. Returns [x, y, z] in mm (screen frame). */
function eyeFromPixels(px, py, ipdPx, W, H, fovLongDeg, ipdMm, cam) {
  const f = (Math.max(W, H) / 2) / Math.tan(fovLongDeg * DEG / 2);
  const Z = f * ipdMm / ipdPx;
  return [cam[0] - (px - W / 2) * Z / f, cam[1] - (py - H / 2) * Z / f, Z];
}
/* rotate a device-frame vector (x, y) into the screen frame for screen.orientation.angle = a (degrees).
   angle 90 = device turned a quarter turn counter-clockwise (top edge to the user's left): device +x points up. */
function deviceToScreen(x, y, a) {
  const c = Math.cos(a * DEG), s = Math.sin(a * DEG);
  return [x * c - y * s, x * s + y * c];
}

/* ═════════════════════════════════ BlazeFace (short range, 128×128) decoding ═══════════════════════════════ */
const BF = 128;
let ANCH = null;
function anchors() {
  if (ANCH) return ANCH;
  const a = new Float32Array(896 * 2); let k = 0;
  for (const [n, per] of [[16, 2], [8, 6]]) for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) for (let i = 0; i < per; i++) { a[k++] = (x + 0.5) / n; a[k++] = (y + 0.5) / n; }
  return (ANCH = a);
}
/* reg: Float32Array(896*16), cls: Float32Array(896) logits. Returns the chosen face or null.
   Mirrors MediaPipe's TensorsToDetections + weighted non-max suppression, keeping only what we need.
   pick: 'centre' → face nearest the middle of the crop (ROI mode), 'largest' → biggest face (full frame). */
function decodeBlazeFace(reg, cls, minScore, pick) {
  const A = anchors(), thr = Math.log(minScore / (1 - minScore)), idx = [];
  for (let i = 0; i < 896; i++) if (cls[i] > thr) idx.push(i);
  if (!idx.length) return null;
  idx.sort((p, q) => cls[q] - cls[p]);
  const box = i => { const o = i * 16, cx = reg[o] / BF + A[2 * i], cy = reg[o + 1] / BF + A[2 * i + 1], w = reg[o + 2] / BF, h = reg[o + 3] / BF; return [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2]; };
  const iou = (a, b) => { const w = Math.min(a[2], b[2]) - Math.max(a[0], b[0]), h = Math.min(a[3], b[3]) - Math.max(a[1], b[1]); if (w <= 0 || h <= 0) return 0; const i = w * h; return i / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i); };
  let rest = idx.map(i => ({ i, b: box(i), s: 1 / (1 + Math.exp(-cls[i])) })), best = null, bestKey = -Infinity;
  for (let c = 0; c < 4 && rest.length; c++) {
    const seed = rest[0], keep = [], acc = new Float64Array(16); let w = 0;
    for (const m of rest) {
      if (iou(seed.b, m.b) > 0.3) {
        const o = m.i * 16, ax = A[2 * m.i], ay = A[2 * m.i + 1];
        acc[0] += m.s * m.b[0]; acc[1] += m.s * m.b[1]; acc[2] += m.s * m.b[2]; acc[3] += m.s * m.b[3];
        for (let k = 0; k < 6; k++) { acc[4 + 2 * k] += m.s * (reg[o + 4 + 2 * k] / BF + ax); acc[5 + 2 * k] += m.s * (reg[o + 5 + 2 * k] / BF + ay); }
        w += m.s;
      } else keep.push(m);
    }
    for (let k = 0; k < 16; k++) acc[k] /= w;
    const bw = acc[2] - acc[0], bh = acc[3] - acc[1], bx = (acc[0] + acc[2]) / 2, by = (acc[1] + acc[3]) / 2;
    const key = pick === 'centre' ? -Math.hypot(bx - 0.5, by - 0.5) : bw * bh;
    if (key > bestKey) { bestKey = key; best = { score: seed.s, bx, by, bw, bh, rx: acc[4], ry: acc[5], lx: acc[6], ly: acc[7], nx: acc[8], ny: acc[9], k: Array.from(acc), n: rest.length - keep.length }; }
    rest = keep;
  }
  return best;
}

/* ═════════════════════════════════ detector back-ends ═══════════════════════════════════════════════════════ */
/* Both take the 2D context of a small square canvas holding the crop and return
   { score, bx, by, bw, bh, rx, ry, lx, ly } with coordinates normalised to the crop (0…1), or null.           */
let litertP = null, litertKey = '', mpP = null, mpKey = '';
function loadLiteRtBackend(o) {
  const key = o.litertUrl + '|' + o.litertWasmUrl + '|' + o.modelUrl;
  if (litertP && litertKey === key) return litertP;
  litertKey = key;
  litertP = (async () => {
    const L = await import(/* @vite-ignore */ o.litertUrl);
    const [, bytes] = await Promise.all([
      L.loadLiteRt(o.litertWasmUrl),
      fetch(o.modelUrl).then(r => { if (!r.ok) throw new Error('model ' + r.status); return r.arrayBuffer(); }),
    ]);
    const model = await L.loadAndCompile(new Uint8Array(bytes), { accelerator: 'wasm' });
    const input = new Float32Array(BF * BF * 3);
    const be = {
      name: 'litert-wasm', size: BF,
      async run(ctx, pick, minScore) {
        const d = ctx.getImageData(0, 0, BF, BF).data;
        for (let p = 0, q = 0; p < d.length; p += 4) { input[q++] = d[p] / 127.5 - 1; input[q++] = d[p + 1] / 127.5 - 1; input[q++] = d[p + 2] / 127.5 - 1; }
        const tin = new L.Tensor(input, [1, BF, BF, 3]);
        let res;
        try { res = await model.run(tin); } finally { tin.delete(); }
        const arr = Array.isArray(res) ? res : Object.values(res);
        let reg = null, cls = null;
        for (const t of arr) { const a = t.toTypedArray(); if (a.length === 896 * 16) reg = a; else if (a.length === 896) cls = a; t.delete(); }
        if (!reg || !cls) throw new Error('unexpected model outputs');
        return decodeBlazeFace(reg, cls, minScore, pick);
      },
    };
    // warm-up: the first inference allocates; keep it out of the first real frame
    const c = typeof OffscreenCanvas !== 'undefined' ? new OffscreenCanvas(BF, BF) : Object.assign(document.createElement('canvas'), { width: BF, height: BF });
    await be.run(c.getContext('2d', { willReadFrequently: true }), 'largest', 0.5);
    return be;
  })();
  litertP.catch(() => { litertP = null; });
  return litertP;
}
function loadMediaPipeBackend(o) {
  const key = o.mediapipeUrl + '|' + o.mediapipeWasmUrl + '|' + o.modelUrl;
  if (mpP && mpKey === key) return mpP;
  mpKey = key;
  mpP = (async () => {
    const { FaceDetector, FilesetResolver } = await import(/* @vite-ignore */ o.mediapipeUrl);
    const fs = await FilesetResolver.forVisionTasks(o.mediapipeWasmUrl);
    const mk = d => FaceDetector.createFromOptions(fs, { baseOptions: { modelAssetPath: o.modelUrl, delegate: d }, runningMode: 'VIDEO', minDetectionConfidence: 0.5 });
    const det = await mk('CPU');
    let ts = 0;
    return {
      name: 'mediapipe-cpu', size: 192,
      async run(ctx, pick, minScore) {
        const cv = ctx.canvas, S = cv.width;
        ts = Math.max(ts + 1, performance.now());
        const r = det.detectForVideo(cv, ts); let best = null, bk = -Infinity;
        for (const d of r.detections || []) {
          const k = d.keypoints, b = d.boundingBox, sc = d.categories && d.categories[0] ? d.categories[0].score : 1;
          if (!k || k.length < 2 || sc < minScore) continue;
          const bx = (b.originX + b.width / 2) / S, by = (b.originY + b.height / 2) / S, bw = b.width / S, bh = b.height / S;
          const key = pick === 'centre' ? -Math.hypot(bx - 0.5, by - 0.5) : bw * bh;
          if (key > bk) { bk = key; best = { score: sc, bx, by, bw, bh, rx: k[0].x, ry: k[0].y, lx: k[1].x, ly: k[1].y }; }
        }
        return best;
      },
    };
  })();
  mpP.catch(() => { mpP = null; });
  return mpP;
}
async function loadBackend(o) {
  if (o.backend === 'mediapipe') return loadMediaPipeBackend(o);
  if (o.backend === 'litert') return loadLiteRtBackend(o);
  /* auto: where WebGL exists (every iPhone) MediaPipe's GPU path is smaller and already proven on the user's phone; LiteRT (wasm) otherwise */
  let gl = false; try { const c = document.createElement('canvas'); gl = !!(c.getContext('webgl2') || c.getContext('webgl')); } catch (_) {}
  if (gl) { try { return await loadMediaPipeBackend(o); } catch (e) { S.lastError = 'mediapipe: ' + (e && e.message || e); return loadLiteRtBackend(o); } }
  try { return await loadLiteRtBackend(o); }
  catch (e) { S.lastError = 'litert: ' + (e && e.message || e); return loadMediaPipeBackend(o); }
}

/* ═════════════════════════════════ runtime ══════════════════════════════════════════════════════════════════ */
const S = {                                  // module state (one tracker per page)
  run: 0, on: false, o: null, cb: null, fusion: null, be: null, video: null, stream: null, ownStream: false,
  crop: null, cctx: null, roi: null, busy: false, raf: 0, vfc: 0, lastRaf: -1, rafSinceCam: true, pollT: 0, lastVfc: 0,
  geom: null, motion: 'unknown', camera: 'unknown', mode: 'none', lastError: '', paused: false,
  detMs: [], detAvg: 0, camDt: 0, camLast: 0, gyroDt: 0, gyroLast: 0, frames: 0, misses: 0, metaLat: NaN, listeners: [],
  lastIpdPx: 0, lastVW: 0, lastVH: 0, statusSent: '',
};
const nowMs = () => performance.now();

function computeGeometry(o) {
  const ua = typeof navigator !== 'undefined' ? navigator.userAgent || '' : '';
  const dpr = typeof devicePixelRatio !== 'undefined' ? devicePixelRatio : 1;
  const iPhone = /iPhone|iPod/.test(ua);
  const mmPerPx = iPhone ? (dpr >= 3 ? 25.4 / (460 / 3) : 25.4 / (326 / 2)) : /Android/.test(ua) ? 25.4 / 160 : 25.4 / 96;
  let angle = 0;
  try { angle = (screen.orientation && typeof screen.orientation.angle === 'number') ? screen.orientation.angle : (typeof window.orientation === 'number' ? window.orientation : 0); } catch (_) {}
  angle = ((Math.round(angle / 90) * 90) % 360 + 360) % 360;
  // natural (portrait) size of the physical screen in mm
  let sw = Math.min(screen.width, screen.height), sh = Math.max(screen.width, screen.height);
  if (!iPhone && !/Android|iPad/.test(ua)) { sw = screen.width; sh = screen.height; }
  const Wn = o.screenWidthMm || sw * mmPerPx, Hn = o.screenHeightMm || sh * mmPerPx;
  const camDev = o.cameraOffsetMm || [0, Hn / 2 - 5];                            // device frame, portrait-natural
  const cam = deviceToScreen(camDev[0], camDev[1], angle);
  const swap = angle === 90 || angle === 270;
  return { angle, cam, widthMm: swap ? Hn : Wn, heightMm: swap ? Wn : Hn, mmPerPx };
}

function onMotion(e) {
  const r = e.rotationRate; if (!r || r.alpha == null || !S.fusion || S.paused) return;
  let t = e.timeStamp; const n = nowMs();
  if (!(t > 0) || Math.abs(t - n) > 250) t = n;                                 // some engines use a different epoch for Event.timeStamp
  if (S.gyroLast) S.gyroDt += 0.05 * (Math.min(100, t - S.gyroLast) - S.gyroDt); S.gyroLast = t;
  // spec: alpha = rate about device X, beta = about Y, gamma = about Z, deg/s, right-handed
  const w = deviceToScreen(r.alpha * DEG, r.beta * DEG, S.geom.angle);
  S.fusion.gyro(t, w[0], w[1], (r.gamma || 0) * DEG);
  if (S.motion !== 'granted') { S.motion = 'granted'; refreshMode(); }
}
function listen(target, type, fn, opt) { target.addEventListener(type, fn, opt); S.listeners.push([target, type, fn, opt]); }

function refreshMode() {
  const cam = S.camera === 'ok', gy = S.motion === 'granted' && S.fusion && S.fusion.gyroOk && S.o.useGyro;
  S.mode = cam && gy ? 'camera+gyro' : cam ? 'camera' : gy ? 'gyro' : 'none';
  const camDead = S.camera === 'denied' || S.camera === 'unavailable' || S.camera === 'error' || S.camera === 'ended';
  if (camDead && (S.motion === 'denied' || S.motion === 'unavailable') && S.on && !S.dead) {
    S.dead = true; if (S.raf) cancelAnimationFrame(S.raf); S.raf = 0;          // nothing to track with: say "neutral" once and go quiet
    if (S.fusion) { S.fusion.resetFilter(); emit(nowMs()); }
  }
  const st = getStatus(), key = st.mode + st.camera + st.motion + st.detector + st.gyro.ok;
  if (key !== S.statusSent) { S.statusSent = key; if (S.o && S.o.onStatus) try { S.o.onStatus(st); } catch (_) {} }
}

function emit(ts) {
  const f = S.fusion, o = S.o, g = S.geom; if (!f || !S.cb) return;
  const p = f.pose(ts + o.displayLatencyMs, nowMs());
  const z = p.z, x = p.ru * z, y = p.rv * z, w = g.widthMm;
  S.cb({ x, y, z, t: ts + o.displayLatencyMs, xn: x / w, yn: y / w, zn: z / w, ax: p.u * z, ay: p.v * z, tracking: p.tracking, state: p.state });
}
function rafLoop(ts) {
  if (!S.on || S.paused) { S.raf = 0; return; }
  S.raf = requestAnimationFrame(rafLoop);
  S.lastRaf = ts; S.rafSinceCam = true;
  if (S.fusion && S.fusion.gyroOk !== S.gyroOkSeen) { S.gyroOkSeen = S.fusion.gyroOk; refreshMode(); }
  emit(ts);
  // frame pump fallback when requestVideoFrameCallback is missing or silent
  if (S.video && S.be && !S.busy && ts - S.pollT >= 30 && S.video.readyState >= 2 && ts - S.lastVfc > 700 && S.video.currentTime !== S.pollCt) { S.pollT = ts; S.pollCt = S.video.currentTime; processFrame(ts, null); }
}

function armVfc() {
  const v = S.video; if (!v || !S.on) return;
  if (v.requestVideoFrameCallback && !S.vfc) { const run = S.run; S.vfc = v.requestVideoFrameCallback((now, meta) => { if (run !== S.run) return; S.lastVfc = now; S.vfcOk = true; S.vfc = 0; processFrame(now, meta); }); }
}

/* square crop of the video around (cx, cy) with side s (video px) drawn into the detector canvas; out-of-frame parts are black */
function drawCrop(v, cx, cy, s) {
  const c = S.cctx, N = S.crop.width, x0 = cx - s / 2, y0 = cy - s / 2, W = v.videoWidth, H = v.videoHeight;
  const ax = Math.max(0, x0), ay = Math.max(0, y0), bx = Math.min(W, x0 + s), by = Math.min(H, y0 + s), k = N / s;
  if (ax > x0 || ay > y0 || bx < x0 + s || by < y0 + s) { c.fillStyle = '#000'; c.fillRect(0, 0, N, N); }
  if (bx > ax && by > ay) c.drawImage(v, ax, ay, bx - ax, by - ay, (ax - x0) * k, (ay - y0) * k, (bx - ax) * k, (by - ay) * k);
  return [x0, y0];
}

async function processFrame(now, meta) {
  const v = S.video, o = S.o, run = S.run;
  if (!v || !S.be || S.busy || S.paused) { if (!S.busy) armVfc(); return; }
  const W = v.videoWidth, H = v.videoHeight;
  if (!W || !H) { armVfc(); return; }
  S.busy = true; S.rafSinceCam = false;
  const t0 = nowMs();
  let det = null, s = 0, org = null;
  try {
    if (W !== S.lastVW || H !== S.lastVH) { S.roi = null; S.lastVW = W; S.lastVH = H; }
    if (S.roi && o.roi) {
      const r = S.roi, dtf = Math.min(0.1, (now - r.t) / 1000);
      s = r.s; org = drawCrop(v, Math.round(r.cx + r.vx * dtf), Math.round(r.cy + r.vy * dtf), s);
      det = await S.be.run(S.cctx, 'centre', o.minScore);
      if (run !== S.run) return;
      if (!det) S.roi = null;
    }
    if (!det) {                                                                // (re)acquire on the whole frame
      s = Math.max(W, H); org = drawCrop(v, W / 2, H / 2, s);
      det = await S.be.run(S.cctx, 'largest', o.minScore);
      if (run !== S.run) return;
    }
  } catch (e) { S.lastError = String(e && e.message || e); det = null; }
  const t1 = nowMs(), ms = t1 - t0;
  S.detMs.push(ms); if (S.detMs.length > 240) S.detMs.shift(); S.detAvg += 0.05 * (ms - S.detAvg);
  if (S.camera !== 'ok') { S.camera = 'ok'; refreshMode(); }
  if (S.camLast) S.camDt += 0.1 * (Math.min(200, now - S.camLast) - S.camDt); S.camLast = now; S.frames++;
  if (meta && typeof meta.captureTime === 'number' && meta.captureTime > 0) {
    const l = now - meta.captureTime;
    if (l > 0 && l < 400) { S.metaLat = isNaN(S.metaLat) ? l : S.metaLat + 0.1 * (l - S.metaLat); if (S.fusion.latencySource !== 'gyro-xcorr') S.fusion.setLatency(S.metaLat, 'captureTime'); }
  }
  if (det) {
    if (S.detLog) S.detLog.push([now, org[0], org[1], s, det]);
    const ex1 = org[0] + det.rx * s, ey1 = org[1] + det.ry * s, ex2 = org[0] + det.lx * s, ey2 = org[1] + det.ly * s;
    const ipd = Math.hypot(ex2 - ex1, ey2 - ey1), mx = (ex1 + ex2) / 2, my = (ey1 + ey2) / 2;
    if (ipd > 2) {
      const E = eyeFromPixels(mx, my, ipd, W, H, o.fovLongDeg, o.ipdMm, S.geom.cam);
      S.lastIpdPx = ipd;
      S.fusion.camera(now, E[0] / E[2], E[1] / E[2], E[2]);
      // next region of interest: a square roiScale × the face box, centred on the box, moved with the face
      const bcx = org[0] + det.bx * s, bcy = org[1] + det.by * s, bw = Math.max(det.bw, det.bh) * s, r = S.roi;
      let ns = Math.max(48, Math.min(Math.max(W, H), o.roiScale * bw));
      if (r && Math.abs(ns / r.s - 1) < 0.12) ns = r.s; else ns = Math.round(ns);       // hold the scale steady: fewer resampling changes
      const dtr = r ? Math.max(0.005, (now - r.t) / 1000) : 0;
      S.roi = { cx: bcx, cy: bcy, s: ns, t: now, vx: r && dtr < 0.12 ? (bcx - r.cx) / dtr : 0, vy: r && dtr < 0.12 ? (bcy - r.cy) / dtr : 0 };
      if (det.score < o.minScore + 0.1) S.roi = null;
      // if this frame's rAF callbacks have already run (engine-dependent order), push the fresher pose out before paint
      if (S.rafSinceCam) S.lateCount++;
      if (o.lateUpdate && S.lastRaf >= 0 && nowMs() - S.lastRaf < 12) emit(S.lastRaf);
    }
  } else S.misses++;
  S.busy = false;
  armVfc();
}

function attachVideo(stream) {
  const v = document.createElement('video');
  v.setAttribute('playsinline', ''); v.setAttribute('muted', ''); v.playsInline = true; v.muted = true; v.autoplay = true;
  // must stay "visible" for iOS to keep decoding frames: 2 px, almost transparent, inside the viewport
  v.style.cssText = 'position:fixed;left:0;top:0;width:2px;height:2px;opacity:.01;pointer-events:none';
  v.srcObject = stream; document.body.appendChild(v);
  return v;
}

/** Load and compile the detector ahead of the tap. Safe to call any time; resolves to the back-end name. */
export function preload(opts = {}) {
  const o = Object.assign({}, DEFAULTS, opts);
  return loadBackend(o).then(b => b.name);
}

/** Start tracking. Call directly from a user gesture. Resolves to getStatus() once the camera path is up or has failed. */
export function startTracking(onPose, opts = {}) {
  if (S.on) stopTracking();
  const o = S.o = Object.assign({}, DEFAULTS, opts), run = ++S.run;
  S.on = true; S.cb = onPose; S.paused = typeof document !== 'undefined' && document.hidden; S.lastError = ''; S.statusSent = '';
  S.geom = computeGeometry(o);
  S.fusion = new Fusion(o);
  S.camera = 'pending'; S.motion = 'pending'; S.mode = 'none'; S.roi = null; S.busy = false; S.vfcOk = false; S.lastVfc = nowMs();
  S.dead = false; S.lateCount = 0; S.gyroOkSeen = true; S.vfc = 0; S.pollCt = -1; S.detMs = []; S.detAvg = 0; S.camDt = 0; S.camLast = 0; S.gyroDt = 0; S.gyroLast = 0; S.frames = 0; S.misses = 0; S.metaLat = NaN;

  /* 1 ── both permission requests, synchronously inside the gesture ─────────────────────────────────────── */
  let motionP, camP;
  try {
    const DM = typeof DeviceMotionEvent !== 'undefined' ? DeviceMotionEvent : null;
    if (!DM || !o.useGyro) motionP = Promise.resolve('unavailable');
    else if (typeof DM.requestPermission === 'function') motionP = DM.requestPermission().then(r => r, () => 'denied');
    else motionP = Promise.resolve('granted');
  } catch (_) { motionP = Promise.resolve('denied'); }
  try {
    if (o.stream) camP = Promise.resolve(o.stream);
    else if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) camP = Promise.reject(Object.assign(new Error('no camera API'), { name: 'NotFoundError' }));
    else camP = navigator.mediaDevices.getUserMedia({ audio: false, video: { facingMode: 'user', width: { ideal: o.videoWidth }, height: { ideal: o.videoHeight }, frameRate: { ideal: o.frameRate } } });
  } catch (e) { camP = Promise.reject(e); }
  const beP = loadBackend(o);                 // starts (or reuses) the download while the permission sheets are up
  beP.catch(() => {});

  /* 2 ── motion ─────────────────────────────────────────────────────────────────────────────────────────── */
  motionP.then(r => {
    if (run !== S.run) return;
    if (r === 'granted') {
      S.motion = 'waiting';                   // becomes 'granted' on the first event that carries a rotation rate
      listen(window, 'devicemotion', onMotion);
      setTimeout(() => { if (run === S.run && S.motion === 'waiting') { S.motion = 'unavailable'; refreshMode(); } }, 1000);
    } else { S.motion = r === 'denied' ? 'denied' : 'unavailable'; refreshMode(); }
  });

  /* 3 ── lifecycle ──────────────────────────────────────────────────────────────────────────────────────── */
  listen(document, 'visibilitychange', () => {
    if (document.hidden) { S.paused = true; if (S.raf) cancelAnimationFrame(S.raf); S.raf = 0; }
    else if (!S.dead) {
      S.paused = false; S.fusion.resetFilter(); S.fusion.g.reset(); S.fusion.gr.reset(); S.roi = null; S.busy = false; S.lastVfc = nowMs();
      if (S.video) { const p = S.video.play(); if (p && p.catch) p.catch(() => {}); armVfc(); }
      if (!S.raf) S.raf = requestAnimationFrame(rafLoop);
    }
  });
  const reorient = () => {
    const g = computeGeometry(o);
    if (g.angle !== S.geom.angle) { S.geom = g; S.roi = null; S.fusion.resetFilter(); S.fusion.g.reset(); S.fusion.gr.reset(); S.fusion.hasNeutral = false; S.fusion.u0 = S.fusion.v0 = 0; S.fusion.startCalibration(); }
    else S.geom = g;
  };
  listen(window, 'orientationchange', reorient); listen(window, 'resize', reorient);
  try { if (screen.orientation && screen.orientation.addEventListener) listen(screen.orientation, 'change', reorient); } catch (_) {}
  if (!S.paused) S.raf = requestAnimationFrame(rafLoop);
  refreshMode();

  /* 4 ── camera + detector ──────────────────────────────────────────────────────────────────────────────── */
  return (async () => {
    let stream = null;
    try { stream = await camP; }
    catch (e) {
      if (run !== S.run) return getStatus();
      S.camera = e && (e.name === 'NotAllowedError' || e.name === 'SecurityError') ? 'denied' : 'unavailable';
      S.lastError = (e && e.name || 'Error') + ': ' + (e && e.message || '');
      refreshMode();
    }
    if (run !== S.run) { if (stream && !o.stream) stream.getTracks().forEach(t => t.stop()); return getStatus(); }
    if (stream) {
      S.stream = stream; S.ownStream = !o.stream;
      try {
        S.video = attachVideo(stream);
        const tr = stream.getVideoTracks()[0];
        if (tr) listen(tr, 'ended', () => { if (run === S.run) { S.camera = 'ended'; refreshMode(); } });
        const p = S.video.play(); if (p && p.catch) await p.catch(() => {});
        S.be = await beP;
        if (run !== S.run) return getStatus();
        const N = S.be.size;
        S.crop = document.createElement('canvas'); S.crop.width = S.crop.height = N;
        S.cctx = S.crop.getContext('2d', { willReadFrequently: true, alpha: false });
        S.cctx.imageSmoothingEnabled = true; try { S.cctx.imageSmoothingQuality = 'medium'; } catch (_) {}
        S.camera = 'starting'; S.lastVfc = nowMs();
        armVfc();
        refreshMode();
      } catch (e) {
        S.camera = 'error'; S.lastError = 'detector: ' + (e && e.message || e);
        if (S.ownStream) stream.getTracks().forEach(t => t.stop());
        if (S.video) { S.video.srcObject = null; S.video.remove(); S.video = null; } S.stream = null;
      }
    }
    await motionP; await new Promise(r => setTimeout(r, 0));
    if (S.camera !== 'starting' && S.camera !== 'ok') for (let i = 0; i < 30 && run === S.run && S.motion === 'waiting'; i++) await new Promise(r => setTimeout(r, 50));
    if (run !== S.run) return getStatus();
    refreshMode();
    return getStatus();
  })();
}

/** Stop everything and release the camera. */
export function stopTracking() {
  S.run++; S.on = false;
  if (S.raf) cancelAnimationFrame(S.raf); S.raf = 0;
  for (const [t, ty, fn, opt] of S.listeners) try { t.removeEventListener(ty, fn, opt); } catch (_) {}
  S.listeners = [];
  if (S.video) { try { if (S.vfc && S.video.cancelVideoFrameCallback) S.video.cancelVideoFrameCallback(S.vfc); } catch (_) {} S.video.srcObject = null; S.video.remove(); S.video = null; }
  if (S.stream && S.ownStream) S.stream.getTracks().forEach(t => t.stop());
  S.stream = null; S.be = null; S.cb = null; S.busy = false; S.mode = 'none'; S.camera = 'stopped'; S.motion = 'stopped';
}

/** Take the current head position as "straight on" (re-learned over the next calibrateMs of stable tracking). */
export function recenter() { if (S.fusion) S.fusion.recenter(); }

/** One-time field-of-view check: call while the eyes are a ruler-measured distance (mm) from the screen. Returns the new fovLongDeg. */
export function setFovFromKnownDistance(mm) {
  if (!S.o || !S.lastIpdPx || !S.lastVW) return NaN;
  const f = mm * S.lastIpdPx / S.o.ipdMm;                                       // Z = f · ipd / ipdPx
  const fov = 2 * Math.atan(Math.max(S.lastVW, S.lastVH) / 2 / f) / DEG;
  S.o.fovLongDeg = fov; if (S.fusion) S.fusion.zh = mm;
  return fov;
}

/** Live diagnostics: mode, detector, timings, measured latency, gyro consistency. */
export function getStatus() {
  const f = S.fusion, d = S.detMs.slice().sort((a, b) => a - b), q = p => d.length ? d[Math.min(d.length - 1, Math.floor(p * d.length))] : NaN;
  const set = (() => { try { return S.stream ? S.stream.getVideoTracks()[0].getSettings() : null; } catch (_) { return null; } })();
  return {
    mode: S.mode, camera: S.camera, motion: S.motion, detector: S.be ? S.be.name : null, error: S.lastError,
    state: f ? f.out.state : 'idle', calibrating: !!(f && f.calib), hasNeutral: !!(f && f.hasNeutral),
    video: { width: S.lastVW, height: S.lastVH, fps: S.camDt ? 1000 / S.camDt : 0, requestedFps: set && set.frameRate || null },
    detectMs: { mean: d.length ? d.reduce((a, b) => a + b, 0) / d.length : NaN, p50: q(0.5), p95: q(0.95), max: d.length ? d[d.length - 1] : NaN },
    frames: S.frames, misses: S.misses, rafDuringDetect: S.lateCount, usingVideoFrameCallback: !!S.vfcOk,
    latency: { cameraMs: f ? f.latency : NaN, source: f ? f.latencySource : 'none', captureTimeMs: S.metaLat, displayMs: S.o ? S.o.displayLatencyMs : NaN },
    gyro: { ok: !!(f && f.gyroOk), hz: S.gyroDt ? 1000 / S.gyroDt : 0, corr: f ? f.lag.corr : 0, gain: f ? f.lag.gain : NaN, lagMs: f ? f.lag.bestMs : NaN, energy: f ? f.lag.energy : 0 },
    geometry: S.geom ? { angle: S.geom.angle, cameraMm: S.geom.cam, screenWidthMm: S.geom.widthMm, screenHeightMm: S.geom.heightMm, fovLongDeg: S.o.fovLongDeg, ipdMm: S.o.ipdMm, ipdPx: S.lastIpdPx } : null,
  };
}

/* internals, exported for the test harness and the node simulation only */
export const _test = { Fusion, GyroTrack, eyeFromPixels, deviceToScreen, decodeBlazeFace, anchors, DEFAULTS, state: S };
