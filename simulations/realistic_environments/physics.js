/* Sensor physics and ray tracing. No rendering code, so it also runs in Node (see validate.js).
 * Units: metres, seconds, dB unless noted. y is up. Every reading starts from a ray traced
 * against the same geometry that is drawn; the estimator never sees the true position. */
(function (root) {
  'use strict';
  const C_EM = 299792458, F_RADAR = 79e9, LAMBDA = C_EM / F_RADAR;
  const DEG = Math.PI / 180, log10 = Math.log10;

  function makeRng(seed) {
    let a = seed >>> 0, spare = null;
    const u = () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = Math.imul(a ^ (a >>> 15), 1 | a);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    u.range = (lo, hi) => lo + (hi - lo) * u();
    u.pick = arr => arr[Math.floor(u() * arr.length)];
    u.normal = () => {
      if (spare !== null) { const s = spare; spare = null; return s; }
      const r = Math.sqrt(-2 * Math.log(1 - u())), th = 2 * Math.PI * u();
      spare = r * Math.sin(th);
      return r * Math.cos(th);
    };
    return u;
  }

  /* ac: acoustic pressure reflection. rs / rd: radar specular / diffuse backscatter (dB).
   * tex: visual texture for stereo matching. ir: near-infrared reflectivity for LiDAR.
   * These are representative engineering values, not measurements. */
  const MATERIALS = {
    soil:     { ac: 0.55, rs: -4,  rd: -13, tex: 0.9,  ir: 0.30 },
    grass:    { ac: 0.35, rs: -10, rd: -13, tex: 0.9,  ir: 0.50 },
    asphalt:  { ac: 0.90, rs: 2,   rd: -20, tex: 0.6,  ir: 0.15 },
    paving:   { ac: 0.93, rs: 4,   rd: -18, tex: 0.6,  ir: 0.35 },
    water:    { ac: 0.99, rs: 14,  rd: -45, tex: 0.05, ir: 0.02 },
    bark:     { ac: 0.75, rs: -2,  rd: -10, tex: 1.0,  ir: 0.35 },
    leaf:     { ac: 0.30, rs: -20, rd: -12, tex: 1.0,  ir: 0.50 },
    rock:     { ac: 0.92, rs: 2,   rd: -10, tex: 0.9,  ir: 0.35 },
    concrete: { ac: 0.94, rs: 6,   rd: -16, tex: 0.5,  ir: 0.40 },
    brick:    { ac: 0.92, rs: 3,   rd: -13, tex: 0.9,  ir: 0.35 },
    metal:    { ac: 0.98, rs: 18,  rd: -14, tex: 0.4,  ir: 0.50 },
    glass:    { ac: 0.96, rs: 6,   rd: -38, tex: 0.03, ir: 0.08 },
    drywall:  { ac: 0.85, rs: 0,   rd: -20, tex: 0.12, ir: 0.80 },
    wood:     { ac: 0.85, rs: 0,   rd: -14, tex: 0.7,  ir: 0.45 },
    carpet:   { ac: 0.25, rs: -8,  rd: -18, tex: 0.6,  ir: 0.30 },
    fabric:   { ac: 0.22, rs: -10, rd: -16, tex: 0.6,  ir: 0.40 },
    cardboard:{ ac: 0.80, rs: -3,  rd: -14, tex: 0.7,  ir: 0.55 },
    person:   { ac: 0.35, rs: 0,   rd: -8,  tex: 0.8,  ir: 0.40 },
    ceiling:  { ac: 0.40, rs: -8,  rd: -20, tex: 0.3,  ir: 0.80 }
  };

  const speedOfSound = tC => 331.3 * Math.sqrt(1 + tC / 273.15);

  /* Full ISO 9613-1 pure-tone absorption, dB/m, at 1 atm. */
  function isoAbsorption(f, tC, rh) {
    const T = tC + 273.15, T0 = 293.15, T01 = 273.16;
    const h = rh * Math.pow(10, -6.8346 * Math.pow(T01 / T, 1.261) + 4.6151);
    const frO = 24 + 4.04e4 * h * (0.02 + h) / (0.391 + h);
    const frN = Math.pow(T / T0, -0.5) * (9 + 280 * h * Math.exp(-4.170 * (Math.pow(T / T0, -1 / 3) - 1)));
    return 8.686 * f * f * (1.84e-11 * Math.sqrt(T / T0) + Math.pow(T / T0, -2.5) *
      (0.01275 * Math.exp(-2239.1 / T) / (frO + f * f / frO) + 0.1068 * Math.exp(-3352 / T) / (frN + f * f / frN)));
  }

  /* 79 GHz one-way loss, dB/m: rain from an ITU-R P.838 style fit, fog from liquid water content. */
  function radarAirLoss(rainMmH, visM) {
    const rain = rainMmH > 0 ? 1.17 * Math.pow(rainMmH, 0.71) : 0;
    const lwc = visM < 2000 ? Math.pow(0.024 / (visM / 1000), 1.54) : 0;
    return (rain + 4.5 * lwc) / 1000;
  }
  /* Optical extinction, 1/m: Koschmieder visibility plus rain. */
  const opticalExtinction = (rainMmH, visM) =>
    3.912 / visM + (rainMmH > 0 ? 1.076 * Math.pow(rainMmH, 0.67) / 4343 : 0);
  /* Early ITU-R foliage model, one-way dB through d metres of leaves. */
  const radarFoliageLoss = d => d > 0 ? 0.2 * Math.pow(F_RADAR / 1e6, 0.3) * Math.pow(d, 0.6) : 0;

  /* ---------- Ray tracing ---------- */
  function rayBox(o, d, b) {
    const c = b.c, s = b.s, px = o[0] - b.x, pz = o[2] - b.z;
    const lo = [px * c - pz * s, o[1] - b.y, px * s + pz * c];
    const ld = [d[0] * c - d[2] * s, d[1], d[0] * s + d[2] * c];
    const h = [b.sx / 2, b.sy / 2, b.sz / 2];
    let t0 = -Infinity, t1 = Infinity, ax = 0;
    for (let i = 0; i < 3; i++) {
      if (Math.abs(ld[i]) < 1e-9) { if (Math.abs(lo[i]) > h[i]) return null; continue; }
      let a = (-h[i] - lo[i]) / ld[i], e = (h[i] - lo[i]) / ld[i];
      if (a > e) { const q = a; a = e; e = q; }
      if (a > t0) { t0 = a; ax = i; }
      if (e < t1) t1 = e;
      if (t0 > t1) return null;
    }
    if (t0 < 1e-4) return null;
    const sg = ld[ax] > 0 ? -1 : 1;
    const n = ax === 1 ? [0, sg, 0] : ax === 0 ? [sg * c, 0, -sg * s] : [sg * s, 0, sg * c];
    return { t: t0, n };
  }
  function rayCyl(o, d, b) {
    const px = o[0] - b.x, pz = o[2] - b.z, A = d[0] * d[0] + d[2] * d[2];
    let best = null;
    if (A > 1e-9) {
      const B = px * d[0] + pz * d[2], D = B * B - A * (px * px + pz * pz - b.r * b.r);
      if (D >= 0) {
        const t = (-B - Math.sqrt(D)) / A, y = o[1] + d[1] * t;
        if (t > 1e-4 && y >= b.y0 && y <= b.y0 + b.h)
          best = { t, n: [(px + d[0] * t) / b.r, 0, (pz + d[2] * t) / b.r] };
      }
    }
    if (d[1] < -1e-6) {
      const t = (b.y0 + b.h - o[1]) / d[1], x = px + d[0] * t, z = pz + d[2] * t;
      if (t > 1e-4 && x * x + z * z <= b.r * b.r && (!best || t < best.t)) best = { t, n: [0, 1, 0] };
    }
    return best;
  }
  function rayEll(o, d, b) {
    const p = [(o[0] - b.x) / b.rx, (o[1] - b.y) / b.ry, (o[2] - b.z) / b.rz];
    const q = [d[0] / b.rx, d[1] / b.ry, d[2] / b.rz];
    const A = q[0] * q[0] + q[1] * q[1] + q[2] * q[2], B = p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
    const D = B * B - A * (p[0] * p[0] + p[1] * p[1] + p[2] * p[2] - 1);
    if (D <= 0) return null;
    const s = Math.sqrt(D), t0 = (-B - s) / A, t1 = (-B + s) / A;
    if (t1 < 1e-4) return null;
    let n = [(p[0] + q[0] * t0) / b.rx, (p[1] + q[1] * t0) / b.ry, (p[2] + q[2] * t0) / b.rz];
    const l = Math.hypot(n[0], n[1], n[2]) || 1;
    return { t: t0, t1, n: [n[0] / l, n[1] / l, n[2] / l] };
  }
  const hitShape = (o, d, b) => b.k === 'box' ? rayBox(o, d, b) : b.k === 'cyl' ? rayCyl(o, d, b) : rayEll(o, d, b);

  function halfExtent(b) {
    if (b.k === 'cyl') return [b.r, b.r];
    if (b.k === 'ell') return [b.rx, b.rz];
    const c = Math.abs(b.c), s = Math.abs(b.s);
    return [(b.sx * c + b.sz * s) / 2, (b.sx * s + b.sz * c) / 2];
  }

  class World {
    constructor(scene, cell = 3) {
      this.scene = scene; this.cell = cell; this.stamp = 0;
      this.half = scene.half + 6; this.n = Math.ceil(2 * this.half / cell);
      this.grid = new Array(this.n * this.n);
      for (const b of scene.objs) {
        b._s = 0;
        const [ex, ez] = halfExtent(b), q = v => Math.max(0, Math.min(this.n - 1, Math.floor((v + this.half) / cell)));
        for (let i = q(b.x - ex); i <= q(b.x + ex); i++)
          for (let j = q(b.z - ez); j <= q(b.z + ez); j++)
            (this.grid[i * this.n + j] || (this.grid[i * this.n + j] = [])).push(b);
      }
    }
    groundHit(o, d, maxR) {
      const g = this.scene.ground;
      if (this.scene.flat) {
        if (d[1] >= -1e-6) return null;
        const t = -o[1] / d[1];
        return t < maxR ? { t, n: [0, 1, 0] } : null;
      }
      let t = 0.05, prev = 0;
      while (t < maxR) {
        const gap = o[1] + d[1] * t - g(o[0] + d[0] * t, o[2] + d[2] * t);
        if (gap < 0) {
          let a = prev, b = t;
          for (let i = 0; i < 14; i++) {
            const m = (a + b) / 2;
            if (o[1] + d[1] * m - g(o[0] + d[0] * m, o[2] + d[2] * m) < 0) b = m; else a = m;
          }
          const x = o[0] + d[0] * b, z = o[2] + d[2] * b, e = 0.1;
          const n = [g(x - e, z) - g(x + e, z), 2 * e, g(x, z - e) - g(x, z + e)], l = Math.hypot(...n);
          return { t: b, n: n.map(v => v / l) };
        }
        if (d[1] > 0 && gap > 12) return null;
        prev = t; t += Math.max(0.12, gap * 0.6);
      }
      return null;
    }
    /* Nearest opaque hit, nearest glass hit in front of it, and leaf volumes crossed. */
    trace(o, d, maxR) {
      const st = ++this.stamp;
      let best = null, glass = null;
      const leaves = [];
      const g = this.groundHit(o, d, maxR);
      if (g) best = { t: g.t, n: g.n, mat: this.scene.groundMat(o[0] + d[0] * g.t, o[2] + d[2] * g.t), obj: null };
      const test = b => {
        const h = hitShape(o, d, b);
        if (!h || h.t > maxR) return;
        if (b.leaf) { leaves.push([Math.max(0, h.t), h.t1, b]); return; }
        if (h.t < 1e-4) return;
        if (b.mat === 'glass') { if (!glass || h.t < glass.t) glass = { t: h.t, n: h.n, mat: 'glass', obj: b }; }
        else if (!best || h.t < best.t) best = { t: h.t, n: h.n, mat: b.mat, obj: b };
      };
      for (const m of this.scene.movers) for (const b of m.shapes) test(b);
      const cs = this.cell, H = this.half, n = this.n;
      let i = Math.floor((o[0] + H) / cs), j = Math.floor((o[2] + H) / cs);
      const si = d[0] > 0 ? 1 : -1, sj = d[2] > 0 ? 1 : -1;
      const di = Math.abs(d[0]) < 1e-9 ? Infinity : cs / Math.abs(d[0]), dj = Math.abs(d[2]) < 1e-9 ? Infinity : cs / Math.abs(d[2]);
      let ti = di === Infinity ? Infinity : ((i + (si > 0 ? 1 : 0)) * cs - H - o[0]) / d[0];
      let tj = dj === Infinity ? Infinity : ((j + (sj > 0 ? 1 : 0)) * cs - H - o[2]) / d[2];
      let enter = 0;
      while (i >= 0 && j >= 0 && i < n && j < n && enter < maxR && !(best && best.t < enter)) {
        const cellObjs = this.grid[i * n + j];
        if (cellObjs) for (const b of cellObjs) if (b._s !== st) { b._s = st; test(b); }
        if (ti < tj) { enter = ti; ti += di; i += si; } else { enter = tj; tj += dj; j += sj; }
      }
      if (glass && best && glass.t > best.t) glass = null;
      return { solid: best, glass, leaves };
    }
  }

  const leafPath = (leaves, t) => {
    let s = 0;
    for (const l of leaves) s += Math.max(0, Math.min(l[1], t) - l[0]);
    return s;
  };
  /* Leaf gap probability: exp(-G * leaf area density * path), G = 0.5. */
  function leafEvent(leaves, rng) {
    let best = null;
    for (const l of leaves) {
      const depth = -Math.log(1 - rng()) / (0.5 * (l[2].lad || 0.6)), t = l[0] + depth;
      if (t < l[1] && (!best || t < best.t)) best = { t, n: null, mat: 'leaf', obj: l[2] };
    }
    return best;
  }
  const cosInc = (d, h) => h.n ? Math.min(1, Math.abs(d[0] * h.n[0] + d[1] * h.n[1] + d[2] * h.n[2])) : 0.6;
  const tan2 = c => (1 - c * c) / Math.max(1e-6, c * c);

  const SENSORS = {
    lidar:    { name: 'Reference LiDAR', maxR: 60 },
    radar:    { name: '79 GHz radar (SAR)', maxR: 30 },
    acoustic: { name: '21 kHz acoustic', maxR: 30 },
    camera:   { name: 'Stereo camera', maxR: 25 }
  };

  /* RTK fixed: 1.4 cm horizontal and 2.0 cm vertical, the limits in the calibration checklist. */
  const RTK_FIXED = { h: 0.014, v: 0.020, yaw: 0.15, label: 'GPS RTK fixed: 1.4 cm horizontal, 2.0 cm vertical, 0.15° heading' };

  /* RTK + visual SLAM. A dependable fix is assumed to need about 10 of 28 satellites, so 35 % of the sky.
   * In the gaps SLAM carries the position, and the weaker unfixed RTK signal limits its drift.
   * Drift rates are fractions of distance travelled. Road benchmarks of stereo SLAM give about 0.7-1.15 %. */
  const FUSION = { minSky: 0.35, refixS: 5, slamDrift: 0.01, wheelDrift: 0.03, yawPerM: 0.0027 };

  /* Survey adjustment. Control points are surveyed to 1 cm and sighted to 1 cm. A revisited place is matched
   * to 3 cm and 0.1 degree. SLAM drift changes direction gradually, over about 30 m. */
  const SURVEY = { step: 0.5, survey: 0.01, sight: 0.01, loopPos: 0.03, loopYaw: 0.1, turn: 30 };

  /* Least squares on a chain: x[i+1]-x[i] ~ N(d, q[i]), x[i] ~ N(z, r) and x[j]-x[i] ~ N(z, r).
   * Solved by conjugate gradients. Here x is the correction to the SLAM track. */
  function solveTrack(n, q, abs, rel) {
    const D = new Float64Array(n), E = new Float64Array(n), b = new Float64Array(n), x = new Float64Array(n);
    for (let i = 0; i + 1 < n; i++) { const w = 1 / q[i]; D[i] += w; D[i + 1] += w; E[i] = w; }
    for (const [i, z, r] of abs) { D[i] += 1 / r; b[i] += z / r; }
    for (const [i, j, z, r] of rel) { D[i] += 1 / r; D[j] += 1 / r; b[j] += z / r; b[i] -= z / r; }
    const mul = (v, o) => { for (let i = 0; i < n; i++) o[i] = D[i] * v[i] - (i ? E[i - 1] * v[i - 1] : 0) - (i + 1 < n ? E[i] * v[i + 1] : 0); for (const [i, j, , r] of rel) { o[i] -= v[j] / r; o[j] -= v[i] / r; } };
    // Precondition with the exact solution of the chain without the loop links
    const c = new Float64Array(n), m = new Float64Array(n);
    for (let i = 0; i < n; i++) { m[i] = D[i] - (i ? E[i - 1] * c[i - 1] : 0); c[i] = E[i] / m[i]; }
    const pre = (v, o) => { for (let i = 0; i < n; i++) o[i] = (v[i] + (i ? E[i - 1] * o[i - 1] : 0)) / m[i]; for (let i = n - 2; i >= 0; i--) o[i] += c[i] * o[i + 1]; };
    const r = b.slice(), z = new Float64Array(n), p = new Float64Array(n), Ap = new Float64Array(n);
    pre(r, z); p.set(z); let rz = 0, r0; for (let i = 0; i < n; i++) rz += r[i] * z[i]; r0 = rz;
    for (let k = 0; k < 400 && rz > 1e-18 * r0 && rz > 0; k++) {
      mul(p, Ap); let pa = 0; for (let i = 0; i < n; i++) pa += p[i] * Ap[i];
      const al = rz / pa; let rn = 0; for (let i = 0; i < n; i++) { x[i] += al * p[i]; r[i] -= al * Ap[i]; }
      pre(r, z); for (let i = 0; i < n; i++) rn += r[i] * z[i]; const be = rn / rz; rz = rn; for (let i = 0; i < n; i++) p[i] = z[i] + be * p[i];
    }
    return x;
  }

  class Simulator {
    constructor(scene, seed = 1) {
      this.scene = scene; this.world = new World(scene); this.seed = seed;
      this.env = Object.assign({ tempC: 20, rh: 50, visM: 20000, rain: 0, light: 1 }, scene.env);
      this.cfg = { apertureM: 1, motionMm: 0.2, speed: 1.2, positioning: scene.gnss.drift ? 'site' : 'vslam', multiview: true, control: 25, loops: true, on: { lidar: true, radar: true, acoustic: true, camera: true } };
      this.reset();
    }
    /* Indoors there is no satellite signal, so RTK is never available there. */
    /* Adjusted mode: SLAM corrected by control points or loop closure. */
    get adjusted() { return this.cfg.positioning !== 'rtk' && (this.cfg.positioning === 'vslam' || !!this.scene.gnss.drift) && (this.cfg.control > 0 || this.cfg.loops); }
    get gnss() { return this.cfg.positioning !== 'site' && !this.scene.gnss.drift ? RTK_FIXED : this.scene.gnss; }
    reset() {
      this.rng = makeRng(this.seed); this.time = 0; this.s = 0; this.pingClock = 0;
      this.err = { x: 0, y: 0, z: 0, yaw: 0 };
      if (!this.gnss.drift) {
        const p = this.gnss, r = this.rng;
        this.err = { x: r.normal() * p.h, y: r.normal() * p.v, z: r.normal() * p.h, yaw: r.normal() * p.yaw * DEG };
      }
      this.fixed = true; this.refix = 0; this.fixTime = 0; this.gap = 0; this.maxGap = 0; this.weak = null;
      this.tempErr = this.rng.normal() * 0.5;
      this.stats = {};
      for (const k in SENSORS) this.stats[k] = { shots: 0, n: 0, sr: 0, sr2: 0, e2: 0, near2: 0, near: 0, h: new Uint32Array(400), dyn: 0, ghost: 0 };
      this.scene.resetMovers();
      this.pose = this.scene.pathAt(0);
      this.log = null; this.scans = []; this.loopCount = 0; this.placeControl(); this.startTrack();
    }
    /* Put a target beside the route every so many metres, where the rover has a clear view of it. */
    placeControl() {
      const S = this.scene, gap = this.cfg.control; this.control = [];
      if (!gap || !this.adjusted) return;
      const n = Math.max(1, Math.round(S.length / gap)), rng = makeRng(this.seed + 900);
      for (let i = 0; i < n; i++) for (const off of [1.6, -1.6, 1.2, -1.2, 2.2, -2.2]) {
        const s = i * S.length / n, p = S.pathAt(s), x = p.x - Math.sin(p.yaw) * off, z = p.z + Math.cos(p.yaw) * off, y = S.standY(x, z) + 1, o = [p.x, p.y + 1.2, p.z];
        const d = [x - o[0], y - o[1], z - o[2]], l = Math.hypot(...d), T = this.world.trace(o, d.map(v => v / l), l + 0.25);
        if (T.solid || T.glass || leafPath(T.leaves, l) > 0.1) continue;
        this.control.push({ s, x, y, z, e: [rng.normal() * SURVEY.survey, rng.normal() * SURVEY.survey, rng.normal() * SURVEY.survey] }); break;
      }
    }
    startTrack() {
      if (!this.adjusted) { this.track = null; return; }
      const r = this.rng, e = this.err, g = this.scene.gnss;
      if (g.drift) { e.x = r.normal() * 0.014; e.y = r.normal() * 0.02; e.z = r.normal() * 0.014; e.yaw = r.normal() * 0.15 * DEG; } // set up on a known start
      this.track = { o: [e.x, e.y, e.z, e.yaw], c: [0, 0, 0, 0], w: [r.normal(), r.normal(), r.normal(), r.normal()], nodes: [], abs: [[], [], [], []], rel: [[], [], [], []], q: [[], [], [], []], corr: null, seen: 0,
        rtk: [e.x, e.y, e.z, e.yaw], weak: [g.h, g.v, g.h].map(v => (v || 0) * r.normal()) };
      this.addNode();
    }
    addNode() {
      const t = this.track, k = t.nodes.length, r = this.rng, g = this.scene.gnss, o = t.o, d2 = DEG * DEG;
      t.nodes.push({ s: this.s, see: this.canSee });
      if (k) { // expected drift variance over this step, from the known drift rates
        const rate = this.canSee ? FUSION.slamDrift : FUSION.wheelDrift, L = 2 * SURVEY.turn * SURVEY.step, blind = this.canSee ? 1 : 9;
        const v = g.drift ? [g.drift ** 2 * SURVEY.step * blind, 0.09 * g.drift ** 2 * SURVEY.step * blind] : [(0.7 * rate) ** 2 * L, (0.5 * rate) ** 2 * L];
        t.q[0].push(v[0]); t.q[1].push(v[1]); t.q[2].push(v[0]); t.q[3].push(g.drift ? (0.1 * g.yaw) ** 2 * SURVEY.step * d2 : FUSION.yawPerM ** 2 * L * d2);
      } else [0.014, 0.02, 0.014, 0.15 * DEG].forEach((sd, a) => t.abs[a].push([0, 0, sd * sd])); // starts on a good fix
      if (!g.drift && k) { // RTK errors change slowly, so neighbouring readings are not independent
        const n = 2 * 20 * this.cfg.speed / SURVEY.step, sd = this.fixed ? [0.014, 0.02, 0.014] : [g.h, g.v, g.h], e = this.fixed ? t.rtk : t.weak;
        for (let a = 0; a < 3; a++) t.abs[a].push([k, o[a] - e[a], sd[a] * sd[a] * n]);
        if (this.fixed) t.abs[3].push([k, o[3] - t.rtk[3], (0.15 * DEG) ** 2 * n]);
      }
      const L = this.scene.length, here = this.s % L;
      for (const c of this.control) {
        const d = Math.abs(here - c.s), lap = Math.floor((this.s + SURVEY.step) / L);
        if (Math.min(d, L - d) > SURVEY.step * 0.5 + 1e-6 || c.lap === lap) continue;
        c.lap = lap; t.seen++; const sd2 = SURVEY.survey ** 2 + SURVEY.sight ** 2;
        const n = c.e.map(v => v + r.normal() * SURVEY.sight);
        for (let a = 0; a < 3; a++) t.abs[a].push([k, o[a] - n[a], sd2]);
        // Two control points also fix the heading of the track between them
        if (t.last && this.s - t.last.s > 5) { const len = this.s - t.last.s, sd = Math.SQRT2 * Math.sqrt(sd2) / Math.min(len, 40), m = Math.round((k + t.last.k) / 2); t.abs[3].push([m, (t.mean[1] ? t.mean[0] / t.mean[1] : o[3]) + r.normal() * sd, sd * sd]); }
        t.last = { s: this.s, k }; t.mean = [0, 0];
      }
      if (t.mean) { t.mean[0] += o[3]; t.mean[1]++; }
      if (this.cfg.loops && this.s > L + 0.5 && k % 4 === 0 && this.canSee) {
        const j = Math.round((this.s - L) / SURVEY.step), a = t.nodes[j];
        if (a && a.see && a.o) { this.loopCount++; for (let i = 0; i < 4; i++) { const sd = i === 3 ? SURVEY.loopYaw * DEG : SURVEY.loopPos; t.rel[i].push([j, k, o[i] - a.o[i] + r.normal() * sd, sd * sd]); } }
      }
      t.nodes[k].o = o.slice();
    }
    stepTrack(dt) {
      const t = this.track, r = this.rng, g = this.scene.gnss, ds = this.cfg.speed * dt;
      if (g.drift) { const q = g.drift * Math.sqrt(ds) * (this.canSee ? 1 : 3); t.o[0] += r.normal() * q; t.o[2] += r.normal() * q; t.o[1] += r.normal() * q * 0.3; t.o[3] += r.normal() * g.yaw * DEG * Math.sqrt(ds) * 0.1; }
      else {
        if (this.skyAt(this.s) < FUSION.minSky) this.refix = FUSION.refixS; else this.refix = Math.max(0, this.refix - dt);
        this.fixed = this.refix <= 0; if (this.fixed) { this.fixTime += dt; this.gap = 0; } else { this.gap += ds; this.maxGap = Math.max(this.maxGap, this.gap); }
        const m = Math.exp(-ds / SURVEY.turn), h = Math.sqrt(1 - m * m), rate = this.canSee ? FUSION.slamDrift : FUSION.wheelDrift, sc = [0.7 * rate, 0.5 * rate, 0.7 * rate, FUSION.yawPerM * DEG];
        for (let i = 0; i < 4; i++) { t.w[i] = m * t.w[i] + h * r.normal(); t.o[i] += t.w[i] * sc[i] * ds; }
        const a = Math.exp(-dt / 20), b = Math.sqrt(1 - a * a);
        [0.014, 0.02, 0.014, 0.15 * DEG].forEach((sd, i) => { t.rtk[i] = a * t.rtk[i] + b * sd * r.normal(); }); [g.h, g.v, g.h].forEach((sd, i) => { t.weak[i] = a * t.weak[i] + b * sd * r.normal(); });
      }
      if (this.s >= t.nodes.length * SURVEY.step) this.addNode();
      const e = this.err; e.x = t.o[0] - t.c[0]; e.y = t.o[1] - t.c[1]; e.z = t.o[2] - t.c[2]; e.yaw = t.o[3] - t.c[3];
    }
    /* Solve for the whole track, then move every logged point to match. Statistics are rebuilt. */
    adjust() {
      const t = this.track; if (!t || t.nodes.length < 3) return false;
      const n = t.nodes.length; t.corr = [0, 1, 2, 3].map(a => solveTrack(n, t.q[a], t.abs[a], t.rel[a])); t.c = t.corr.map(c => c[n - 1]);
      for (const s of this.scans) { const i = Math.min(n - 1, Math.floor(s.k)), f = Math.min(1, s.k - i), j = Math.min(n - 1, i + 1); s.r = s.o.map((v, a) => v - (t.corr[a][i] * (1 - f) + t.corr[a][j] * f)); s.cos = Math.cos(s.yaw + s.r[3]); s.sin = Math.sin(s.yaw + s.r[3]); }
      for (const k in this.stats) { const q = this.stats[k]; q.e2 = q.near2 = q.near = 0; q.h.fill(0); }
      const keys = Object.keys(SENSORS), out = [0, 0, 0, 0];
      for (let i = 0; i < this.log.n; i++) { this.pointAt(i, out); const d = this.log.d, q = i * 8; this.tally(this.stats[keys[d[q + 1]]], out[3], Math.hypot(d[q + 5], d[q + 6], d[q + 7])); }
      return true;
    }
    tally(st, e, R) { st.e2 += e * e; st.h[Math.min(399, Math.floor(e / 0.01))]++; if (R <= 10) { st.near2 += e * e; st.near++; } }
    pointAt(i, out) {
      const d = this.log.d, q = i * 8, s = this.scans[d[q]], a = d[q + 2], b = d[q + 3], c = d[q + 4], r = s.r;
      const x = s.x + r[0] + s.cos * a - s.sin * c, y = s.y + r[1] + b, z = s.z + r[2] + s.sin * a + s.cos * c;
      out[0] = x; out[1] = y; out[2] = z; out[3] = Math.hypot(x - s.x - d[q + 5], y - s.y - d[q + 6], z - s.z - d[q + 7]); return out;
    }
    remember(key, az, el, R, tr, o) {
      if (!this.log) this.log = { n: 0, d: new Float32Array(8 * 65536) };
      const L = this.log; if (L.n * 8 >= L.d.length) { const d = new Float32Array(L.d.length * 2); d.set(L.d); L.d = d; }
      const c = Math.cos(el); L.d.set([this.scans.length - 1, Object.keys(SENSORS).indexOf(key), R * c * Math.cos(az), R * Math.sin(el), R * c * Math.sin(az), tr[0] - o[0], tr[1] - o[1], tr[2] - o[2]], L.n * 8); return L.n++;
    }
    /* Share of the sky above 15 degrees that the antenna sees at distance s along the route. */
    skyAt(s) {
      if (!this.sky) {
        this.sky = Array.from({ length: Math.ceil(this.scene.length) }, (_, i) => {
          const p = this.scene.pathAt(i), o = [p.x, p.y + 1.25, p.z]; let open = 0;
          for (let k = 0; k < 48; k++) { // equal-area directions, always the same
            const y = Math.sin(15 * DEG) + (1 - Math.sin(15 * DEG)) * (k + 0.5) / 48, a = k * 2.39996, c = Math.sqrt(1 - y * y), T = this.world.trace(o, [c * Math.cos(a), y, c * Math.sin(a)], 90);
            if (!T.solid && leafPath(T.leaves, 90) < 3) open++;
          }
          return open / 48;
        });
      }
      return this.sky[Math.floor(((s % this.scene.length) + this.scene.length) % this.scene.length) % this.sky.length];
    }
    /* Can the camera track features 5 m away in this light and air? */
    get canSee() { return 0.9 * this.env.light * Math.exp(-5 * opticalExtinction(this.env.rain, this.env.visM)) >= 0.08; }
    updateFix(dt) {
      if (this.skyAt(this.s) < FUSION.minSky) this.refix = FUSION.refixS; else this.refix = Math.max(0, this.refix - dt);
      const was = this.fixed; this.fixed = this.refix <= 0;
      if (this.fixed) { this.fixTime += dt; return; }
      const r = this.rng, g = this.scene.gnss, sd = [g.h, g.v, g.h];
      if (was || !this.weak) { this.gap = 0; this.P = [RTK_FIXED.h ** 2, RTK_FIXED.v ** 2, RTK_FIXED.h ** 2]; this.weak = sd.map(q => r.normal() * q); this.walk = [r.normal() * 0.7, r.normal() * 0.5, r.normal() * 0.7, r.normal()]; } // drift direction for this gap
      const ds = this.cfg.speed * dt, rate = this.canSee ? FUSION.slamDrift : FUSION.wheelDrift, w = this.walk, e = this.err;
      this.gap += ds; this.maxGap = Math.max(this.maxGap, this.gap);
      const a = Math.exp(-dt / 20), b = Math.sqrt(1 - a * a);
      ['x', 'y', 'z'].forEach((q, i) => { // drift, then a Kalman-style correction towards unfixed RTK
        const s = rate * (i === 1 ? 0.5 : 0.7); this.weak[i] = a * this.weak[i] + b * sd[i] * r.normal();
        e[q] += w[i] * rate * ds; this.P[i] += 2 * s * s * this.gap * ds;
        const K = this.P[i] / (this.P[i] + sd[i] * sd[i]) * dt / 20; e[q] += K * (this.weak[i] - e[q]); this.P[i] *= 1 - K;
      });
      e.yaw += w[3] * FUSION.yawPerM * DEG * ds;
    }
    stepPose(dt) {
      const ds = this.cfg.speed * dt, p = this.gnss, r = this.rng, e = this.err;
      this.s += ds; this.time += dt;
      this.pose = this.scene.pathAt(this.s);
      if (this.track) { this.stepTrack(dt); return; }
      if (this.cfg.positioning === 'vslam' && !p.drift) { this.updateFix(dt); if (!this.fixed) return; }
      if (p.drift) { // no satellites: position error grows as a random walk
        const q = p.drift * Math.sqrt(ds);
        e.x += r.normal() * q; e.z += r.normal() * q; e.y += r.normal() * q * 0.3;
        e.yaw += r.normal() * p.yaw * DEG * Math.sqrt(ds) * 0.1;
      } else {       // satellites: error wanders with a 20 s correlation time
        const a = Math.exp(-dt / (Math.abs(e.x) + Math.abs(e.z) > 0.1 && this.cfg.positioning === 'vslam' ? 0.5 : 20)), b = Math.sqrt(1 - a * a);
        e.x = a * e.x + b * p.h * r.normal(); e.z = a * e.z + b * p.h * r.normal();
        e.y = a * e.y + b * p.v * r.normal(); e.yaw = a * e.yaw + b * p.yaw * DEG * r.normal();
      }
    }
    dir(az, el) {
      const y = this.pose.yaw + az, c = Math.cos(el);
      return [Math.cos(y) * c, Math.sin(el), Math.sin(y) * c];
    }
    /* Turn a measured range and bearing into a map point using the ESTIMATED pose. */
    record(key, hit, o, dTrue, R, az, el, snr, vr, vMin, out) {
      const st = this.stats[key], moving = hit.obj && hit.obj.mover;
      const tr = [o[0] + dTrue[0] * hit.t, o[1] + dTrue[1] * hit.t, o[2] + dTrue[2] * hit.t];
      if (moving) {
        if (vMin !== null && Math.abs(vr) > vMin) { st.dyn++; return; }
        st.ghost++;
      }
      const y = this.pose.yaw + this.err.yaw + az, c = Math.cos(el);
      const x = o[0] + this.err.x + Math.cos(y) * c * R, yy = o[1] + this.err.y + Math.sin(el) * R, z = o[2] + this.err.z + Math.sin(y) * c * R;
      const e = Math.hypot(x - tr[0], yy - tr[1], z - tr[2]), dr = R - hit.t;
      st.n++; st.sr += dr; st.sr2 += dr * dr; this.tally(st, e, hit.t);
      const i = this.track ? this.remember(key, az, el, R, tr, o) : -1;
      out.push({ i, s: key, x, y: yy, z, tx: tr[0], ty: tr[1], tz: tr[2], e, dr, R: hit.t, snr, mat: hit.mat, t: this.time });
    }
    radial(hit, d) {
      const m = hit.obj && hit.obj.mover;
      return m ? m.vx * d[0] + m.vz * d[2] : 0;
    }
    scan(dt) {
      if (this.track) this.scans.push({ k: this.s / SURVEY.step, x: this.pose.x, y: this.pose.y + 1.2, z: this.pose.z, yaw: this.pose.yaw, o: this.track.o.slice(), r: null });
      const out = [], o = [this.pose.x, this.pose.y + 1.2, this.pose.z], c = this.cfg, r = this.rng;
      if (c.on.lidar) for (let i = 0; i < 420; i++) this.lidar(o, r() * 2 * Math.PI, r.range(-25, 25) * DEG, out);
      if (c.on.camera) for (let i = 0; i < 150; i++) this.camera(o, r.range(-45, 45) * DEG, r.range(-30, 25) * DEG, out);
      // Radar looks sideways, as SAR requires; it alternates left and right.
      if (c.on.radar) for (let i = 0; i < 110; i++) this.radar(o, (i % 2 ? 90 : -90) * DEG + r.range(-50, 50) * DEG, r.range(-25, 20) * DEG, out);
      if (c.on.acoustic) {
        this.pingClock += dt;
        const period = 2 * SENSORS.acoustic.maxR / speedOfSound(this.env.tempC); // one ping in the air at a time
        while (this.pingClock >= period) {
          this.pingClock -= period;
          for (let b = 0; b < 12; b++) this.acoustic(o, (-60 + b * 120 / 11) * DEG, r.pick([-8, 0, 8]) * DEG, out);
        }
      }
      return out;
    }
    lidar(o, az, el, out) {
      const st = this.stats.lidar, r = this.rng, d = this.dir(az, el), T = this.world.trace(o, d, SENSORS.lidar.maxR);
      st.shots++;
      const beta = opticalExtinction(this.env.rain, this.env.visM), L = leafEvent(T.leaves, r);
      const cand = [L, T.glass && cosInc(d, T.glass) > 0.998 ? T.glass : null, T.solid].filter(Boolean).sort((a, b) => a.t - b.t);
      const h = cand[0];
      if (!h || h.t < 0.4) return;
      const m = MATERIALS[h.mat], sig = m.ir * cosInc(d, h) * Math.exp(-2 * beta * h.t) / (h.t * h.t);
      if (sig < 0.1 / 1e4) return; // sized for 100 m on a 10% target in clear air
      this.record('lidar', h, o, d, h.t + r.normal() * 0.02, az + r.normal() * 0.05 * DEG, el + r.normal() * 0.05 * DEG, 10 * log10(sig / 1e-5), 0, null, out);
    }
    /* Camera depth error (1 sigma, m). One stereo pair has a 12 cm baseline. Combining views adds the
     * sideways baseline from 2 m of travel, limited by how well the relative camera pose is known. */
    cameraSigma(R, d, moving) {
      const px = 0.25 / 1060, stereo = R * R * px / 0.12;
      if (!this.cfg.multiview || moving) return stereo;
      const along = d[0] * Math.cos(this.pose.yaw) + d[2] * Math.sin(this.pose.yaw), B = 2 * Math.sqrt(Math.max(0, 1 - along * along));
      const multi = Math.hypot(R * R * px, R * R * 0.02 * DEG, R * 0.003) / Math.max(B, 1e-3); // 0.02 degree and 3 mm relative pose error
      return 1 / Math.sqrt(1 / (stereo * stereo) + 1 / (multi * multi));
    }
    camera(o, az, el, out) {
      const st = this.stats.camera, r = this.rng, d = this.dir(az, el), T = this.world.trace(o, d, SENSORS.camera.maxR);
      st.shots++;
      const L = leafEvent(T.leaves, r), h = L && (!T.solid || L.t < T.solid.t) ? L : T.solid; // looks straight through glass
      if (!h || h.t < 0.4) return;
      const contrast = MATERIALS[h.mat].tex * this.env.light * Math.exp(-opticalExtinction(this.env.rain, this.env.visM) * h.t);
      if (contrast < 0.08) return;
      const sig = this.cameraSigma(h.t, d, !!(h.obj && h.obj.mover));
      this.record('camera', h, o, d, Math.max(0.2, h.t + r.normal() * sig), az, el, 20 * log10(contrast / 0.08), 0, null, out);
    }
    radarSnr(h, d, leaves) {
      const R = h.t, m = MATERIALS[h.mat], ci = cosInc(d, h);
      const s0 = Math.pow(10, m.rd / 10) * ci + Math.pow(10, m.rs / 10) * Math.exp(-tan2(ci) / 0.02);
      const width = Math.max(0.02, LAMBDA * R / (2 * this.cfg.apertureM)), area = width * Math.max(0.0375, Math.min(1, 0.05 * R));
      const loss = 2 * (radarAirLoss(this.env.rain, this.env.visM) * R + radarFoliageLoss(leafPath(leaves, R)));
      // 12 dBm Tx, 10 dBi each way, 12 dB noise figure, 5 dB other losses, 96 chirps of 50 us
      return 12 + 20 + 20 * log10(LAMBDA) - 32.98 - 40 * log10(R) + 10 * log10(s0 * area) + 10 * log10(96 * 50e-6) + 174 - 17 - loss;
    }
    focusLoss() { const x = 4 * Math.PI * this.cfg.motionMm / 1000 / LAMBDA; return Math.exp(-x * x); }
    radar(o, az, el, out) {
      const st = this.stats.radar, r = this.rng, d = this.dir(az, el), T = this.world.trace(o, d, SENSORS.radar.maxR);
      st.shots++;
      const F = this.focusLoss(), focused = F > 0.1, L = leafEvent(T.leaves, r);
      const cand = [L, T.glass, T.solid].filter(Boolean).sort((a, b) => a.t - b.t);
      for (const h of cand) {
        if (h.t < 0.5) continue;
        let snr = this.radarSnr(h, d, T.leaves) + (focused ? 10 * log10(F) : -10);
        if (T.glass && h.t > T.glass.t) snr -= 6;   // two passes through a pane
        snr += 10 * log10(-Math.log(1 - r()) + 1e-6); // speckle
        if (snr < 12) continue;
        const lin = Math.pow(10, snr / 10), k = 1.6 * Math.sqrt(2 * lin);
        // Azimuth sharpens with the synthetic aperture; height only has the small physical array.
        const azRes = focused ? LAMBDA / (2 * this.cfg.apertureM) : 9.5 * DEG;
        this.record('radar', h, o, d, h.t + r.normal() * 0.0375 / Math.sqrt(2 * lin) + r.normal() * 0.0375 / Math.sqrt(12),
          az + r.normal() * (focused ? azRes / Math.sqrt(12) : azRes / k), el + r.normal() * 28 * DEG / k, snr, this.radial(h, d), LAMBDA / (2 * 5.86e-3), out);
        return;
      }
    }
    /* Received SNR for one part of the acoustic beam. plane = flat surface facing the sensor. */
    acousticSnr(h, d, leaves, share = 1) {
      const R = h.t, m = MATERIALS[h.mat], ci = cosInc(d, h), a = isoAbsorption(21000, this.env.tempC, this.env.rh);
      const flat = !!h.n && !(h.obj && h.obj.k !== 'box') && h.mat !== 'grass' && h.mat !== 'soil';
      const plane = flat && ci > Math.cos(4 * DEG);
      const area = Math.min(1, Math.PI * Math.pow(R * Math.tan(5 * DEG), 2)) * share;
      const echo = plane ? 20 * log10(m.ac) - 20 * log10(2 * R)
        : 10 * log10(m.ac * m.ac * 0.1 * ci * area / Math.PI + 1e-12) - 40 * log10(Math.max(1, R));
      return 115 + echo - a * 2 * R - 2 * 2 * leafPath(leaves, R) - this.scene.noiseDb + 19.54 + 12.04;
    }
    acoustic(o, az, el, out) {
      const st = this.stats.acoustic, r = this.rng, found = [];
      st.shots++;
      for (let i = 0; i < 7; i++) {
        const ph = i * Math.PI / 3, q = i ? 3.5 * DEG : 0;
        const d = this.dir(az + q * Math.cos(ph), el + q * Math.sin(ph)), T = this.world.trace(o, d, SENSORS.acoustic.maxR);
        const h = [leafEvent(T.leaves, r), T.glass, T.solid].filter(Boolean).sort((a, b) => a.t - b.t)[0];
        if (!h || h.t < 0.6) continue;
        const snr = this.acousticSnr(h, d, T.leaves, 1 / 7);
        if (snr >= 10) found.push({ h, d, snr });
      }
      if (!found.length) return;
      found.sort((a, b) => a.h.t - b.h.t);
      const f = found[0], c = speedOfSound(this.env.tempC), cHat = speedOfSound(this.env.tempC + this.tempErr);
      const sig = c / 12000 / Math.sqrt(2 * Math.pow(10, f.snr / 10)) + 0.004;
      // The echo came from somewhere in a 10 degree beam, so its bearing is only the beam centre.
      this.record('acoustic', f.h, o, f.d, f.h.t * cHat / c + r.normal() * sig, az, el, f.snr, this.radial(f.h, f.d), c / (2 * 21000 * 0.015), out);
    }
    summary() {
      const res = {};
      for (const k in this.stats) {
        const s = this.stats[k];
        let c = 0, p95 = NaN;
        for (let i = 0; i < 400 && s.n; i++) { c += s.h[i]; if (c >= 0.95 * s.n) { p95 = (i + 1) * 0.01; break; } }
        res[k] = { shots: s.shots, points: s.n, detect: s.shots ? (s.n + s.dyn) / s.shots : 0, bias: s.sr / s.n,
          rangeRmse: Math.sqrt(s.sr2 / s.n), rmse: Math.sqrt(s.e2 / s.n), near: Math.sqrt(s.near2 / s.near), p95, moving: s.dyn, ghost: s.ghost };
      }
      return res;
    }
  }

  const api = { SURVEY, solveTrack, leafEvent, RTK_FIXED, FUSION, makeRng, MATERIALS, SENSORS, speedOfSound, isoAbsorption, radarAirLoss, opticalExtinction, radarFoliageLoss, World, Simulator, LAMBDA, hitShape };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.SimPhysics = api;
})(typeof window !== 'undefined' ? window : globalThis);
