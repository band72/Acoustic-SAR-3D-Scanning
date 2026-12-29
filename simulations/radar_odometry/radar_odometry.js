/* Radar-only odometry and mapping in the plane, after D. Casado Herraez et al.,
 * "Radar-Only Odometry and Mapping for Autonomous Vehicles", ICRA 2024.
 * Equation numbers in comments are the numbers in that paper.
 *
 * Vehicle frame: x forward, y left, angles counter-clockwise. The radar sits at
 * (LEVER, 0) and looks forward. Doppler is positive when range is growing.
 * Used by index.html in the browser and validate.js in Node. */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(); else root.RO = factory();
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';
  const DEFAULTS = {
    dt: 0.1,            // s between scans
    lever: 2.5,         // m, radar ahead of the vehicle origin (t_S)
    range: 50, fov: 60 * Math.PI / 180,          // m, half-angle
    sigR: 0.15, sigAz: 0.6 * Math.PI / 180, sigV: 0.08,   // 1-sigma noise: m, rad, m/s
    clutter: 8,         // false points per scan
    traffic: true,
    gamma: 0.1,         // Eq. 6 weight, value used in the paper
    eps: 0.5,           // m/s, Eq. 10 threshold, value used in the paper
    delta: 1.0,         // m, map filter distance
    submap: 10, localMap: 3,                     // scans, values used in the paper
    ransacTol: 0.25, ransacIter: 60,             // m/s, tries
    kt: 0.5, kv: 0.3,   // Geman-McClure widths: m, m/s
    match: 2.0,         // m, farthest allowed ICP match
    gyroBias: 0.2, gyroNoise: 0.2,               // deg/s, 1-sigma: steady error (drawn once per run) and noise per reading
    keyEvery: 4,        // m between key poses in the loop-closure graph
    loopGap: 60, loopNear: 10,                   // m driven before a place counts as old; m search radius
    loopShare: 0.6,     // share of points that must land within 0.5 m of the old map
    seed: 1
  };

  // ---------- small maths ----------
  function rng(seed) { let a = seed >>> 0; return () => { a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
  const gauss = r => Math.sqrt(-2 * Math.log(1 - r())) * Math.cos(2 * Math.PI * r());
  const wrap = a => Math.atan2(Math.sin(a), Math.cos(a));
  // A pose is [x, y, heading]
  const mul = (A, B) => { const c = Math.cos(A[2]), s = Math.sin(A[2]); return [A[0] + c * B[0] - s * B[1], A[1] + s * B[0] + c * B[1], wrap(A[2] + B[2])]; };
  const inv = A => { const c = Math.cos(A[2]), s = Math.sin(A[2]); return [-c * A[0] - s * A[1], s * A[0] - c * A[1], -A[2]]; };
  const apply = (A, x, y) => { const c = Math.cos(A[2]), s = Math.sin(A[2]); return [A[0] + c * x - s * y, A[1] + s * x + c * y]; };
  // Exp turns a steady motion (forward, left, turn) into a pose along an arc; Log undoes it.
  const exp = u => { const w = u[2]; if (Math.abs(w) < 1e-9) return [u[0], u[1], w]; const a = Math.sin(w) / w, b = (1 - Math.cos(w)) / w; return [a * u[0] - b * u[1], b * u[0] + a * u[1], w]; };
  const log = T => { const w = T[2]; if (Math.abs(w) < 1e-9) return [T[0], T[1], w]; const a = Math.sin(w) / w, b = (1 - Math.cos(w)) / w, d = a * a + b * b; return [(a * T[0] + b * T[1]) / d, (-b * T[0] + a * T[1]) / d, w]; };
  function solve3(A, b) { // Gaussian elimination with row swaps
    const M = A.map((r, i) => [...r, b[i]]);
    for (let i = 0; i < 3; i++) {
      let p = i; for (let r = i + 1; r < 3; r++) if (Math.abs(M[r][i]) > Math.abs(M[p][i])) p = r;
      if (Math.abs(M[p][i]) < 1e-12) return null; [M[i], M[p]] = [M[p], M[i]];
      for (let r = 0; r < 3; r++) if (r !== i) { const f = M[r][i] / M[i][i]; for (let c = i; c < 4; c++) M[r][c] -= f * M[i][c]; }
    }
    return [M[0][3] / M[0][0], M[1][3] / M[1][1], M[2][3] / M[2][2]];
  }

  // ---------- Doppler equations ----------
  const sensorVelocity = (v, L) => [v[0], v[1] + v[2] * L];                  // v_S = v_t + v_theta x t_S
  const predictDoppler = (az, vS) => -(Math.cos(az) * vS[0] + Math.sin(az) * vS[1]);   // Eq. 3 and 9
  const gmWeight = (r, k) => { const q = 1 + r * r / (k * k); return 1 / (q * q); };   // Geman-McClure

  function fitSensorVelocity(pts) { // least squares for v_S; null if the directions are too alike
    let a = 0, b = 0, d = 0, e = 0, f = 0;
    for (const p of pts) { const c = Math.cos(p.az), s = Math.sin(p.az); a += c * c; b += c * s; d += s * s; e -= c * p.vd; f -= s * p.vd; }
    const det = a * d - b * b; if (det < 1e-3) return null;
    return [(d * e - b * f) / det, (a * f - b * e) / det];
  }
  function ransac(pts, cfg, rand) { // Kellner et al.: best two-point guess, then refit to all that agree
    if (pts.length < 3) return null;
    let best = null, n = 0;
    for (let i = 0; i < cfg.ransacIter; i++) {
      const p = pts[rand() * pts.length | 0], q = pts[rand() * pts.length | 0];
      if (Math.abs(p.az - q.az) < 0.05) continue;
      const vS = fitSensorVelocity([p, q]); if (!vS) continue;
      const inl = pts.filter(o => Math.abs(o.vd - predictDoppler(o.az, vS)) < cfg.ransacTol);
      if (inl.length > n) { n = inl.length; best = inl; }
    }
    if (!best || n < 3) return null;
    const vS = fitSensorVelocity(best); if (!vS) return null;
    return { vS, inliers: pts.filter(o => Math.abs(o.vd - predictDoppler(o.az, vS)) < cfg.ransacTol) };
  }
  // Rolling wheels do not slide sideways, so sideways radar speed must come from turning.
  const toVehicle = (vS, L) => [vS[0], 0, vS[1] / L];
  const velocityFilter = (pts, v, cfg) => { const vS = sensorVelocity(v, cfg.lever); return pts.filter(p => Math.abs(p.vd - predictDoppler(p.az, vS)) < cfg.eps); }; // Eq. 10

  // ---------- nearest neighbour ----------
  class Grid {
    constructor(points, cell) { this.c = cell; this.m = new Map(); for (const p of points) { const k = this.key(Math.floor(p[0] / cell), Math.floor(p[1] / cell)); const l = this.m.get(k); if (l) l.push(p); else this.m.set(k, [p]); } }
    key(i, j) { return i * 100003 + j; }
    nearest(x, y) { // nearest point within one cell size, or null
      const I = Math.floor(x / this.c), J = Math.floor(y / this.c); let best = null, d2 = this.c * this.c;
      for (let i = I - 1; i <= I + 1; i++) for (let j = J - 1; j <= J + 1; j++) { const l = this.m.get(this.key(i, j)); if (l) for (const p of l) { const dx = p[0] - x, dy = p[1] - y, q = dx * dx + dy * dy; if (q < d2) { d2 = q; best = p; } } }
      return best && { p: best, d: Math.sqrt(d2) };
    }
  }

  // ---------- ICP with Doppler: Eq. 1-7 in the plane ----------
  // Finds T, the motion since the previous scan. `grid` holds the submap in the previous vehicle frame.
  function icp(pts, grid, T0, cfg, gamma) {
    let T = T0.slice(), it = 0;
    const L = cfg.lever, dt = cfg.dt;
    for (; it < 30; it++) {
      const H = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], g = [0, 0, 0]; let used = 0;
      const add = (J, r, w) => { for (let a = 0; a < 3; a++) { g[a] += w * J[a] * r; for (let b = 0; b < 3; b++) H[a][b] += w * J[a] * J[b]; } };
      const vS = sensorVelocity(log(T).map(u => u / dt), L);
      for (const p of pts) {
        const [x, y] = apply(T, p.x, p.y), m = grid.nearest(x, y);
        if (m) { used++; const w = (1 - gamma) * gmWeight(m.d, cfg.kt); add([1, 0, -y], m.p[0] - x, w); add([0, 1, x], m.p[1] - y, w); }   // Eq. 1, 2
        if (gamma > 0) { const r = p.vd - predictDoppler(p.az, vS), c = Math.cos(p.az), s = Math.sin(p.az); add([-c / dt, -s / dt, -s * L / dt], r, gamma * gmWeight(r, cfg.kv)); }   // Eq. 4, 5
      }
      if (used < 5) return null;
      const step = solve3(H, g); if (!step) return null;
      T = mul(exp(step), T);
      if (Math.hypot(step[0], step[1]) < 1e-4 && Math.abs(step[2]) < 1e-5) break;
    }
    return { T, iterations: it + 1 };
  }

  // ---------- gyroscope: not in the ICRA 2024 paper ----------
  // The gyro gives the turn rate, so each point alone suggests a forward speed. The most popular one wins.
  function forwardVote(pts, w, cfg) {
    const vy = w * cfg.lever; let best = [];
    for (const p of pts) {
      const c = Math.cos(p.az); if (c < 0.3) continue;
      const v = -(p.vd + Math.sin(p.az) * vy) / c, inl = pts.filter(o => Math.abs(o.vd - predictDoppler(o.az, [v, vy])) < cfg.ransacTol);
      if (inl.length > best.length) best = inl;
    }
    if (best.length < 3) return null;
    let a = 0, b = 0; for (const p of best) { const c = Math.cos(p.az); a += c * c; b -= c * (p.vd + Math.sin(p.az) * vy); }
    return { v: b / a, inliers: best };
  }

  // ---------- loop closure: not in the ICRA 2024 paper ----------
  // Adjusts key poses so that every link (i, j, measured move Z, weights) fits as well as possible.
  // The first pose is held still. Dense Gauss-Newton; there are only about 80 key poses.
  function optimiseGraph(poses, links, rounds = 8) {
    const X = poses.map(p => p.slice()), n = (X.length - 1) * 3;
    for (let it = 0; it < rounds; it++) {
      const H = Array.from({ length: n }, () => new Float64Array(n)), g = new Float64Array(n);
      for (const { i, j, Z, w } of links) {
        const e = mul(inv(Z), mul(inv(X[i]), X[j])), a = X[i], c = Math.cos(a[2] + Z[2]), s = Math.sin(a[2] + Z[2]), dx = X[j][0] - a[0], dy = X[j][1] - a[1];
        // slopes of the error for world-frame changes of pose i and pose j
        const Jj = [[c, s, 0], [-s, c, 0], [0, 0, 1]], Ji = [[-c, -s, c * dy - s * dx], [s, -c, -s * dy - c * dx], [0, 0, -1]], at = [[i, Ji], [j, Jj]];
        for (const [p, P] of at) { if (!p) continue; for (let u = 0; u < 3; u++) { for (let k = 0; k < 3; k++) g[3 * p - 3 + u] -= w[k] * P[k][u] * e[k];
          for (const [q, Q] of at) if (q) for (let v = 0; v < 3; v++) for (let k = 0; k < 3; k++) H[3 * p - 3 + u][3 * q - 3 + v] += w[k] * P[k][u] * Q[k][v]; } }
      }
      for (let i = 0; i < n; i++) { // Cholesky, in place
        for (let j = 0; j <= i; j++) { let t = H[i][j]; for (let k = 0; k < j; k++) t -= H[i][k] * H[j][k]; if (i === j) { if (t <= 0) return null; H[i][i] = Math.sqrt(t); } else H[i][j] = t / H[j][j]; }
      }
      for (let i = 0; i < n; i++) { let t = g[i]; for (let k = 0; k < i; k++) t -= H[i][k] * g[k]; g[i] = t / H[i][i]; }
      for (let i = n - 1; i >= 0; i--) { let t = g[i]; for (let k = i + 1; k < n; k++) t -= H[k][i] * g[k]; g[i] = t / H[i][i]; }
      let big = 0; for (let p = 1; p < X.length; p++) for (let u = 0; u < 3; u++) { const d = g[3 * p - 3 + u]; X[p][u] += d; big = Math.max(big, Math.abs(d)); }
      for (const p of X) p[2] = wrap(p[2]);
      if (big < 1e-6) break;
    }
    return X;
  }
  const weights = (m, deg) => [1 / (m * m), 1 / (m * m), 1 / (deg * Math.PI / 180) ** 2];
  class LoopCloser {
    constructor(cfg) { this.cfg = cfg; this.keys = []; this.links = []; this.scans = []; this.dist = []; this.closed = []; this.path = null; }
    patch(from, to, base) { const b = inv(this.path[base]), o = []; for (let f = Math.max(0, from); f <= Math.min(to, this.scans.length - 1); f++) { const T = mul(b, this.path[f]); for (const p of this.scans[f]) o.push(apply(T, p[0], p[1])); } return o; }
    // `path` is the odometry path so far. Returns a corrected path when a loop is closed, else null.
    step(path, inliers) {
      const c = this.cfg, f = path.length - 1, D = this.dist; this.path = path; this.scans.push(inliers.map(p => [p.x, p.y]));
      D.push(f ? D[f - 1] + Math.hypot(path[f][0] - path[f - 1][0], path[f][1] - path[f - 1][1]) : 0);
      const K = this.keys; if (f && D[f] - D[K[K.length - 1]] < c.keyEvery) return null;
      K.push(f); const k = K.length - 1; if (!k) return null;
      this.links.push({ i: k - 1, j: k, Z: mul(inv(path[K[k - 1]]), path[f]), w: weights(0.05, 0.3) });
      let near = -1, d = c.loopNear; for (let i = 0; i < k; i++) { if (D[f] - D[K[i]] < c.loopGap) break; const q = path[K[i]], e = Math.hypot(q[0] - path[f][0], q[1] - path[f][1]); if (e < d && Math.abs(wrap(q[2] - path[f][2])) < 0.5) { d = e; near = i; } }
      if (near < 0) return null;
      const old = this.patch(K[near] - 10, K[near] + 15, K[near]), now = this.patch(f - 9, f, f).map(p => ({ x: p[0], y: p[1] })); if (now.length < 100) return null;
      let T = mul(inv(path[K[near]]), path[f]);
      for (const [cell, kt] of [[5, 2], [2, 0.5]]) { const m = icp(now, new Grid(old, cell), T, { ...c, kt }, 0); if (!m) return null; T = m.T; }
      const g = new Grid(old, 0.5), share = now.filter(p => g.nearest(...apply(T, p.x, p.y))).length / now.length;
      if (share < c.loopShare) return null;
      this.links.push({ i: near, j: k, Z: T, w: weights(0.1, 0.3) }); this.closed.push({ from: K[near], to: f, share });
      const X = optimiseGraph(K.map(q => path[q]), this.links); if (!X) return null;
      const out = []; for (let q = 0, a = 0; q < path.length; q++) { while (a + 1 < K.length && K[a + 1] <= q) a++; out.push(mul(X[a], mul(inv(path[K[a]]), path[q]))); }
      return this.path = out;
    }
  }

  // ---------- the methods being compared ----------
  const METHODS = [
    { id: 'icp', name: 'Plain ICP', note: 'Matches shapes only; ignores Doppler' },
    { id: 'kellner', name: 'Doppler only', note: 'RANSAC and least squares on one scan (Kellner et al.)' },
    { id: 'filter', name: 'Velocity filter', note: 'Drops points that disagree with the last motion, then Doppler only' },
    { id: 'radar', name: 'Radar ICP', note: 'Shapes and Doppler together' },
    { id: 'both', name: 'Radar ICP + filter', note: 'Our combination of the paper’s two ideas' },
    { id: 'gyro', name: 'Gyro + radar ICP', note: 'A gyroscope gives the turn rate; Doppler finds only the forward speed' },
    { id: 'loop', name: 'Gyro + radar ICP + loop', note: 'Also corrects the whole path on returning to a known place' }
  ];
  class Odometry {
    constructor(id, cfg, start) { this.id = id; this.cfg = cfg; this.pose = start.slice(); this.v = null; this.n = 0; this.scans = []; this.path = [start.slice()]; this.rand = rng(cfg.seed * 7919 + 17); this.closer = id === 'loop' ? new LoopCloser(cfg) : null; }
    step(scan) {
      const c = this.cfg, id = this.id, pts = scan.points; let T, kept = pts, inliers = pts, status = 'ok', vS = null, iterations = 0;
      const guess = exp((this.v || [0, 0, 0]).map(u => u * c.dt));          // Eq. 8: carry on as before
      if ((id === 'filter' || id === 'both') && this.v && this.n > 1) kept = velocityFilter(pts, this.v, c);
      let fit = null; const gyro = id === 'gyro' || id === 'loop';
      if (gyro) {
        fit = forwardVote(pts, scan.gyro, c); const v = fit ? fit.v : this.v ? this.v[0] : 0;
        inliers = fit ? fit.inliers : []; vS = [v, scan.gyro * c.lever]; T = exp([v * c.dt, 0, scan.gyro * c.dt]); if (!fit) status = 'coasting';
      } else if (id !== 'icp') {
        fit = ransac(kept, c, this.rand);
        if (fit) { vS = fit.vS; inliers = fit.inliers; T = exp(toVehicle(vS, c.lever).map(u => u * c.dt)); }
        else { inliers = []; T = guess; status = 'coasting'; }
      }
      if (id === 'icp' || id === 'radar' || id === 'both' || gyro) {
        const use = id === 'icp' ? pts : inliers, start = T || guess;
        if (this.scans.length) {
          const back = inv(this.pose), sub = []; for (const s of this.scans) for (const p of s) sub.push(apply(back, p[0], p[1]));
          const r = icp(use, new Grid(sub, c.match), start, c, id === 'icp' ? 0 : c.gamma);
          if (r) { T = r.T; iterations = r.iterations; } else { T = start; status = 'coasting'; }
        } else T = start;
        const pose = this.n ? mul(this.pose, T) : this.pose; this.scans.push(use.map(p => apply(pose, p.x, p.y))); if (this.scans.length > c.submap) this.scans.shift();
      }
      // The first scan fixes the starting pose; it has no earlier scan to move from.
      if (this.n) { this.pose = mul(this.pose, T); this.v = log(T).map(u => u / c.dt); this.path.push(this.pose.slice()); }
      this.n++; let corrected = false;
      if (this.closer) {
        const p = this.closer.step(this.path, inliers);
        if (p) { const now = p[p.length - 1], move = mul(now, inv(this.pose)); this.scans = this.scans.map(s => s.map(q => apply(move, q[0], q[1]))); this.path = p; this.pose = now.slice(); corrected = true; }
      }
      this.last = { kept, inliers, status, vS, iterations, corrected };
      return this.last;
    }
  }
  class Mapper { // Sec. III-C
    constructor(cfg) { this.cfg = cfg; this.recent = []; this.global = []; this.raw = []; this.all = []; this.n = 0; }
    // After a loop is closed, put every stored point back using the corrected path
    rebase(path) { for (const p of this.all) { const q = apply(path[p[4]], p[2], p[3]); p[0] = q[0]; p[1] = q[1]; } }
    step(pose, scan, inliers) {
      const w = p => { const q = [...apply(pose, p.x, p.y), p.x, p.y, this.n]; this.all.push(q); return q; }, here = inliers.map(w);
      for (const p of scan.points) this.raw.push(w(p));
      if (this.recent.length) { const g = new Grid(this.recent.flat(), this.cfg.delta); for (const p of here) if (g.nearest(p[0], p[1])) this.global.push(p); }
      this.recent.push(here); if (this.recent.length > this.cfg.localMap) this.recent.shift(); this.n++;
    }
  }

  // ---------- the simulated world ----------
  const RAMP = 6, HOLD = 12.85, KMAX = Math.PI / 2 / (RAMP + HOLD), CORNER = 2 * RAMP + HOLD;
  function curvature(s, A, B) { // rounded rectangle: straight A, corner, straight B, corner, twice
    s = ((s % (2 * (A + B + 2 * CORNER))) + 2 * (A + B + 2 * CORNER)) % (A + B + 2 * CORNER);
    let u = s - A; if (u > CORNER) u -= CORNER + B; if (u < 0 || u > CORNER) return 0;
    return KMAX * Math.min(1, u / RAMP, (CORNER - u) / RAMP);
  }
  const box = (x, y, l, w, h = 0) => ({ x, y, l, w, h });
  const outline = (b, gap, rand, jitter = 0.15) => { // reflecting points around a box, in its own frame
    const o = [], side = (x0, y0, x1, y1) => { const n = Math.max(1, Math.round(Math.hypot(x1 - x0, y1 - y0) / gap)); for (let i = 0; i < n; i++) { const t = (i + 0.5 + (rand() - 0.5) * 0.7) / n; o.push([x0 + (x1 - x0) * t + (rand() - 0.5) * jitter, y0 + (y1 - y0) * t + (rand() - 0.5) * jitter]); } };
    const a = b.l / 2, c = b.w / 2; side(-a, -c, a, -c); side(a, -c, a, c); side(a, c, -a, c); side(-a, c, -a, -c); return o;
  };
  function hits(x0, y0, x1, y1, b, shrink) { // does the line from the radar cross this box?
    const c = Math.cos(b.h || 0), s = Math.sin(b.h || 0), f = (x, y) => [c * (x - b.x) + s * (y - b.y), -s * (x - b.x) + c * (y - b.y)];
    const p = f(x0, y0), q = f(x1, y1), half = [b.l / 2 - shrink, b.w / 2 - shrink]; let t0 = 0, t1 = 1;
    for (let k = 0; k < 2; k++) { const d = q[k] - p[k]; if (Math.abs(d) < 1e-9) { if (Math.abs(p[k]) > half[k]) return false; continue; } let a = (-half[k] - p[k]) / d, e = (half[k] - p[k]) / d; if (a > e) [a, e] = [e, a]; t0 = Math.max(t0, a); t1 = Math.min(t1, e); if (t0 > t1) return false; }
    return true;
  }
  const SCENARIOS = { loop: 'City block', truck: 'Truck crossing' };

  function makeWorld(scenario, cfg) {
    const rand = rng(cfg.seed * 104729 + 5), h = cfg.dt / 20, truth = [], vel = [], A = 70, B = 40;
    let pose = [0, 0, 0], v = scenario === 'loop' ? 8 : 7, s = 0; const perimeter = 2 * (A + B + 2 * CORNER);
    const frames = scenario === 'loop' ? 2000 : 130;
    for (let i = 0; i < frames; i++) {
      const k0 = scenario === 'loop' ? curvature(s, A, B) : 0;
      truth.push(pose.slice()); vel.push([v, 0, v * k0]);
      if (scenario === 'loop' && s >= perimeter) break;
      for (let j = 0; j < 20; j++) {
        let k = 0, target;
        if (scenario === 'loop') { k = curvature(s, A, B); const near = Math.max(k, curvature(s + 6, A, B), curvature(s + 12, A, B)); target = 8 * (1 - 0.4 * near / KMAX); }
        else { const t = i * cfg.dt + j * h; target = t > 2.5 && t < 8 ? 2 : 7; }
        const a = Math.max(-1.8, Math.min(1.8, (target - v) / h)); v += a * h; pose = mul(pose, exp([v * h, 0, v * h * k])); s += v * h;
      }
    }
    const boxes = [], posts = [], cars = [];
    if (scenario === 'loop') {
      const xs = truth.map(p => p[0]), ys = truth.map(p => p[1]), x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
      const row = (a, b, place) => { let u = a; while (u < b - 4) { const l = Math.min(b - u, 8 + rand() * 14), d = 6 + rand() * 6, set = rand() * 3; place(u + l / 2, l, d, set); u += l + (rand() < 0.4 ? 3 + rand() * 4 : 0.5); } };
      row(x0 - 12, x1 + 12, (u, l, d, e) => { boxes.push(box(u, y0 - 9 - e - d / 2, l, d)); });
      row(x0 - 12, x1 + 12, (u, l, d, e) => { boxes.push(box(u, y1 + 9 + e + d / 2, l, d)); });
      row(y0 - 6, y1 + 6, (u, l, d, e) => { boxes.push(box(x0 - 9 - e - d / 2, u, d, l)); });
      row(y0 - 6, y1 + 6, (u, l, d, e) => { boxes.push(box(x1 + 9 + e + d / 2, u, d, l)); });
      row(x0 + 14, x1 - 14, (u, l, d, e) => { boxes.push(box(u, y0 + 9 + e + d / 2, l, d)); boxes.push(box(u, y1 - 9 - e - d / 2, l, d)); });
      for (let i = 0; i < truth.length; i += 14) if (rand() < 0.7) { const q = apply(truth[i], 0, rand() < 0.5 ? 5.6 : -5.2); posts.push(q); }
      if (cfg.traffic) { // cars going the other way round, plus one driving ahead of us
        for (let k = 0; k < 7; k++) cars.push({ l: 4.5, w: 1.9, along: -(6 + rand() * 3), at: k * perimeter / 7 + rand() * 20, side: 3.4 });
        cars.push({ l: 4.5, w: 1.9, ahead: 13 });
      }
    } else {
      for (let x = -10; x < 90; x += 9 + rand() * 8) for (const side of [-1, 1]) { if (x > 22 && x < 44) continue; const l = 6 + rand() * 6, d = 8; boxes.push(box(x, side * (9 + rand() * 2 + d / 2), l, d)); }
      for (let x = 60; x < 140; x += 12) for (const side of [-1, 1]) boxes.push(box(x + 40, side * (10 + rand() * 3 + 4), 9, 8));
      for (let x = 5; x < 130; x += 11) for (const side of [-1, 1]) if (x < 26 || x > 42) posts.push([x + rand() * 3, side * 5.5]);
      cars.push({ l: 14, w: 2.6, x: 43, y: -34, h: Math.PI / 2, speed: 5.5, truck: true });
    }
    const scat = []; for (const b of boxes) for (const o of outline(b, 0.5, rand)) scat.push({ x: b.x + o[0], y: b.y + o[1], p: 0.35 + 0.5 * rand() });
    for (const q of posts) scat.push({ x: q[0], y: q[1], p: 0.9 });
    for (const c of cars) c.scat = outline(c, c.truck ? 0.25 : 0.7, rand, 0.05);
    // table of the driving line for cars that follow it
    const lane = []; { let q = [0, 0, 0]; if (scenario === 'loop') for (let u = 0; u < perimeter; u += 0.5) { lane.push(q); q = mul(q, exp([0.5, 0, 0.5 * curvature(u + 0.25, A, B)])); } }
    const onLane = u => { const f = ((u % perimeter) + perimeter) % perimeter / 0.5, i = Math.floor(f) % lane.length; return mul(lane[i], [(f - Math.floor(f)) * 0.5, 0, 0]); };
    let dist = 0; const sAt = truth.map((p, i) => i ? (dist += Math.hypot(p[0] - truth[i - 1][0], p[1] - truth[i - 1][1])) : 0);
    function carsAt(i) {
      const t = i * cfg.dt;
      return cars.map(c => {
        if (c.truck) return { c, x: c.x, y: c.y + c.speed * t, h: c.h, vx: 0, vy: c.speed, w: 0 };
        const u = c.ahead ? sAt[i] + c.ahead : c.at + c.along * t, q = onLane(u), sp = c.ahead ? vel[i][0] : c.along, k = curvature(u, A, B), off = c.ahead ? 0 : c.side, p = apply(q, 0, off), eff = sp * (1 - k * off);
        return { c, x: p[0], y: p[1], h: q[2], vx: Math.cos(q[2]) * eff, vy: Math.sin(q[2]) * eff, w: sp * k };
      });
    }
    const noise = rng(cfg.seed * 15485863 + 3), gr = rng(cfg.seed * 32452843 + 11), bias = cfg.gyroBias * gauss(gr);   // the gyro has its own random numbers
    function scan(i) {
      const P = truth[i], S = apply(P, cfg.lever, 0), vS = sensorVelocity(vel[i], cfg.lever), movers = carsAt(i), points = [];
      const blocks = boxes.filter(b => Math.hypot(b.x - S[0], b.y - S[1]) < cfg.range + 15).map(b => [b, 0.4]).concat(movers.map(m => [{ x: m.x, y: m.y, l: m.c.l, w: m.c.w, h: m.h }, 0.15]));
      const see = (x, y, p, wv, kind) => {
        const dx = x - S[0], dy = y - S[1], r = Math.hypot(dx, dy); if (r > cfg.range || r < 1) return;
        const az = wrap(Math.atan2(dy, dx) - P[2]); if (Math.abs(az) > cfg.fov || noise() > p * (1 - 0.5 * r / cfg.range)) return;
        for (const [b, m] of blocks) if (hits(S[0], S[1], x, y, b, m)) return;
        const c = Math.cos(P[2]), s = Math.sin(P[2]), tv = [c * wv[0] + s * wv[1], -s * wv[0] + c * wv[1]];   // target velocity in the vehicle frame
        const vd = predictDoppler(az, vS) + Math.cos(az) * tv[0] + Math.sin(az) * tv[1];
        push(r + cfg.sigR * gauss(noise), az + cfg.sigAz * gauss(noise), vd + cfg.sigV * gauss(noise), kind);
      };
      const push = (r, az, vd, kind) => points.push({ r, az, vd, x: cfg.lever + r * Math.cos(az), y: r * Math.sin(az), kind });
      for (const q of scat) see(q.x, q.y, q.p, [0, 0], 0);
      for (const m of movers) { const c = Math.cos(m.h), s = Math.sin(m.h); for (const o of m.c.scat) { const rx = c * o[0] - s * o[1], ry = s * o[0] + c * o[1]; see(m.x + rx, m.y + ry, 0.8, [m.vx - m.w * ry, m.vy + m.w * rx], 1); } }
      for (let k = 0; k < cfg.clutter; k++) push(2 + noise() * (cfg.range - 2), (noise() * 2 - 1) * cfg.fov, (noise() * 2 - 1) * 10, 2);
      return { points, movers, gyro: vel[i][2] + (bias + cfg.gyroNoise * gauss(gr)) * Math.PI / 180 };
    }
    return { scenario, truth, vel, boxes, posts, scat, scan, carsAt, frames: truth.length };
  }

  // ---------- scoring ----------
  function score(path, truth) { // error of each step, and how far off the final position is
    let t = 0, r = 0, n = 0; const all = [], alr = [];
    for (let i = 1; i < path.length; i++) { const e = mul(inv(mul(inv(truth[i - 1]), truth[i])), mul(inv(path[i - 1]), path[i])); const d = Math.hypot(e[0], e[1]), a = Math.abs(e[2]) * 180 / Math.PI; t += d; r += a; n++; all.push(d); alr.push(a); }
    const L = path.length - 1, off = path.map((p, i) => Math.hypot(p[0] - truth[i][0], p[1] - truth[i][1]));
    return { mean: off.reduce((s, x) => s + x, 0) / off.length, rpe: t / n, rpeDeg: r / n, rmse: Math.sqrt(all.reduce((s, x) => s + x * x, 0) / n), end: Math.hypot(path[L][0] - truth[L][0], path[L][1] - truth[L][1]), endDeg: Math.abs(wrap(path[L][2] - truth[L][2])) * 180 / Math.PI };
  }
  // Mean squared distance from each point of A to its nearest point in B, in m^2 (ACD); both ways summed is SCD
  function chamfer(A, B) { const cells = [1, 4, 16, 64, 512].map(c => new Grid(B, c)); let s = 0; for (const p of A) { for (const g of cells) { const m = g.nearest(p[0], p[1]); if (m) { s += m.d * m.d; break; } } } return s / A.length; }
  // Reflecting points the radar could have seen at least once
  function visibleReference(world, cfg) {
    const seen = new Set();
    for (let i = 0; i < world.frames; i += 5) { const P = world.truth[i], S = apply(P, cfg.lever, 0), bl = world.boxes.filter(b => Math.hypot(b.x - S[0], b.y - S[1]) < cfg.range + 15);
      for (const q of world.scat) { if (seen.has(q)) continue; const dx = q.x - S[0], dy = q.y - S[1]; if (Math.hypot(dx, dy) < cfg.range && Math.abs(wrap(Math.atan2(dy, dx) - P[2])) < cfg.fov && !bl.some(b => hits(S[0], S[1], q.x, q.y, b, 0.4))) seen.add(q); } }
    return [...seen].map(q => [q.x, q.y]);
  }
  return { DEFAULTS, METHODS, SCENARIOS, rng, wrap, mul, inv, apply, exp, log, solve3, sensorVelocity, predictDoppler, gmWeight, fitSensorVelocity, ransac, toVehicle, velocityFilter, forwardVote, optimiseGraph, LoopCloser, Grid, icp, Odometry, Mapper, makeWorld, score, chamfer, visibleReference };
});
