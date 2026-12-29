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
    view: 'clear',      // clear, fog or dark: affects the camera only
    camLever: 1.5, camFov: 45 * Math.PI / 180,   // m ahead of the vehicle origin; half-angle
    camDelay: 0,        // s, clock error: the picture was really taken this much later than its time stamp
    camMin: 8,          // fewest usable features; below this the camera is ignored
    camSeen: 8, camKeep: 60, poseJitter: 0.15, errFar: 0.4,   // pictures needed to place a feature; deg, allowance for our own heading error; m, radar distance to a feature
    // Balanced fusion weighs each reading by 1 / (typical error squared)
    errShape: 0.3, errDop: 0.08, errGyro: 1, errSlip: 0.05,   // m, m/s, deg/s, m/s
    biasGain: 0.02,     // share of each turn-rate disagreement blamed on gyro bias
    sky: 'gaps',        // open, gaps or none: when RTK positions are available
    rtkPos: 0.014, rtkDeg: 0.15,                 // m and deg, 1-sigma for a good RTK fix with two antennas
    rtkInsist: 2,       // s of steady disagreement after which RTK is believed again
    rtkBad: 1.5,        // m, error during the short spell of false fixes
    rtkWander: 0, wanderTime: 30,                // m and s: an RTK error that drifts slowly instead of changing at every fix
    rtkDelay: 0,        // s, clock error: the RTK position is this much older than its time stamp
    // Whole-drive solve: how often (scans), rounds, longest camera track piece (scans)
    solveEvery: 10, solveRounds: 5, liveRounds: 2, solveTrack: 20, maxAccel: 8, minVote: 8, errCoast: 0.3,   // m/s^2; points that must agree on a speed; m/s, error of a speed that is only carried over
    errSpeed: 0.02, errTurn: 0.5, errStart: 1e-5, rtkClock: 0.1, errRange: 1.5, speedJump: 0.5,   // m/s, deg/s, m (and rad), s, m, m/s. errStart: how well the starting pose is known. rtkClock: how large RTK's clock error may be
    seed: 1
  };
  const SKIES = { open: 'Clear sky', gaps: 'Blocked at times', none: 'No RTK' };
  // Seconds with no RTK, and seconds when it reports a wrong position without warning
  const RTK_PLAN = { loop: { gaps: [[10, 24], [30, 42]], bad: [27, 28.5] }, truck: { gaps: [[2, 10]], bad: [11, 11.5] } };
  // What each condition does to the simulated camera: reach (m), chance of finding a feature,
  // direction noise (deg), chance of losing a track and chance of a wrong match, per picture
  const VIEWS = {
    clear: { name: 'Clear day', reach: 45, find: 0.85, sig: 0.1, lose: 0.02, wrong: 0.02 },
    fog: { name: 'Fog', reach: 14, find: 0.5, sig: 0.25, lose: 0.15, wrong: 0.05 },
    dark: { name: 'Dark', reach: 25, find: 0.08, sig: 0.3, lose: 0.3, wrong: 0.15 }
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
  function icp(pts, grid, T0, cfg, gamma, extra) {
    let T = T0.slice(), it = 0;
    const L = cfg.lever, dt = cfg.dt, wShape = cfg.wShape || 1 - gamma, wDop = cfg.wDop || gamma;
    for (; it < 30; it++) {
      const H = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], g = [0, 0, 0]; let used = 0;
      const add = (J, r, w) => { for (let a = 0; a < 3; a++) { g[a] += w * J[a] * r; for (let b = 0; b < 3; b++) H[a][b] += w * J[a] * J[b]; } };
      const vS = sensorVelocity(log(T).map(u => u / dt), L);
      for (const p of pts) {
        const [x, y] = apply(T, p.x, p.y), m = grid.nearest(x, y);
        if (m) { used++; const w = wShape * gmWeight(m.d, cfg.kt); add([1, 0, -y], m.p[0] - x, w); add([0, 1, x], m.p[1] - y, w); }   // Eq. 1, 2
        if (wDop > 0) { const r = p.vd - predictDoppler(p.az, vS), c = Math.cos(p.az), s = Math.sin(p.az); add([-c / dt, -s / dt, -s * L / dt], r, wDop * gmWeight(r, cfg.kv)); }   // Eq. 4, 5
      }
      if (extra) extra(T, add);   // camera rows, when there are any
      if (used < 5) return null;
      const step = solve3(H, g); if (!step) return null;
      T = mul(exp(step), T);
      if (Math.hypot(step[0], step[1]) < 1e-4 && Math.abs(step[2]) < 1e-5) break;
    }
    return { T, iterations: it + 1 };
  }

  // ---------- gyroscope: not in the ICRA 2024 paper ----------
  // The gyro gives the turn rate, so each point alone suggests a forward speed. The most popular one wins.
  // near, when given, is [speed, limit]: only speeds that close are allowed.
  function forwardVote(pts, w, cfg, near) {
    const vy = w * cfg.lever; let best = [];
    for (const p of pts) {
      const c = Math.cos(p.az); if (c < 0.3) continue;
      const v = -(p.vd + Math.sin(p.az) * vy) / c; if (near && Math.abs(v - near[0]) > near[1]) continue; const inl = pts.filter(o => Math.abs(o.vd - predictDoppler(o.az, [v, vy])) < cfg.ransacTol);
      if (inl.length > best.length) best = inl;
    }
    if (best.length < 3) return null;
    let a = 0, b = 0; for (const p of best) { const c = Math.cos(p.az); a += c * c; b -= c * (p.vd + Math.sin(p.az) * vy); }
    return { v: b / a, inliers: best };
  }

  // ---------- camera: not in the ICRA 2024 paper ----------
  // Where do the lines of sight to one feature cross? rays: [x, y, direction, weight, distance, its weight]. Least squares on
  // the sideways miss distance, plus any radar distances (last two entries). Returns the point, and the inverse matrix that gives its uncertainty.
  function crossRays(rays) {
    let a = 0, b = 0, d = 0, e = 0, f = 0;
    const row = (nx, ny, m, w) => { a += w * nx * nx; b += w * nx * ny; d += w * ny * ny; e += w * nx * m; f += w * ny * m; };
    for (const [x, y, h, w, far, wf] of rays) { const c = Math.cos(h), s = Math.sin(h); row(-s, c, -s * x + c * y, w); if (far && w) row(c, s, c * x + s * y + far, wf); }   // sideways miss, then distance
    const det = a * d - b * b; if (det < 1e-9 * (a + d) * (a + d)) return null;
    return { x: (d * e - b * f) / det, y: (a * f - b * e) / det, C: [d / det, -b / det, a / det] };
  }
  // Direction of a point (given in the previous vehicle frame) as the camera sees it after move T, with slopes
  function bearing(T, q, lever) {
    const c = Math.cos(T[2]), s = Math.sin(T[2]), dx = q[0] - T[0], dy = q[1] - T[1], x = c * dx + s * dy - lever, y = -s * dx + c * dy, r2 = x * x + y * y, gx = -y / r2, gy = x / r2;
    const px = gx * c - gy * s, py = gx * s + gy * c;   // slope with respect to the point
    return { az: Math.atan2(y, x), r: Math.sqrt(r2), J: [-px, -py, px * q[1] - py * q[0]] };
  }
  // Radar points in the same direction give the distance the camera cannot measure (0 when there is none to trust)
  function radarDistance(radar, cfg) {
    const dirs = radar.map(p => [Math.atan2(p.y, p.x - cfg.camLever), Math.hypot(p.x - cfg.camLever, p.y)]);
    return az => { const n = dirs.filter(q => Math.abs(q[0] - az) < 0.02).map(q => q[1]); if (!n.length || Math.max(...n) - Math.min(...n) > 1.5) return 0; return n.reduce((a, b) => a + b, 0) / n.length; };
  }
  // The camera cannot tell that a feature is on the car ahead, but Doppler can. Positive: most radar points in that direction are moving.
  function movingVotes(points, inliers, cfg) {
    const fixed = new Set(inliers), dirs = points.map(p => [Math.atan2(p.y, p.x - cfg.camLever), fixed.has(p) ? -1 : 1]);
    return az => dirs.reduce((s, q) => s + (Math.abs(q[0] - az) < 0.02 ? q[1] : 0), 0);
  }
  class CameraTracker {
    constructor(cfg) { this.cfg = cfg; this.tracks = new Map(); this.sig = Math.hypot(VIEWS[cfg.view].sig, cfg.poseJitter) * Math.PI / 180; }
    // Features seen often enough, from far enough apart, to be placed. Positions are in the previous vehicle frame.
    ready(camera, path) {
      const out = [], back = inv(path[path.length - 1]);
      for (const m of camera) {
        const t = this.tracks.get(m.id); if (!t || t.length < this.cfg.camSeen) continue;
        const line = t.map(([f, az, far]) => { const P = path[f], S = apply(P, this.cfg.camLever, 0); return [S[0], S[1], P[2] + az, 1, far, 1 / this.cfg.errFar ** 2]; });
        if (line.filter(l => l[4]).length < 3) continue;   // no trustworthy distance from radar yet
        let p = crossRays(line); if (!p) continue;
        for (const l of line) l[3] = 1 / (this.sig * Math.max(2, Math.hypot(p.x - l[0], p.y - l[1]))) ** 2;
        for (let again = 0; again < 2 && p; again++) { p = crossRays(line); if (p) for (const l of line) if (l[3] * (-Math.sin(l[2]) * (p.x - l[0]) + Math.cos(l[2]) * (p.y - l[1])) ** 2 > 16) l[3] = 0; }   // drop single bad sightings
        const good = line.filter(l => l[3] > 0).length; if (!p || good < this.cfg.camSeen || good < 0.7 * line.length) continue;
        const L = line[line.length - 1], ux = Math.cos(L[2]), uy = Math.sin(L[2]), far = (p.x - L[0]) * ux + (p.y - L[1]) * uy, [a, b, d] = p.C;
        const depth = Math.sqrt(a * ux * ux + 2 * b * ux * uy + d * uy * uy); if (far < 2 || far > 80 || depth > 0.25 * far) continue;
        // a feature on something moving does not fit a single crossing point
        const miss = Math.sqrt(line.reduce((q, l) => q + l[3] * (-Math.sin(l[2]) * (p.x - l[0]) + Math.cos(l[2]) * (p.y - l[1])) ** 2, 0) / (good - 2)); if (miss > 2) continue;
        const side = Math.sqrt(a * uy * uy - 2 * b * ux * uy + d * ux * ux) / far;
        out.push({ m, q: apply(back, p.x, p.y), sig: Math.hypot(this.sig, side), world: [p.x, p.y] });
      }
      return out;
    }
    remember(camera, frame, radar) {
      const distance = radarDistance(radar, this.cfg);
      for (const m of camera) { let t = this.tracks.get(m.id); if (!t) this.tracks.set(m.id, t = []); t.push([frame, m.az, distance(m.az)]); if (t.length > this.cfg.camKeep) t.shift(); }
      for (const [id, t] of this.tracks) if (frame - t[t.length - 1][0] > 3) this.tracks.delete(id);
    }
  }
  const cameraRows = (use, cfg) => (T, add) => { for (const u of use) { const b = bearing(T, u.q, cfg.camLever), e = wrap(u.m.az - b.az); add(b.J, e, 1 / (u.sig * u.sig) * gmWeight(e, 3 * u.sig)); } };

  // ---------- RTK: a separate sensor that ties the path to the map ----------
  // Camera, radar and IMU keep their own smooth path. RTK only moves that whole path to fit the map.
  // sp and st are how unsure we are of position (m) and heading (rad); gain = ours^2 / (ours^2 + RTK's^2).
  class MapAnchor {
    constructor(cfg) { this.cfg = cfg; this.G = [0, 0, 0]; this.sp = 0.01; this.st = 0.001; this.used = false; this.refused = false; this.no = 0; }
    step(odo, moved, rtk) {
      const c = this.cfg; this.sp = Math.hypot(this.sp + moved * this.st, 0.01); this.st = Math.hypot(this.st, 0.05 * Math.PI / 180); this.used = this.refused = false;
      let p = mul(this.G, odo); if (!rtk) return p;
      const rt = c.rtkDeg * Math.PI / 180, ex = rtk[0] - p[0], ey = rtk[1] - p[1], et = wrap(rtk[2] - p[2]);
      if (Math.hypot(ex, ey) > 4 * Math.hypot(this.sp, c.rtkPos) + 0.05 || Math.abs(et) > 4 * Math.hypot(this.st, rt)) {
        this.refused = true; if (++this.no < c.rtkInsist / c.dt) return p;   // too far from what we expect: do not believe it yet
        this.sp = Math.max(this.sp, Math.hypot(ex, ey)); this.st = Math.max(this.st, Math.abs(et)); this.refused = false;   // it has insisted for long enough: we must be the one who is wrong
      }
      this.no = 0;
      const kp = this.sp ** 2 / (this.sp ** 2 + c.rtkPos ** 2), kt = this.st ** 2 / (this.st ** 2 + rt ** 2);
      p = [p[0] + kp * ex, p[1] + kp * ey, wrap(p[2] + kt * et)]; this.sp *= Math.sqrt(1 - kp); this.st *= Math.sqrt(1 - kt);
      this.G = mul(p, inv(odo)); this.used = true; return p;
    }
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
    constructor(cfg) { this.cfg = cfg; this.keys = []; this.links = []; this.scans = []; this.dist = []; this.closed = []; this.path = null; this.looks = []; }
    patch(from, to, base) { const b = inv(this.path[base]), o = []; for (let f = Math.max(0, from); f <= Math.min(to, this.scans.length - 1); f++) { const T = mul(b, this.path[f]); for (const p of this.scans[f]) o.push(apply(T, p[0], p[1])); } return o; }
    // `path` is the odometry path so far. Returns a corrected path when a loop is closed, else null.
    // `looks` (camera methods only) lists the features recognised by appearance in this picture.
    step(path, inliers, looks) {
      const c = this.cfg, f = path.length - 1, D = this.dist; this.path = path; this.scans.push(inliers.map(p => [p.x, p.y]));
      D.push(f ? D[f - 1] + Math.hypot(path[f][0] - path[f - 1][0], path[f][1] - path[f - 1][1]) : 0);
      const K = this.keys; if (f && D[f] - D[K[K.length - 1]] < c.keyEvery) return null;
      K.push(f); this.looks.push(new Set(looks || [])); const k = K.length - 1; if (!k) return null;
      this.links.push({ i: k - 1, j: k, Z: mul(inv(path[K[k - 1]]), path[f]), w: weights(0.05, 0.3) });
      let near = -1, d = c.loopNear; for (let i = 0; i < k; i++) { if (D[f] - D[K[i]] < c.loopGap) break; const q = path[K[i]], e = Math.hypot(q[0] - path[f][0], q[1] - path[f][1]); if (e < d && Math.abs(wrap(q[2] - path[f][2])) < 0.5) { d = e; near = i; } }
      let sight = false;
      if (looks && looks.length >= 20) { // the camera can recognise a place however far the path has drifted
        let most = 0.3; for (let i = 0; i < k; i++) { if (D[f] - D[K[i]] < c.loopGap) break; const S = this.looks[i], n = looks.filter(q => S.has(q)).length / Math.min(looks.length, S.size || 1e9); if (S.size >= 20 && n > most) { most = n; near = i; sight = true; } }
      }
      if (near < 0) return null;
      const old = this.patch(K[near] - 10, K[near] + 15, K[near]), now = this.patch(f - 9, f, f).map(p => ({ x: p[0], y: p[1] })); if (now.length < 100) return null;
      let T = sight ? [0, 0, 0] : mul(inv(path[K[near]]), path[f]);   // recognised by sight: start from the same spot
      for (const [cell, kt] of [[5, 2], [2, 0.5]]) { const m = icp(now, new Grid(old, cell), T, { ...c, kt }, 0); if (!m) return null; T = m.T; }
      const g = new Grid(old, 0.5), share = now.filter(p => g.nearest(...apply(T, p.x, p.y))).length / now.length;
      if (share < c.loopShare) return null;
      this.links.push({ i: near, j: k, Z: T, w: weights(0.1, 0.3) }); this.closed.push({ from: K[near], to: f, share, sight });
      const X = optimiseGraph(K.map(q => path[q]), this.links); if (!X) return null;
      const out = []; for (let q = 0, a = 0; q < path.length; q++) { while (a + 1 < K.length && K[a + 1] <= q) a++; out.push(mul(X[a], mul(inv(path[K[a]]), path[q]))); }
      return this.path = out;
    }
  }

  // ---------- whole-drive solve: not in the ICRA 2024 paper ----------
  // Adjusts every pose of the drive at once so that all readings fit as well as possible. RTK from both sides of a gap
  // then repairs the path inside it. It also finds three hidden errors:
  // the gyro's steady error, the camera's clock error and RTK's clock error.
  // log, one entry per scan: { v: forward speed from Doppler, sure: false if only carried over, gyro, rtk, camera: [{ id, az, far, moving }] }.
  // far: radar distance in that direction, 0 if none. moving: radar points there whose Doppler does not fit a fixed object, minus those that do.
  // A car cannot jump in speed: a reading far from the middle value of its 7 neighbours is replaced by that value.
  function steadySpeed(v, jump) { return v.map((x, i) => { const q = v.slice(Math.max(0, i - 3), i + 4).sort((a, b) => a - b), m = q[q.length >> 1]; return Math.abs(x - m) > jump ? m : x; }); }
  // rounds: the live solves start from an almost solved path, so they skip the first, loosest ones
  // hidden: where to start looking for the hidden errors, from the solve before.
  function solveDrive(path, log, c, rounds = c.solveRounds, hidden = [0, 0, 0]) {
    const N = path.length, n = 3 * N, dt = c.dt, D = Math.PI / 180, X = path.map(p => p.slice()), v = steadySpeed(log.map(l => l.v), c.speedJump), hid = hidden.slice();   // gyro bias (rad/s), camera delay (s), RTK delay (s)
    const ws = 1 / (c.errSlip * dt) ** 2, wt = 1 / (c.errTurn * D * dt) ** 2, sp = Math.max(c.rtkPos, 0.005), st = Math.max(c.rtkDeg, 0.05) * D, sc = Math.hypot(VIEWS[c.view].sig, 0.03) * D, wr = 1 / c.errRange ** 2;
    // Long camera tracks are cut into pieces so that only nearby poses are linked
    const open = new Map(), pieces = [], T = c.solveTrack, B = 3 * T + 3;
    log.forEach((l, i) => { for (const m of l.camera) { let t = open.get(m.id); if (!t || i - t[0][0] >= T) { open.set(m.id, t = []); pieces.push(t); } t.push([i, m.az, m.far, m.moving]); } });
    const tracks = pieces.filter(t => t.reduce((a, q) => a + q[3], 0) <= 0 && t.length >= 6 && t.filter(q => q[2]).length >= 2);
    let share = 1;   // of RTK fixes that agree with the path
    for (let round = Math.max(0, c.solveRounds - rounds), first = round; round < c.solveRounds; round++) {
      // Normal equations: A holds the poses (each linked only to its neighbours), h and C the three hidden errors
      const A = new Float64Array(n * B), g = new Float64Array(n), h = hid.map(() => new Float64Array(n)), C = [1 / D ** 2, 1 / 0.05 ** 2, 1 / c.rtkClock ** 2], q = hid.map((x, k) => -x * C[k]); let fixes = 0, agree = 0;
      const add = (at, J, e, w, k, Jk) => {
        for (let a = 0; a < at.length; a++) { const i = at[a], wa = w * J[a]; g[i] -= wa * e; if (Jk) h[k][i] += wa * Jk; for (let b = 0; b < at.length; b++) if (at[b] <= i) A[i * B + i - at[b]] += wa * J[b]; }
        if (Jk) { C[k] += w * Jk * Jk; q[k] -= w * Jk * e; }
      };
      for (let k = 0; k < 3; k++) add([k], [1], k < 2 ? X[0][k] - path[0][k] : wrap(X[0][2] - path[0][2]), 1 / c.errStart ** 2);   // where the drive starts
      for (let i = 1; i < N; i++) { // speed, no sideways slip, and turn rate, each averaged over the step
        const p = X[i - 1], o = X[i], turn = wrap(o[2] - p[2]), m = p[2] + turn / 2, co = Math.cos(m), si = Math.sin(m), dx = o[0] - p[0], dy = o[1] - p[1], ahead = co * dx + si * dy, side = co * dy - si * dx, at = [3 * i - 3, 3 * i - 2, 3 * i - 1, 3 * i, 3 * i + 1, 3 * i + 2];
        add(at, [-co, -si, side / 2, co, si, side / 2], ahead - (v[i - 1] + v[i]) / 2 * dt * (1 - turn * turn / 24), 1 / ((log[i].sure && log[i - 1].sure ? c.errSpeed : c.errCoast) * dt) ** 2);
        add(at, [si, -co, -ahead / 2, -si, co, -ahead / 2], side, ws);
        add([at[2], at[5]], [-1, 1], turn - ((log[i - 1].gyro + log[i].gyro) / 2 - hid[0]) * dt, wt, 0, dt);
        const z = log[i].rtk; if (!z) continue;
        // Compare the fix with where the car was when it was really measured
        const late = hid[2], u = [v[i] + (v[i - 1] - v[i]) * late / (2 * dt), 0, log[i].gyro - hid[0]], P = mul(o, exp(u.map(x => -x * late))), ex = P[0] - z[0], ey = P[1] - z[1], et = wrap(P[2] - z[2]);
        const f = gmWeight(Math.hypot(ex, ey), [56, 56, 28, 12, 5.6][Math.min(round, 4)] * sp), w = f / (sp * sp); fixes++; if (f > 0.25) agree++;   // a false fix fits nothing else, so it loses its say as the limit tightens
        add([at[3], at[5]], [1, o[1] - P[1]], ex, w, 2, -u[0] * Math.cos(P[2])); add([at[4], at[5]], [1, P[0] - o[0]], ey, w, 2, -u[0] * Math.sin(P[2])); add([at[5]], [1], et, gmWeight(et, 4 * st) / (st * st), 2, -u[2]);
      }
      const shot = X.map((x, f) => { const u = [v[f], 0, log[f].gyro - hid[0]], P = mul(x, exp(u.map(k => k * hid[1]))), co = Math.cos(P[2]), si = Math.sin(P[2]); return { x: P[0] + c.camLever * co, y: P[1] + c.camLever * si, h: P[2], co, si, u }; });   // where the camera was when each picture was really taken
      for (const t of tracks) {
        const ray = t.map(([f, az, far]) => { const S = shot[f]; return [S.x, S.y, S.h + az, 1, far && far - S.u[0] * hid[1] * Math.cos(az), wr]; });
        const gap = (l, p) => { const r = Math.max(2, Math.hypot(p.x - l[0], p.y - l[1])); return [(Math.cos(l[2]) * (p.y - l[1]) - Math.sin(l[2]) * (p.x - l[0])) / r, r]; };
        let p = crossRays(ray); for (let k = round > first ? 2 : 0; k < 4 && p; k++) { for (const l of ray) { const [e, r] = gap(l, p); l[3] = gmWeight(e, 3 * sc) / (sc * r) ** 2; l[5] = gmWeight(l[4] ? r - l[4] : 0, 2) * wr / Math.sqrt(ray.length); } p = crossRays(ray); }
        if (!p) continue; const good = ray.filter(l => gmWeight(gap(l, p)[0], 3 * sc) > 0.5).length; if (good < 5 || good < 0.7 * ray.length) continue;   // a moving feature does not fit one point
        // The feature's own position is unknown too. It is solved for and removed, which links the poses that saw it.
        let a = 0, b = 0, d = 0, e1 = 0, e2 = 0, k1 = 0, k2 = 0; const m = 3 * t.length, Qx = new Float64Array(m), Qy = new Float64Array(m);   // links from each pose to the feature
        ray.forEach((l, k) => {
          const f = t[k][0], dx = p.x - l[0], dy = p.y - l[1], r2 = dx * dx + dy * dy, r = Math.sqrt(r2), { co, si, u } = shot[f], lx = -c.camLever * si, ly = c.camLever * co;
          const row = (gx, gy, turn, e, w, Jk) => { const J = [-gx, -gy, turn - gx * lx - gy * ly]; add([3 * f, 3 * f + 1, 3 * f + 2], J, e, w, 1, Jk); a += w * gx * gx; b += w * gx * gy; d += w * gy * gy; e1 += w * gx * e; e2 += w * gy * e; if (Jk) { k1 += w * gx * Jk; k2 += w * gy * Jk; } for (let j = 0; j < 3; j++) { Qx[3 * k + j] += w * J[j] * gx; Qy[3 * k + j] += w * J[j] * gy; } };
          const e = wrap(Math.atan2(dy, dx) - l[2]), gx = -dy / r2, gy = dx / r2;
          row(gx, gy, -1, e, gmWeight(e, 3 * sc) / (sc * sc), -(gx * co + gy * si) * u[0] + (-1 - gx * lx - gy * ly) * u[2]);   // direction
          if (l[4]) row(dx / r, dy / r, 0, r - l[4], l[5]);   // distance from radar
        });
        const det = a * d - b * b, ia = d / det, ib = -b / det, id = a / det; C[1] -= k1 * (ia * k1 + ib * k2) + k2 * (ib * k1 + id * k2); q[1] += k1 * (ia * e1 + ib * e2) + k2 * (ib * e1 + id * e2);
        for (let r = 0; r < m; r++) {
          const i = 3 * t[(r / 3) | 0][0] + r % 3, m1 = Qx[r] * ia + Qy[r] * ib, m2 = Qx[r] * ib + Qy[r] * id; g[i] += m1 * e1 + m2 * e2; h[1][i] -= m1 * k1 + m2 * k2;
          for (let o = 0; o <= r; o += 3) { const z = i * B + i - 3 * t[o / 3][0]; for (let k = 0; k < 3 && o + k <= r; k++) A[z - k] -= m1 * Qx[o + k] + m2 * Qy[o + k]; }
        }
      }
      for (let i = 0; i < n; i++) { const lo = Math.max(0, i - B + 1), I = i * B + i; for (let j = lo; j <= i; j++) { const J = j * B + j; let t = A[I - j]; for (let k = lo; k < j; k++) t -= A[I - k] * A[J - k]; if (i > j) A[I - j] = t / A[J - j]; else if (t > 0) A[I - i] = Math.sqrt(t); else return null; } }   // Cholesky
      const solve = r => { r = r.slice(); for (let i = 0; i < n; i++) { let t = r[i]; for (let k = Math.max(0, i - B + 1); k < i; k++) t -= A[i * B + i - k] * r[k]; r[i] = t / A[i * B]; } for (let i = n - 1; i >= 0; i--) { let t = r[i]; for (let k = i + 1; k < Math.min(n, i + B); k++) t -= A[k * B + k - i] * r[k]; r[i] = t / A[i * B]; } return r; };
      const y = solve(g), z = h.map(solve), dot = (a, b) => { let t = 0; for (let i = 0; i < n; i++) t += a[i] * b[i]; return t; };
      const fix = solve3(h.map((a, i) => z.map((b, j) => (i === j ? C[i] : 0) - dot(a, b))), h.map((a, i) => q[i] - dot(a, y))); if (!fix) return null;
      for (const k of [0, 1, 2]) hid[k] += fix[k]; share = fixes ? agree / fixes : 1; let big = 0; for (let i = 0; i < n; i++) { const step = y[i] - z[0][i] * fix[0] - z[1][i] * fix[1] - z[2][i] * fix[2]; X[(i / 3) | 0][i % 3] += step; big = Math.max(big, Math.abs(step)); }
      if (round > 4 && big < 1e-4) break;
    }
    for (const p of X) p[2] = wrap(p[2]);
    return { path: X, bias: hid[0], delay: hid[1], rtkDelay: hid[2], share };
  }

  // ---------- the methods being compared ----------
  const METHODS = [
    { id: 'icp', name: 'Plain ICP', note: 'Matches shapes only; ignores Doppler' },
    { id: 'kellner', name: 'Doppler only', note: 'RANSAC and least squares on one scan (Kellner et al.)' },
    { id: 'filter', name: 'Velocity filter', note: 'Drops points that disagree with the last motion, then Doppler only' },
    { id: 'radar', name: 'Radar ICP', note: 'Shapes and Doppler together' },
    { id: 'both', name: 'Radar ICP + filter', note: 'Our combination of the paper’s two ideas' },
    { id: 'gyro', name: 'Gyro + radar ICP', note: 'A gyroscope gives the turn rate; Doppler finds only the forward speed' },
    { id: 'loop', name: 'Gyro + radar ICP + loop', note: 'Also corrects the whole path on returning to a known place' },
    { id: 'bal', name: 'Radar + IMU, balanced', note: 'Weighs each sensor by its accuracy and learns the gyro’s steady error' },
    { id: 'cam', name: 'Camera + radar + IMU', note: 'Adds the directions of tracked image features; ignored when too few are usable' },
    { id: 'camloop', name: 'Camera + radar + IMU + loop', note: 'Also recognizes a known place by sight, then checks it with radar' },
    { id: 'rtk', name: 'RTK alone', note: 'Follows RTK positions; keeps going straight on when the signal is lost' },
    { id: 'all', name: 'Camera + radar + IMU + RTK', note: 'RTK ties the path to the map; the other three carry it through the gaps' },
    { id: 'fix', name: 'All four, whole drive solved', note: 'Solves all poses together once a second, so RTK after a gap also repairs the path inside it' }
  ];
  class Odometry {
    constructor(id, cfg, start) { this.id = id; this.cfg = cfg; this.pose = start.slice(); this.v = null; this.n = 0; this.scans = []; this.path = [start.slice()]; this.rand = rng(cfg.seed * 7919 + 17); this.closer = id === 'loop' || id === 'camloop' ? new LoopCloser(cfg) : null; this.bal = ['bal', 'cam', 'camloop', 'all'].includes(id); this.bias = 0; this.cam = id === 'cam' || id === 'camloop' || id === 'all' ? new CameraTracker(cfg) : null;
      if (id === 'fix') { this.log = []; this.live = [start.slice()]; this.delay = this.rtkDelay = this.share = this.still = 0; }
      if (id === 'all') { this.inner = new Odometry('cam', cfg, start); this.anchor = new MapAnchor(cfg); } }
    // Solve again from all readings so far. The pose at this moment (live) can still move later, when more readings arrive.
    // The quick live solve only works near the answer. When many RTK fixes disagree, all rounds are used.
    settle(rounds) { const r = solveDrive(this.path, this.log, this.cfg, this.share > 0.8 ? rounds : undefined, [this.bias, this.delay, this.rtkDelay]); if (!r) return false; this.path = r.path; this.bias = r.bias; this.delay = r.delay; this.rtkDelay = r.rtkDelay; this.share = r.share; this.pose = r.path[r.path.length - 1].slice(); return true; }
    // What the forward speed can be now, as [speed, limit]: from recent RTK fixes, else from the last speed and the hardest braking
    speedLimit(rtk) {
      const c = this.cfg, L = this.log, s = []; for (let i = L.length - 1, z = rtk; i >= 0 && z && L[i].rtk && s.length < 7; z = L[i--].rtk) s.push((Math.cos(z[2]) * (z[0] - L[i].rtk[0]) + Math.sin(z[2]) * (z[1] - L[i].rtk[1])) / c.dt);
      if (s.length) return [s.sort((a, b) => a - b)[s.length >> 1], 0.8];   // the middle value ignores the jump at the start of a false fix
      return L.length ? [L[L.length - 1].v, c.maxAccel * c.dt * (1 + this.still)] : null;
    }
    step(scan) {
      if (this.id === 'fix') {
        const c = this.cfg, old = this.log[this.log.length - 1], near = this.speedLimit(scan.rtk), vote = forwardVote(scan.points, scan.gyro - this.bias, c, near), f = vote && vote.inliers.length >= c.minVote ? vote : null, inliers = f ? f.inliers : [], far = radarDistance(inliers, c), moving = movingVotes(scan.points, inliers, c); this.still = f ? 0 : this.still + 1;
        const now = { v: f ? f.v : near ? near[0] : 0, sure: !!f, gyro: scan.gyro, rtk: scan.rtk, camera: scan.camera.map(m => ({ id: m.id, az: m.az, far: far(m.az), moving: moving(m.az) })) }; this.log.push(now); let corrected = false;
        if (this.n++) { this.v = [(old.v + now.v) / 2, 0, (old.gyro + now.gyro) / 2 - this.bias]; this.pose = mul(this.pose, exp(this.v.map(u => u * c.dt))); this.path.push(this.pose.slice()); if (this.n % c.solveEvery === 0) corrected = this.settle(c.liveRounds); this.live.push(this.pose.slice()); }
        return this.last = { kept: scan.points, inliers, status: f ? 'ok' : 'coasting', vS: [now.v, (scan.gyro - this.bias) * c.lever], iterations: 0, corrected, camera: scan.camera.filter((m, k) => now.camera[k].far).map(m => ({ m })), rtk: !!scan.rtk };
      }
      if (this.id === 'all') { // the three-sensor path runs untouched inside; RTK places it on the map
        const o = this.inner, last = o.step(scan); if (this.n++) { const T = mul(inv(o.path[o.path.length - 2]), o.pose); this.pose = this.anchor.step(o.pose, Math.hypot(T[0], T[1]), scan.rtk); this.path.push(this.pose.slice()); }
        this.v = o.v; return this.last = { ...last, rtk: this.anchor.used, refused: this.anchor.refused };
      }
      if (this.id === 'rtk') {
        if (this.n++) { const old = this.path; this.pose = scan.rtk ? scan.rtk.slice() : mul(this.pose, exp((this.v || [0, 0, 0]).map(u => u * this.cfg.dt))); old.push(this.pose.slice());
          if (scan.rtk && old.length > 5) { const m = log(mul(inv(old[old.length - 6]), this.pose)).map(u => u / (5 * this.cfg.dt)); this.v = [m[0], 0, m[2]]; } else if (scan.rtk) this.v = log(mul(inv(old[old.length - 2]), this.pose)).map(u => u / this.cfg.dt); }
        return this.last = { kept: [], inliers: [], status: scan.rtk ? 'ok' : 'coasting', vS: null, iterations: 0, corrected: false, camera: [], rtk: !!scan.rtk };
      }
      const c = this.cfg, id = this.id, pts = scan.points; let T, kept = pts, inliers = pts, status = 'ok', vS = null, iterations = 0;
      const guess = exp((this.v || [0, 0, 0]).map(u => u * c.dt));          // Eq. 8: carry on as before
      if ((id === 'filter' || id === 'both') && this.v && this.n > 1) kept = velocityFilter(pts, this.v, c);
      let fit = null; const gyro = id === 'gyro' || id === 'loop' || this.bal;
      const seen = this.cam && this.n ? this.cam.ready(scan.camera, this.path) : [], camera = seen.length >= c.camMin ? seen : [];
      if (gyro) {
        const w = scan.gyro - this.bias; fit = forwardVote(pts, w, c); const v = fit ? fit.v : this.v ? this.v[0] : 0;
        inliers = fit ? fit.inliers : []; vS = [v, w * c.lever]; T = exp([v * c.dt, 0, w * c.dt]); if (!fit) status = 'coasting';
      } else if (id !== 'icp') {
        fit = ransac(kept, c, this.rand);
        if (fit) { vS = fit.vS; inliers = fit.inliers; T = exp(toVehicle(vS, c.lever).map(u => u * c.dt)); }
        else { inliers = []; T = guess; status = 'coasting'; }
      }
      if (id === 'icp' || id === 'radar' || id === 'both' || gyro) {
        const use = id === 'icp' ? pts : inliers, start = T || guess;
        if (this.scans.length) {
          const back = inv(this.pose), sub = []; for (const s of this.scans) for (const p of s) sub.push(apply(back, p[0], p[1]));
          let r;
          if (this.bal) {
            const w = scan.gyro - this.bias, sg = c.errGyro * Math.PI / 180 * c.dt, eye = camera.length ? cameraRows(camera, c) : null;
            r = icp(use, new Grid(sub, c.match), start, { ...c, wShape: 1 / c.errShape ** 2, wDop: 1 / c.errDop ** 2 }, c.gamma, (T, add) => { add([0, 0, 1], w * c.dt - T[2], 1 / (sg * sg)); add([0, 1, T[0] / 2], T[2] * T[0] / 2 - T[1], 1 / (c.errSlip * c.dt) ** 2);   // gyro row, and wheels do not slide sideways
              if (eye) eye(T, add); });
            if (r) this.bias += c.biasGain * (w - r.T[2] / c.dt);
          } else r = icp(use, new Grid(sub, c.match), start, c, id === 'icp' ? 0 : c.gamma);
          if (r) { T = r.T; iterations = r.iterations; } else { T = start; status = 'coasting'; }
        } else T = start;
        const pose = this.n ? mul(this.pose, T) : this.pose; this.scans.push(use.map(p => apply(pose, p.x, p.y))); if (this.scans.length > c.submap) this.scans.shift();
      }
      // The first scan fixes the starting pose; it has no earlier scan to move from.
      if (this.n) { this.pose = mul(this.pose, T); this.v = log(T).map(u => u / c.dt); this.path.push(this.pose.slice()); }
      if (this.cam) this.cam.remember(scan.camera, this.n, inliers);
      this.n++; let corrected = false;
      if (this.closer) {
        const p = this.closer.step(this.path, inliers, this.cam && scan.camera.map(m => m.look));
        if (p) { const now = p[p.length - 1], move = mul(now, inv(this.pose)); this.scans = this.scans.map(s => s.map(q => apply(move, q[0], q[1]))); this.path = p; this.pose = now.slice(); corrected = true; }
      }
      this.last = { kept, inliers, status, vS, iterations, corrected, camera };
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
    // Camera: corners and marks on walls, posts and vehicles. It reports directions only, never distance.
    const cr = rng(cfg.seed * 49979687 + 7), V = VIEWS[cfg.view], marks = [], track = new Map(); let nextId = 1;
    for (const b of boxes) for (const o of outline(b, 1.0, cr, 0.05)) marks.push([b.x + o[0], b.y + o[1]]);
    for (const q of posts) marks.push(q);
    const carMarks = cars.map(c => outline(c, 0.6, cr, 0.05));
    function picture(i, movers, blocks) {
      const P = mul(truth[i], exp(vel[i].map(u => u * cfg.camDelay))), S = apply(P, cfg.camLever, 0), out = [];
      const look = (x, y, k) => {
        const dx = x - S[0], dy = y - S[1], r = Math.hypot(dx, dy); if (r < 1.5 || r > V.reach) return; const az = wrap(Math.atan2(dy, dx) - P[2]); if (Math.abs(az) > cfg.camFov) return;
        if (cr() > (track.has(k) ? Math.sqrt(V.find) : V.find * 0.5)) return; for (const [b, m] of blocks) if (hits(S[0], S[1], x, y, b, m)) return;
        let t = track.get(k); if (!t || cr() < V.lose) track.set(k, t = { id: nextId++ }); t.last = i; const id = t.id;
        const wrong = cr() < V.wrong;   // the tracker jumped to a different mark nearby
        out.push({ id, az: az + V.sig * Math.PI / 180 * gauss(cr) + (wrong ? (cr() - 0.5) * 0.1 : 0), look: cr() < 0.5 ? k : -1 - Math.floor(cr() * 1e6), x, y });   // a mark looks the same on a later visit half the time
      };
      marks.forEach((q, k) => look(q[0], q[1], k));
      movers.forEach((m, j) => { const c = Math.cos(m.h), s = Math.sin(m.h); carMarks[j].forEach((o, n) => look(m.x + c * o[0] - s * o[1], m.y + s * o[0] + c * o[1], 100000 + j * 1000 + n)); });
      for (const [k, t] of track) if (i - t.last > 3) track.delete(k);   // a mark missed for a few pictures can still be picked up again
      return out;
    }
    const kr = rng(cfg.seed * 67867967 + 13), plan = RTK_PLAN[scenario], away = 2 * Math.PI * kr();
    const wr = rng(cfg.seed * 86028121 + 17), hold = Math.exp(-cfg.dt / cfg.wanderTime), drift = [gauss(wr) * cfg.rtkWander, gauss(wr) * cfg.rtkWander];
    const poseAt = f => { const a = Math.max(0, Math.min(truth.length - 2, Math.floor(f))); return mul(truth[a], exp(log(mul(inv(truth[a]), truth[a + 1])).map(u => u * (f - a)))); };   // true pose between two scans
    function rtkFix(i) {
      if (cfg.rtkWander) for (const k of [0, 1]) drift[k] = hold * drift[k] + Math.sqrt(1 - hold * hold) * cfg.rtkWander * gauss(wr);
      const t = i * cfg.dt, P = cfg.rtkDelay ? poseAt(i - cfg.rtkDelay / cfg.dt) : truth[i], e = [gauss(kr) * cfg.rtkPos, gauss(kr) * cfg.rtkPos, gauss(kr) * cfg.rtkDeg * Math.PI / 180]; if (cfg.sky === 'none') return null;
      let off = 0; if (cfg.sky === 'gaps') { if (plan.gaps.some(g => t >= g[0] && t < g[1])) return null; if (t >= plan.bad[0] && t < plan.bad[1]) off = cfg.rtkBad; }
      return [P[0] + e[0] + drift[0] + off * Math.cos(away), P[1] + e[1] + drift[1] + off * Math.sin(away), wrap(P[2] + e[2])];
    }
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
      const camera = picture(i, movers, blocks);
      return { points, movers, camera, rtk: rtkFix(i), gyro: vel[i][2] + (bias + cfg.gyroNoise * gauss(gr)) * Math.PI / 180 };
    }
    return { scenario, truth, vel, boxes, posts, scat, scan, carsAt, frames: truth.length };
  }

  // ---------- scoring ----------
  function score(path, truth) { // error of each step, and how far off the final position is
    let t = 0, r = 0, n = 0; const all = [], alr = [];
    for (let i = 1; i < path.length; i++) { const e = mul(inv(mul(inv(truth[i - 1]), truth[i])), mul(inv(path[i - 1]), path[i])); const d = Math.hypot(e[0], e[1]), a = Math.abs(e[2]) * 180 / Math.PI; t += d; r += a; n++; all.push(d); alr.push(a); }
    const L = path.length - 1, off = path.map((p, i) => Math.hypot(p[0] - truth[i][0], p[1] - truth[i][1]));
    return { mean: off.reduce((s, x) => s + x, 0) / off.length, max: Math.max(...off), rpe: t / n, rpeDeg: r / n, rmse: Math.sqrt(all.reduce((s, x) => s + x * x, 0) / n), end: Math.hypot(path[L][0] - truth[L][0], path[L][1] - truth[L][1]), endDeg: Math.abs(wrap(path[L][2] - truth[L][2])) * 180 / Math.PI };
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
  return { DEFAULTS, VIEWS, SKIES, RTK_PLAN, MapAnchor, METHODS, crossRays, bearing, CameraTracker, SCENARIOS, rng, wrap, mul, inv, apply, exp, log, solve3, sensorVelocity, predictDoppler, gmWeight, fitSensorVelocity, ransac, toVehicle, velocityFilter, forwardVote, optimiseGraph, LoopCloser, steadySpeed, solveDrive, Grid, icp, Odometry, Mapper, makeWorld, score, chamfer, visibleReference };
});
