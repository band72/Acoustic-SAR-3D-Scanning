/* Scene layouts as plain data. The renderer draws them and the physics traces them. */
(function (root) {
  'use strict';
  const { makeRng } = typeof require !== 'undefined' && typeof module !== 'undefined' ? require('./physics.js') : root.SimPhysics;

  function noise2(seed) {
    const h = (i, j) => { let n = Math.imul(i, 374761393) + Math.imul(j, 668265263) + seed * 1013; n = Math.imul(n ^ (n >>> 13), 1274126177); return ((n ^ (n >>> 16)) >>> 0) / 4294967296; };
    const v = (x, y) => {
      const i = Math.floor(x), j = Math.floor(y); let a = x - i, b = y - j;
      a = a * a * (3 - 2 * a); b = b * b * (3 - 2 * b);
      return (h(i, j) * (1 - a) + h(i + 1, j) * a) * (1 - b) + (h(i, j + 1) * (1 - a) + h(i + 1, j + 1) * a) * b;
    };
    return (x, y) => v(x, y) * 0.55 + v(x * 2.1, y * 2.1) * 0.28 + v(x * 4.3, y * 4.3) * 0.17;
  }

  class Scene {
    constructor(o) {
      Object.assign(this, { objs: [], movers: [], trees: [], cars: [], lamps: [], benches: [], tufts: [], flat: false, indoor: false }, o);
      this.ground = this.ground ? this.heightMap(this.ground) : () => 0;
      this.groundMat = this.groundMat || (() => 'soil');
    }
    /* Sample the terrain every 0.25 m so drawing and ray tracing share one surface. */
    heightMap(fn) {
      const q = 0.25, H = this.half + 8, n = Math.round(2 * H / q) + 1, a = new Float32Array(n * n);
      for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) a[i * n + j] = fn(i * q - H, j * q - H);
      return (x, z) => {
        const u = Math.max(0, Math.min(n - 1.001, (x + H) / q)), v = Math.max(0, Math.min(n - 1.001, (z + H) / q)), i = u | 0, j = v | 0, s = u - i, t = v - j, k = i * n + j;
        return (a[k] * (1 - s) + a[k + n] * s) * (1 - t) + (a[k + 1] * (1 - s) + a[k + n + 1] * s) * t;
      };
    }
    box(x, y0, z, sx, sy, sz, mat, look, yaw = 0, extra) {
      const b = Object.assign({ k: 'box', x, y: y0 + sy / 2, z, sx, sy, sz, yaw, c: Math.cos(yaw), s: Math.sin(yaw), mat, look }, extra);
      this.objs.push(b); return b;
    }
    cyl(x, y0, z, r, h, mat, look, extra) { const b = Object.assign({ k: 'cyl', x, y0, z, r, h, mat, look }, extra); this.objs.push(b); return b; }
    ell(x, y, z, rx, ry, rz, mat, look, extra) { const b = Object.assign({ k: 'ell', x, y, z, rx, ry, rz, mat, look }, extra); this.objs.push(b); return b; }
    /* Tree: drawn as trunk, branches and leaves; traced as a trunk plus porous leaf volumes. */
    tree(x, z, type, h, R, r, rng) {
      const y = this.ground(x, z) - 0.1;
      this.trees.push({ x, y, z, type, h, R, r, seed: Math.floor(rng() * 1e6), rot: rng() * 6.28, tint: rng() });
      this.cyl(x, y, z, r, h * (type === 'conifer' ? 0.85 : 0.55), 'bark', null);
      const leaf = { leaf: true, lad: type === 'conifer' ? 0.9 : 0.6 };
      if (type === 'conifer') {
        this.ell(x, y + h * 0.42, z, R * 0.85, h * 0.24, R * 0.85, 'leaf', null, leaf);
        this.ell(x, y + h * 0.75, z, R * 0.45, h * 0.24, R * 0.45, 'leaf', null, leaf);
      } else this.ell(x, y + h * 0.68, z, R, h * 0.32, R, 'leaf', null, leaf);
    }
    bush(x, z, r, rng) {
      const y = this.ground(x, z);
      this.trees.push({ x, y, z, type: 'bush', h: r * 1.5, R: r, r: 0.02, seed: Math.floor(rng() * 1e6), rot: rng() * 6.28, tint: rng() });
      this.ell(x, y + r * 0.7, z, r, r * 0.75, r, 'leaf', null, { leaf: true, lad: 1.6 });
    }
    car(x, z, yaw, color, van) {
      this.cars.push({ x, z, yaw, color, van });
      const y = this.ground(x, z);
      this.box(x, y + 0.25, z, 4.4, van ? 1.7 : 0.65, 1.8, 'metal', null, yaw);
      if (!van) this.box(x - 0.2 * Math.cos(yaw), y + 0.9, z + 0.2 * Math.sin(yaw), 2.3, 0.55, 1.55, 'metal', null, yaw);
    }
    lamp(x, z, h, yaw = 0) { this.lamps.push({ x, z, h, yaw, y: this.ground(x, z) }); this.cyl(x, this.ground(x, z), z, 0.08, h, 'metal', null); }
    bench(x, z, yaw) {
      const y = this.ground(x, z); this.benches.push({ x, y, z, yaw });
      this.box(x, y + 0.4, z, 1.7, 0.08, 0.5, 'wood', null, yaw);
      this.box(x + 0.24 * Math.sin(yaw), y + 0.48, z + 0.24 * Math.cos(yaw), 1.7, 0.45, 0.06, 'wood', null, yaw);
    }
    setPath(points, corner = 1.5) {
      // Round each corner, then resample every 0.2 m.
      const P = [], n = points.length;
      for (let i = 0; i < n; i++) {
        const a = points[(i + n - 1) % n], b = points[i], c = points[(i + 1) % n];
        const la = Math.hypot(a[0] - b[0], a[1] - b[1]), lc = Math.hypot(c[0] - b[0], c[1] - b[1]);
        const q = Math.min(corner, la * 0.49, lc * 0.49);
        const s = [b[0] + (a[0] - b[0]) * q / la, b[1] + (a[1] - b[1]) * q / la], e = [b[0] + (c[0] - b[0]) * q / lc, b[1] + (c[1] - b[1]) * q / lc];
        for (let k = 0; k <= 8; k++) { const t = k / 8, u = 1 - t; P.push([u * u * s[0] + 2 * u * t * b[0] + t * t * e[0], u * u * s[1] + 2 * u * t * b[1] + t * t * e[1]]); }
      }
      this.path = P; this.cum = [0];
      for (let i = 0; i < P.length; i++) { const q = P[(i + 1) % P.length]; this.cum.push(this.cum[i] + Math.hypot(q[0] - P[i][0], q[1] - P[i][1])); }
      this.length = this.cum[P.length];
    }
    pathPoint(s) {
      s = ((s % this.length) + this.length) % this.length;
      let lo = 0, hi = this.path.length;
      while (hi - lo > 1) { const m = (lo + hi) >> 1; if (this.cum[m] <= s) lo = m; else hi = m; }
      const a = this.path[lo], b = this.path[(lo + 1) % this.path.length], f = (s - this.cum[lo]) / (this.cum[lo + 1] - this.cum[lo] || 1);
      return [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
    }
    standY(x, z) { return this.ground(x, z) + (this.raised ? this.raised(x, z) : 0); }
    pathAt(s) {
      const p = this.pathPoint(s), a = this.pathPoint(s - 0.3), b = this.pathPoint(s + 0.3);
      return { x: p[0], y: this.standY(p[0], p[1]), z: p[1], yaw: Math.atan2(b[1] - a[1], b[0] - a[0]) };
    }
    /* Movers go back and forth on a line, or follow lane rules if kind is 'car'. */
    mover(kind, x0, z0, x1, z1, speed, phase, color, extra) {
      const m = Object.assign({ kind, x0, z0, x1, z1, speed, phase, color, vx: 0, vz: 0, len: Math.hypot(x1 - x0, z1 - z0) }, extra);
      const sh = kind === 'car' ? { k: 'box', sx: 4.4, sy: 1.4, sz: 1.8, mat: 'metal' } : kind === 'forklift' ? { k: 'box', sx: 2.4, sy: 2.1, sz: 1.2, mat: 'metal' } : { k: 'cyl', r: 0.24, h: 1.72, mat: 'person' };
      sh.mover = m; m.shapes = [sh]; this.movers.push(m); return m;
    }
    placeMover(m, x, z, yaw) {
      m.x = x; m.z = z; m.yaw = yaw; m.y = this.standY(x, z);
      const b = m.shapes[0]; b.x = x; b.z = z;
      if (b.k === 'cyl') b.y0 = m.y; else { b.y = m.y + 0.2 + b.sy / 2; b.c = Math.cos(yaw); b.s = -Math.sin(yaw); }
    }
    resetMovers() { this.clock = 0; for (const m of this.movers) { m.s = m.phase * m.len * (m.kind === 'car' ? 1 : 2); m.v = m.speed; m.walked = 0; this.advance(m, 0); } }
    advance(m, dt) {
      const ux = (m.x1 - m.x0) / m.len, uz = (m.z1 - m.z0) / m.len;
      m.s += m.v * dt; m.walked += m.v * dt;
      let dir = 1, s;
      if (m.kind === 'car') { m.s %= m.len; s = m.s; }
      else { m.s %= 2 * m.len; s = m.s; if (s > m.len) { s = 2 * m.len - s; dir = -1; } }
      m.vx = ux * m.v * dir; m.vz = uz * m.v * dir;
      this.placeMover(m, m.x0 + ux * s, m.z0 + uz * s, Math.atan2(uz * dir, ux * dir));
    }
    stepMovers(dt, rover) {
      this.clock += dt;
      for (const m of this.movers) {
        const ux = (m.x1 - m.x0) / m.len, uz = (m.z1 - m.z0) / m.len;
        let go = true;
        const dir = m.kind !== 'car' && m.s > m.len ? -1 : 1, reach = m.kind === 'car' ? 9 : m.kind === 'forklift' ? 4 : 1.2;
        const ahead = (x, z, w, r) => { const ax = (x - m.x) * ux * dir + (z - m.z) * uz * dir, ay = Math.abs((x - m.x) * uz - (z - m.z) * ux); return ax > 0 && ax < r && ay < w; };
        if (rover && ahead(rover.x, rover.z, m.kind === 'person' ? 0.7 : 2, reach)) go = false;
        if (m.kind === 'car') {
          for (const q of this.movers) if (q !== m && ahead(q.x, q.z, 1.5, q.kind === 'car' ? 8 : 6)) go = false;
          const toLine = m.len / 2 - 11.5 - m.s; // stop line before the junction
          if (toLine > 0 && toLine < 4 && !this.green(m.axis)) go = false;
        }
        const target = go ? m.speed : 0, acc = m.kind === 'car' ? 4 : 3;
        m.v += Math.max(-acc * 2 * dt, Math.min(acc * dt, target - m.v));
        this.advance(m, dt);
      }
    }
    green(axis) { const t = this.clock % 40; return axis === 'x' ? t < 17 : t >= 20 && t < 37; }
  }

  const segDist = (x, z, pts) => {
    let best = Infinity;
    for (let i = 0; i < pts.length; i++) {
      const a = pts[i], b = pts[(i + 1) % pts.length], dx = b[0] - a[0], dz = b[1] - a[1];
      const t = Math.max(0, Math.min(1, ((x - a[0]) * dx + (z - a[1]) * dz) / (dx * dx + dz * dz || 1)));
      best = Math.min(best, Math.hypot(x - a[0] - dx * t, z - a[1] - dz * t));
    }
    return best;
  };
  function scatter(rng, count, half, minD, ok) {
    const pts = [];
    for (let i = 0; i < count * 30 && pts.length < count; i++) {
      const x = rng.range(-half, half), z = rng.range(-half, half);
      if (ok(x, z) && pts.every(p => Math.hypot(p[0] - x, p[1] - z) > minD)) pts.push([x, z]);
    }
    return pts;
  }
  const loop = (n, fn) => Array.from({ length: n }, (_, i) => fn(i / n * 2 * Math.PI));

  /* Scenery outside the scanned square. It is drawn but never traced. */
  function backdrop(S, rng, n, share, far) {
    S.backdrop = [];
    for (let i = 0; i < n; i++) {
      const a = rng() * 6.283, d = S.half + 5 + Math.pow(rng(), 1.3) * far, m = Math.max(Math.abs(Math.cos(a)), Math.abs(Math.sin(a))), x = d * Math.cos(a) / m, z = d * Math.sin(a) / m, b = rng(), conifer = rng() < share;
      S.backdrop.push({ x, y: Math.max(-1.3, S.ground(Math.max(-54, Math.min(54, x)), Math.max(-54, Math.min(54, z))) * Math.max(0, 1 - (d - 55) / 12) - 1.2 * Math.min(1, Math.max(0, d - 55) / 12)), z, type: conifer ? 'conifer' : 'broadleaf', h: 11 + 11 * b, R: conifer ? 2 + 1.6 * b : 3.2 + 2.4 * b, r: 0.12 + 0.2 * b, seed: Math.floor(rng() * 1e6), rot: rng() * 6.28, tint: rng() });
    }
  }

  /* ---------- Forest: mixed woodland on uneven ground with a walking trail ---------- */
  function forest() {
    const rng = makeRng(11), f = noise2(5), half = 50;
    const trail = loop(48, a => { const r = 27 + 6 * Math.sin(3 * a + 0.6) + 3 * Math.cos(2 * a); return [r * Math.cos(a), r * Math.sin(a)]; });
    const S = new Scene({
      id: 'forest', title: 'Forest', half, trail, noiseDb: 42,
      blurb: 'Mixed woodland on uneven ground. Leaves block radar and ultrasound, and real tree cover often breaks an RTK fix.',
      gnss: { h: 0.25, v: 0.40, yaw: 0.8, label: 'RTK float under trees: about 25 cm horizontal, 40 cm vertical (assumed)' }, env: { tempC: 14, rh: 75 },
      ground: (x, z) => (f(x * 0.035 + 20, z * 0.035 + 20) - 0.5) * 7 + (f(x * 0.3, z * 0.3) - 0.5) * 0.25,
      groundMat: () => 'soil'
    });
    const d = (x, z) => segDist(x, z, trail);
    for (const [x, z] of scatter(rng, 330, half - 1, 2.6, (x, z) => d(x, z) > 1.9)) {
      const conifer = f(x * 0.05 + 70, z * 0.05) + rng.range(-0.12, 0.12) > 0.5, big = Math.pow(rng(), 1.6);
      if (conifer) S.tree(x, z, 'conifer', 11 + 14 * big, 1.9 + 1.5 * big, 0.10 + 0.20 * big, rng);
      else S.tree(x, z, 'broadleaf', 9 + 11 * big, 2.2 + 2.2 * big, 0.09 + 0.24 * big, rng);
    }
    for (const [x, z] of scatter(rng, 260, half - 1, 1.1, (x, z) => d(x, z) > 1.7)) S.bush(x, z, rng.range(0.3, 0.95), rng);
    for (const [x, z] of scatter(rng, 55, half - 2, 2, (x, z) => d(x, z) > 1.8)) { const r = rng.range(0.2, 0.8); S.ell(x, S.ground(x, z) + r * 0.15, z, r * rng.range(0.9, 1.4), r * 0.65, r, 'rock', 'rock'); }
    for (const [x, z] of scatter(rng, 20, half - 5, 6, (x, z) => d(x, z) > 4.5)) S.box(x, S.ground(x, z) + 0.02, z, rng.range(3, 6), 0.38, 0.38, 'bark', 'log', rng() * 6.28);
    for (const [x, z] of scatter(rng, 14, half - 5, 6, (x, z) => d(x, z) > 2)) S.cyl(x, S.ground(x, z) - 0.1, z, rng.range(0.2, 0.36), rng.range(0.4, 0.8), 'bark', 'stump');
    S.tufts = scatter(rng, 2600, half - 1, 0, (x, z) => d(x, z) > 0.9).map(p => [p[0], p[1], rng.range(0.25, 0.6)]);
    backdrop(S, makeRng(91), 420, 0.5, 45);
    S.mover('person', trail[3][0], trail[3][1], trail[7][0], trail[7][1], 1.2, 0.1, 0xb4532a);
    S.setPath(trail, 1.2);
    return S;
  }

  /* ---------- Park ---------- */
  function park() {
    const rng = makeRng(23), f = noise2(9), half = 50, pond = { x: 12, z: -11, rx: 14, rz: 9.5 };
    const pq = (x, z) => Math.hypot((x - pond.x) / pond.rx, (z - pond.z) / pond.rz);
    const main = loop(40, a => { const r = 35 + 3 * Math.sin(2 * a) + 2.5 * Math.cos(3 * a); return [r * Math.cos(a), r * Math.sin(a) * 0.95]; });
    const cross = [[-34, -4], [-22, 0], [-8, 5], [6, 5], [20, 6], [33, 12], [20, 6.02], [6, 5.02], [-8, 5.02], [-22, 0.02]];
    const S = new Scene({
      id: 'park', title: 'Park', half, trail: main, cross, pond, noiseDb: 45,
      blurb: 'Open lawns, a pond, paths and scattered trees. Clear sky gives the best positioning; still water returns almost nothing.',
      gnss: { h: 0.014, v: 0.020, yaw: 0.15, label: 'RTK fixed, about 1.4 cm' }, env: { tempC: 22, rh: 55 },
      ground: (x, z) => { const h = (f(x * 0.03 + 3, z * 0.03 + 8) - 0.4) * 2.6, q = pq(x, z), t = Math.max(0, Math.min(1, (q - 1) / 0.6)), k = t * t * (3 - 2 * t); return q < 1 ? -0.35 : -0.35 * (1 - k) + (h + 0.4) * k; },
      groundMat: (x, z) => pq(x, z) < 1 ? 'water' : segDist(x, z, main) < 1.5 || segDist(x, z, cross) < 1.1 ? 'paving' : 'grass'
    });
    const d = (x, z) => Math.min(segDist(x, z, main) - 0.4, segDist(x, z, cross)), gz = [-14, -20], play = [-14, 20];
    const free = (x, z) => d(x, z) > 2 && pq(x, z) > 1.18 && Math.hypot(x - gz[0], z - gz[1]) > 7 && Math.hypot(x - play[0], z - play[1]) > 8;
    for (const [x, z] of scatter(rng, 62, half - 2, 6, free)) {
      const b = rng();
      if (rng() < 0.2) S.tree(x, z, 'conifer', 9 + 7 * b, 1.9 + b, 0.13 + 0.1 * b, rng); else S.tree(x, z, 'broadleaf', 8 + 7 * b, 2.8 + 2 * b, 0.13 + 0.16 * b, rng);
    }
    for (const [x, z] of scatter(rng, 60, half - 2, 1.6, (x, z) => free(x, z) && (pq(x, z) < 1.5 || Math.max(Math.abs(x), Math.abs(z)) > 43))) S.bush(x, z, rng.range(0.4, 0.8), rng);
    for (let i = 0; i < 22; i++) { const a = i / 22 * 6.28 + rng.range(-0.1, 0.1), r = rng.range(0.2, 0.5); const x = pond.x + Math.cos(a) * pond.rx * 1.05, z = pond.z + Math.sin(a) * pond.rz * 1.05; if (d(x, z) > 1.8) S.ell(x, S.ground(x, z) + 0.05, z, r * 1.3, r * 0.7, r, 'rock', 'rock'); }
    const off = (i, o) => { const a = main[i], b = main[(i + 1) % 40], l = Math.hypot(b[0] - a[0], b[1] - a[1]), nx = -(b[1] - a[1]) / l, nz = (b[0] - a[0]) / l; return [a[0] + nx * o, a[1] + nz * o, Math.atan2(nx, nz)]; };
    for (let i = 0; i < 40; i += 5) { const p = off(i, 2.1); S.lamp(p[0], p[1], 3.8, p[2]); }
    for (let i = 2; i < 40; i += 5) { const p = off(i, 2.3); S.bench(p[0], p[1], p[2]); const q = off(i, 2.2); S.cyl(q[0] + 1.5 * Math.cos(q[2]), S.ground(q[0], q[1]), q[1] - 1.5 * Math.sin(q[2]), 0.25, 0.9, 'metal', 'bin'); }
    // Gazebo
    { const y = S.ground(gz[0], gz[1]); S.cyl(gz[0], y - 0.4, gz[1], 3.4, 0.65, 'wood', 'deck');
      for (let i = 0; i < 8; i++) { const a = i * Math.PI / 4; S.cyl(gz[0] + 3 * Math.cos(a), y + 0.2, gz[1] + 3 * Math.sin(a), 0.08, 2.6, 'wood', 'white'); }
      S.gazebo = { x: gz[0], y: y + 2.8, z: gz[1] }; S.cyl(gz[0], y + 2.8, gz[1], 3.5, 0.2, 'wood', 'white'); }
    // Playground: swing frame, slide tower, picnic tables
    { const [x, z] = play, y = S.ground(x, z); S.play = { x, y, z };
      for (const s of [-2, 2]) for (const e of [-0.9, 0.9]) S.cyl(x + s, S.ground(x + s, z + e), z + e, 0.05, 2.4, 'metal', 'red');
      S.box(x, y + 2.35, z, 4.2, 0.1, 0.1, 'metal', 'red'); for (const s of [-1, 1]) S.box(x + s, y + 0.5, z, 0.5, 0.05, 0.22, 'wood', 'dark');
      S.box(x + 5, y + 1.3, z + 1, 1.3, 0.1, 1.3, 'wood', 'plank'); for (const a of [-0.6, 0.6]) for (const b of [-0.6, 0.6]) S.cyl(x + 5 + a, y - 0.1, z + 1 + b, 0.06, 3, 'wood', 'plank'); S.box(x + 5, y + 2.8, z + 1, 1.5, 0.08, 1.5, 'metal', 'blue'); S.slide = { x: x + 5, y, z: z + 1.6 }; }
    for (const [x, z] of [[2, 20], [8, 23], [3, 27]]) { const y = S.ground(x, z); S.box(x, y + 0.7, z, 1.8, 0.06, 0.8, 'wood', 'plank'); for (const s of [-0.7, 0.7]) { S.box(x, y + 0.42, z + s, 1.8, 0.05, 0.28, 'wood', 'plank'); S.box(x + s, y - 0.1, z, 0.08, 0.8, 0.7, 'wood', 'plank'); } }
    S.tufts = scatter(rng, 9000, half - 1, 0, (x, z) => d(x, z) > 1.5 && pq(x, z) > 1.02).map(p => [p[0], p[1], rng.range(0.06, pq(p[0], p[1]) < 1.12 ? 0.8 : 0.14)]);
    backdrop(S, makeRng(92), 300, 0.25, 50);
    const cols = [0x2f5d8a, 0x9c3d3d, 0x3c6e47, 0xd9b44a, 0x555b66];
    for (let i = 0; i < 5; i++) { const a = cross[i], b = cross[i + 1]; S.mover('person', a[0], a[1] + 0.5, b[0], b[1] + 0.5, rng.range(1, 1.5), rng(), cols[i]); }
    const a = off(12, -0.9), b = off(14, -0.9); S.mover('person', a[0], a[1], b[0], b[1], 2.8, 0.3, 0xe07a3f);
    S.setPath(main, 2);
    return S;
  }

  /* ---------- City: signalled junction, shops, parked and moving traffic ---------- */
  function city() {
    const rng = makeRng(37), half = 55;
    const S = new Scene({
      id: 'city', title: 'City street', half, flat: true, noiseDb: 55,
      blurb: 'A signalled junction with shops, parked cars and traffic. Tall buildings can disturb RTK, and moving objects leave ghosts in the map.',
      gnss: { h: 0.06, v: 0.10, yaw: 0.4, label: 'RTK disturbed by buildings: about 6 cm horizontal, 10 cm vertical (assumed)' }, env: { tempC: 18, rh: 50 },
      groundMat: () => 'asphalt', raised: (x, z) => Math.abs(x) > 6 && Math.abs(z) > 6 ? 0.15 : 0
    });
    S.buildings = [];
    const styles = ['brick', 'stone', 'glassy', 'plaster', 'brick2'];
    let bi = 0;
    for (const qx of [-1, 1]) for (const qz of [-1, 1]) {
      S.box(qx * 30.5, 0, qz * 30.5, 49, 0.15, 49, 'paving', 'sidewalk');
      const cuts = [11, 25 + rng.range(-2, 2), 39 + rng.range(-2, 2), 54];
      const lot = (x0, x1, z0, z1) => {
        const w = x1 - x0 - 0.3, dp = z1 - z0 - 0.3, x = qx * (x0 + x1) / 2, z = qz * (z0 + z1) / 2, style = styles[bi++ % 5], floors = Math.floor(rng.range(3, style === 'glassy' ? 13 : 8)), h = 4.2 + floors * 3.4;
        S.buildings.push({ x, z, w, d: dp, h, style, qx, qz, corner: x0 === 11 && z0 === 11, awn: rng() });
        S.box(x, 0.15, z, w, 4, dp, 'glass', null, 0); S.box(x, 0.15, z, w - 0.5, 4, dp - 0.5, 'drywall', null, 0);
        S.box(x, 4.15, z, w + 0.24, h - 4, dp + 0.24, style.startsWith('brick') ? 'brick' : 'concrete', null, 0);
        for (let a = -w / 2; a <= w / 2 + 0.01; a += w / Math.round(w / 4)) for (const s of [-1, 1]) S.box(x + a, 0.15, z + s * dp / 2, 0.5, 4, 0.4, 'concrete', 'pier');
        for (let a = -dp / 2; a <= dp / 2 + 0.01; a += dp / Math.round(dp / 4)) for (const s of [-1, 1]) S.box(x + s * w / 2, 0.15, z + a, 0.4, 4, 0.5, 'concrete', 'pier');
        S.box(x, h + 0.15, z, w * 0.3, 1.8, dp * 0.25, 'metal', 'hvac');
      };
      lot(cuts[0], cuts[1], cuts[0], cuts[1]); lot(cuts[1], cuts[2], cuts[0], cuts[1]); lot(cuts[2], cuts[3], cuts[0], cuts[1]);
      lot(cuts[0], cuts[1], cuts[1], cuts[2]); lot(cuts[0], cuts[1], cuts[2], cuts[3]);
    }
    const paint = [0x8a1f1f, 0x1e3a5f, 0xb9bdc2, 0x23262b, 0xe6e6e2, 0x3c5a48, 0x6b7078];
    for (const s of [-1, 1]) for (let q = -50; q <= 50; q += 5.9) {
      if (Math.abs(q) < 15 || Math.abs(Math.abs(q) - 40) < 5) continue;
      if (rng() < 0.75) S.car(q + rng.range(-0.3, 0.3), s * 4.9, s > 0 ? 0 : Math.PI, rng.pick(paint), rng() < 0.15);
      if (rng() < 0.75) S.car(s * 4.9, q + rng.range(-0.3, 0.3), Math.PI / 2 * s, rng.pick(paint), rng() < 0.15);
    }
    for (const s of [-1, 1]) for (const q of [-48, -34, -19, 19, 34, 48]) {
      S.lamp(q, s * 6.5, 7, s > 0 ? Math.PI : 0); S.lamp(s * 6.5, q, 7, s > 0 ? -Math.PI / 2 : Math.PI / 2);
    }
    for (const s of [-1, 1]) for (const q of [-45, -29, -24, 14.5, 24, 29, 45]) for (const p of [[q, s * 6.7], [s * 6.7, q]]) {
      const b = rng(), keep = S.raised; S.ground = () => 0.15; S.tree(p[0], p[1], 'broadleaf', 6 + 2 * b, 1.6 + 0.5 * b, 0.08 + 0.04 * b, rng); S.ground = () => 0; S.raised = keep;
    }
    S.signals = [];
    for (const [x, z, axis, yaw] of [[6.6, 6.6, 'x', 0], [-6.6, -6.6, 'x', Math.PI], [-6.6, 6.6, 'z', Math.PI / 2], [6.6, -6.6, 'z', -Math.PI / 2]]) { S.signals.push({ x, z, axis, yaw }); S.cyl(x, 0, z, 0.09, 5.2, 'metal', 'pole'); }
    for (const [x, z] of [[6.8, 12], [-6.8, -12.5], [12.2, -6.8], [-12, 6.8]]) S.cyl(x, 0.15, z, 0.14, 0.7, 'metal', 'red');
    for (const [x, z] of [[6.9, 17], [-17, -6.9], [-6.9, 22], [22, 6.9]]) S.cyl(x, 0.15, z, 0.28, 1, 'metal', 'bin');
    // Bus shelter
    S.box(-21, 0.15, 9.35, 4, 2.4, 0.03, 'glass', 'glass'); S.box(-21, 2.5, 9.0, 4.2, 0.08, 1.1, 'metal', 'dark'); for (const s of [-2, 2]) S.box(-21 + s, 0.15, 9.35, 0.08, 2.4, 0.08, 'metal', 'dark'); S.box(-21, 0.55, 9.12, 2.4, 0.06, 0.32, 'wood', 'plank');
    S.mover('car', -54, 1.9, 54, 1.9, 8, 0.05, 0x8a1f1f, { axis: 'x' }); S.mover('car', -54, 1.9, 54, 1.9, 7.5, 0.62, 0xe6e6e2, { axis: 'x' });
    S.mover('car', 54, -1.9, -54, -1.9, 8, 0.2, 0x1e3a5f, { axis: 'x' });
    S.mover('car', -1.9, -54, -1.9, 54, 8, 0.1, 0x6b7078, { axis: 'z' }); S.mover('car', 1.9, 54, 1.9, -54, 7.5, 0.25, 0x3c5a48, { axis: 'z' });
    const cols = [0x2b4c6f, 0x7a2e2e, 0x3a3a40, 0x5c7a4a, 0xb58a3c, 0x6a4a7c, 0x202830, 0xa5a9ae];
    [[12, 9.9, 38, 9.9], [-38, 9.8, -13, 9.8], [9.9, 14, 9.9, 38], [-9.9, -38, -9.9, -13], [13, -9.9, 36, -9.9], [-36, -9.8, -12, -9.8], [9.8, -37, 9.8, -14], [-9.8, 12, -9.8, 36]]
      .forEach((l, i) => S.mover('person', ...l, rng.range(1.0, 1.6), rng(), cols[i]));
    S.setPath([[8.3, 8.3], [8.3, 40], [-8.3, 40], [-8.3, 8.3], [-40, 8.1], [-40, -8.3], [-8.3, -8.3], [-8.3, -40], [8.3, -40], [8.3, -8.3], [40, -8.3], [40, 8.3]], 1);
    return S;
  }

  /* ---------- Office with attached warehouse ---------- */
  function office() {
    const rng = makeRng(53), half = 36;
    const S = new Scene({
      id: 'office', title: 'Office and warehouse', half, flat: true, indoor: true, noiseDb: 48,
      blurb: 'A 26 m office joined to a 42 m warehouse. No satellites indoors, so position drifts. Glass meeting rooms fool the camera and LiDAR.',
      gnss: { drift: 0.01, yaw: 0.2, label: 'No satellites: drift of about 1 cm per √m travelled' }, env: { tempC: 21, rh: 40 },
      groundMat: (x, z) => x > -8 ? 'concrete' : 'carpet'
    });
    const W = 0.2;
    // Wall along x or z with openings [from, to, sill, head, kind]
    const wall = (ax, at, a0, a1, h, mat, look, ops = []) => {
      const seg = (p, q, y0, y1, m, l, th) => { if (q - p < 0.01 || y1 - y0 < 0.01) return; const c = (p + q) / 2, L = q - p; ax === 'x' ? S.box(c, y0, at, L, y1 - y0, th, m, l) : S.box(at, y0, c, th, y1 - y0, L, m, l); };
      let p = a0;
      for (const [f, t, sill, head, kind] of ops) {
        seg(p, f, 0, h, mat, look, W); seg(f, t, 0, sill, mat, look, W); seg(f, t, head, h, mat, look, W);
        if (kind === 'glass') { seg(f, t, sill, head, 'glass', 'glass', 0.03); for (let q = f; q <= t + 0.01; q += (t - f) / Math.max(1, Math.round((t - f) / 1.6))) seg(q - 0.03, q + 0.03, sill, head, 'metal', 'dark', 0.08); }
        if (kind === 'dock') seg(f, t, sill, head, 'metal', 'dock', 0.08);
        p = t;
      }
      seg(p, a1, 0, h, mat, look, W);
    };
    const win = (a, b, n) => Array.from({ length: n }, (_, i) => { const w = (b - a) / n; return [a + w * i + 0.4, a + w * (i + 1) - 0.4, 0.9, 2.5, 'glass']; });
    // Office shell and rooms
    wall('x', -14, -34, -8, 3, 'drywall', 'plaster', win(-34, -8, 7)); wall('x', 14, -34, -8, 3, 'drywall', 'plaster', win(-34, -8, 7)); wall('z', -34, -14, 14, 3, 'drywall', 'plaster', win(-14, 14, 6));
    wall('x', 1.8, -34, -8, 3, 'drywall', 'plaster', [[-33, -31.6, 0, 2.2, 'door'], [-31.4, -26.3, 0.05, 2.7, 'glass'], [-25.6, -24.4, 0, 2.2, 'door'], [-24.2, -20.4, 0.05, 2.7, 'glass'], [-19.6, -18.4, 0, 2.2, 'door'], [-18.2, -14.4, 0.05, 2.7, 'glass'], [-12.5, -9.8, 0, 2.4, 'door']]);
    for (const x of [-26, -20, -14]) wall('z', x, 1.8, 14, 3, 'drywall', 'plaster');
    // Shared wall and warehouse shell
    wall('z', -8, -16, 16, 9, 'concrete', 'block', [[-1.8, 1.8, 0, 2.7, 'door']]);
    wall('x', -16, -8, 34, 9, 'metal', 'cladding'); wall('x', 16, -8, 34, 9, 'metal', 'cladding');
    wall('z', 34, -16, 16, 9, 'metal', 'cladding', [[-12, -8.5, 0, 3.8, 'dock'], [-5, -1.5, 0, 3.8, 'dock'], [1.5, 5, 0, 3.8, 'dock'], [8.5, 12, 0, 3.8, 'dock']]);
    S.box(-21, 3, 0, 26, 0.06, 28, 'ceiling', null); S.box(13, 9, 0, 42, 0.06, 32, 'metal', null);
    const chair = (x, z, yaw, look = 'dark') => { S.box(x, 0.42, z, 0.5, 0.08, 0.5, 'fabric', look, yaw); S.box(x - 0.24 * Math.cos(yaw), 0.55, z + 0.24 * Math.sin(yaw), 0.07, 0.55, 0.46, 'fabric', look, yaw); S.cyl(x, 0.06, z, 0.03, 0.36, 'metal', 'steel'); S.cyl(x, 0.02, z, 0.27, 0.05, 'metal', 'dark'); };
    const desk = (x, z, yaw, w = 1.6) => {
      const c = Math.cos(yaw), s = Math.sin(yaw), P = (a, b) => [x + a * c + b * s, z - a * s + b * c];
      S.box(x, 0.71, z, 0.78, 0.04, w, 'wood', 'desk', yaw);
      for (const e of [-1, 1]) { const p = P(0, e * (w / 2 - 0.05)); S.box(p[0], 0, p[1], 0.68, 0.71, 0.05, 'metal', 'steel', yaw); }
      for (const e of rng() < 0.6 ? [-0.32, 0.32] : [0]) { const p = P(-0.2, e); S.box(p[0], 0.9, p[1], 0.04, 0.36, 0.6, 'glass', 'screen', yaw); S.box(p[0], 0.75, p[1], 0.05, 0.18, 0.06, 'metal', 'dark', yaw); }
      const k = P(0.12, 0); S.box(k[0], 0.75, k[1], 0.15, 0.02, 0.44, 'metal', 'dark', yaw);
      if (rng() < 0.6) { const m = P(0.1, w * 0.36); S.box(m[0], 0.75, m[1], 0.22, rng.range(0.03, 0.12), 0.3, 'wood', 'paper', yaw + rng.range(-0.3, 0.3)); }
      const q = P(0.78, rng.range(-0.15, 0.15)); chair(q[0], q[1], yaw + Math.PI + rng.range(-0.5, 0.5));
    };
    // Open-plan desks with fabric screens
    for (const x of [-30, -25, -20, -15]) for (const z of [-9.6, -7.9, -6.2, -4.5]) {
      desk(x - 0.45, z, Math.PI); desk(x + 0.45, z, 0);
    }
    for (const x of [-30, -25, -20, -15]) { S.box(x, 0.3, -7.05, 0.05, 1.05, 6.9, 'fabric', 'screenfab'); for (const z of [-8.75, -7.05, -5.35]) S.box(x, 0.3, z, 1.7, 0.95, 0.04, 'fabric', 'screenfab'); }
    for (const [x, z] of [[-27.5, -2.6], [-17.5, -2.6]]) S.box(x, 0, z, 0.4, 3, 0.4, 'concrete', 'plaster');
    // Meeting room, two offices, break room
    S.box(-30, 0.7, 8, 1.5, 0.05, 5, 'wood', 'desk'); S.box(-30, 0, 8, 0.6, 0.7, 3.4, 'wood', 'plank'); for (const z of [6.1, 7.4, 8.7, 10]) { chair(-31.2, z, 0); chair(-28.8, z, Math.PI); } S.box(-30, 1, 13.84, 2.4, 1.35, 0.06, 'glass', 'screen');
    for (const x of [-23, -17]) { desk(x, 8.5, Math.PI / 2, 1.8); S.box(x, 0, 13.6, 3.6, 2.1, 0.4, 'wood', 'plank'); chair(x - 0.7, 6.4, -Math.PI / 2, 'blue'); chair(x + 0.7, 6.4, -Math.PI / 2, 'blue'); }
    S.box(-11, 0, 13.55, 5, 0.9, 0.65, 'wood', 'white'); S.box(-9, 0, 13.5, 0.8, 1.9, 0.75, 'metal', 'steel'); for (const [x, z] of [[-12, 8], [-10, 5.5]]) { S.cyl(x, 0.7, z, 0.5, 0.04, 'wood', 'white'); S.cyl(x, 0, z, 0.05, 0.7, 'metal', 'steel'); chair(x - 0.8, z, 0, 'blue'); chair(x + 0.8, z, Math.PI, 'blue'); }
    for (const [x, z] of [[-33.2, -2.6], [-27.2, 13.2], [-9, 2.6], [-8.8, -2.9]]) { S.cyl(x, 0, z, 0.2, 0.4, 'concrete', 'white'); S.bush(x, z, 0.45, rng); const t = S.trees[S.trees.length - 1]; t.y = 0.35; S.objs[S.objs.length - 1].y = 0.75; }
    // Pallet racking: six rows, four levels
    S.racks = [];
    const levels = [0.12, 1.95, 3.8, 5.65];
    for (const z of [-13.3, -6.6, -5.3, 5.3, 6.6, 13.3]) {
      for (let i = 0; i <= 10; i++) for (const e of [-0.5, 0.5]) S.box(i * 2.8, 0, z + e, 0.1, 7.4, 0.08, 'metal', 'rackblue');
      for (const l of levels.slice(1)) for (const e of [-0.5, 0.5]) S.box(14, l - 0.13, z + e, 28, 0.12, 0.05, 'metal', 'rackorange');
      for (let i = 0; i < 10; i++) for (const l of levels) for (const o of [0.75, 2.05]) {
        if (rng() < 0.17) continue;
        const x = i * 2.8 + o + rng.range(-0.04, 0.04), h = rng.range(0.7, 1.35), w = rng.range(1.0, 1.15), wrap = rng();
        S.box(x, l, z, 1.15, 0.13, 0.98, 'wood', 'pallet');
        if (wrap < 0.62) S.box(x, l + 0.13, z, w, h, 0.92, 'cardboard', 'cardboard', rng.range(-0.02, 0.02));
        else if (wrap < 0.82) S.box(x, l + 0.13, z, w, h, 0.92, 'cardboard', 'wrapped');
        else for (const a of [-0.28, 0.28]) for (const b of [-0.23, 0.23]) S.cyl(x + a, l + 0.13, z + b, 0.22, 0.85, 'metal', rng() < 0.5 ? 'blue' : 'steel');
      }
    }
    // Loading area, columns, guard posts
    for (const [x, z] of [[32.7, 6.7], [32.6, -3.1], [32.6, 13.6], [-6.8, 13.6], [-6.8, -13.6], [-5.6, -14.2]]) { S.box(x, 0, z, 1.15, 0.13, 0.98, 'wood', 'pallet'); S.box(x, 0.13, z, 1.05, rng.range(0.6, 1.5), 0.9, 'cardboard', rng() < 0.5 ? 'cardboard' : 'wrapped'); }
    for (const x of [-1.2, 29.2]) for (const z of [-5.95, 5.95]) { S.box(x, 0, z, 0.3, 9, 0.3, 'metal', 'steel'); S.cyl(x + (x < 0 ? -0.5 : 0.5), 0, z, 0.08, 1, 'metal', 'yellow'); }
    for (const z of [-2.2, 2.2]) S.cyl(-7.4, 0, z, 0.08, 1, 'metal', 'yellow');
    S.mover('forklift', 1, 1.2, 27, 1.2, 1.8, 0.1, 0xe0a21b);
    S.mover('person', 3, -2.6, 25, -2.6, 1.2, 0.35, 0xd96a1c, { vest: true }); S.mover('person', 26, 8.9, 10, 8.9, 1.1, 0.6, 0xc9d422, { vest: true });
    S.mover('person', -31, -0.8, -11, -0.8, 1.2, 0.2, 0x35506e); S.mover('person', -27.5, -11, -27.5, -3.6, 1, 0.5, 0x7a3b48);
    S.setPath([[-10.2, 0.4], [-10.2, -12.2], [-32.4, -12.2], [-32.4, 0.4], [-9, 0.4], [-4, 0.4], [-4, 10], [30.8, 10], [30.8, -10], [-4, -10], [-4, -0.6], [-9, -0.6]], 1);
    return S;
  }

  const SCENES = { forest, park, city, office };
  if (typeof module !== 'undefined' && module.exports) module.exports = { SCENES, Scene, segDist }; else root.SimScenes = { SCENES, segDist };
})(typeof window !== 'undefined' ? window : globalThis);
