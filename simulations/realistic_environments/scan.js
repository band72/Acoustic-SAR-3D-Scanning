/* What a radar on a slider sees in a scene, as reflecting points for the Radar SAR Suite. Also runs in Node.
 *
 * Slider frame, meters: x along the slider to the right, y forward, z up, 0 at the slider's center.
 * A point's amplitude is the square root of its radar cross-section in m². Visibility is judged from the
 * slider's center. Echoes that bounce more than once, and extra returns from edges, are not modeled. */
(function (root) {
  'use strict';
  const node = typeof module !== 'undefined' && module.exports;
  const P = node ? require('./physics.js') : root.SimPhysics, R = node ? require('./radar.js') : root.SimRadar;
  const DEG = Math.PI / 180, BEAM = 28 * DEG; // elevation beam width at half power, as in physics.js
  const KEY = 0.1, LOOK = 0.5; // seconds between stored positions, and between visibility checks

  /* Two-way antenna loss with elevation, as an amplitude. The suite adds the pattern along the slider. */
  const beam = el => Math.exp(-4 * Math.LN2 * (el / BEAM) ** 2);
  const frame = place => {
    const c = Math.cos(place.yaw), s = Math.sin(place.yaw), o = [place.x, place.y, place.z];
    return { o, toScene: (x, y, z) => [o[0] - s * x + c * y, o[1] + z, o[2] + c * x + s * y],
      toSlider: p => { const a = p[0] - o[0], b = p[2] - o[2]; return [-s * a + c * b, c * a + s * b, p[1] - o[1]]; } };
  };
  const airLoss = (env, r, leaves) => 2 * (P.radarAirLoss(env.rain || 0, env.visM || 20000) * r + P.radarFoliageLoss(leaves));
  const leafPath = (leaves, t) => leaves.reduce((s, l) => s + Math.max(0, Math.min(l[1], t) - l[0]), 0);

  /* Put corner reflectors on stakes where the radar has a clear view of them. */
  function placeReflectors(scene, world, f, env, count, edge, rng) {
    const out = [], size = Math.sqrt(R.cornerReflector(edge));
    for (let k = 0; k < 400 && out.length < count; k++) {
      const y = rng.range(2.5, 8), x = out.length || k > 60 ? rng.range(-0.3, 0.3) * y : 0, // the first one stands straight ahead, for calibration
        spot = f.toScene(x, y, 0), top = scene.standY(spot[0], spot[2]) + 0.5;
      const z = top - f.o[1], d = [spot[0] - f.o[0], top - f.o[1], spot[2] - f.o[2]], r = Math.hypot(...d), T = world.trace(f.o, d.map(v => v / r), r + 0.2);
      if (T.solid || T.glass || leafPath(T.leaves, r) > 0.05) continue;
      if (Math.abs(z / r) > 0.35 || out.some(q => Math.abs(q.x - x) < 0.5 && Math.abs(Math.hypot(q.y, q.z) - Math.hypot(y, z)) < 0.5)) continue;
      out.push({ x, y, z, amplitude: size * beam(Math.asin(z / r)) * Math.pow(10, -airLoss(env, r, 0) / 20) });
    }
    return out.sort((a, b) => a.y - b.y).map((t, i) => Object.assign({ name: `Reflector ${i + 1}` }, t));
  }

  /* Points spread evenly over a moving object: position, outward normal and area in its own frame. */
  function skin(b, n, rng) {
    const out = [];
    if (b.k === 'cyl') {
      for (let i = 0; i < n; i++) { const a = rng() * 2 * Math.PI; out.push([b.r * Math.cos(a), rng() * b.h, b.r * Math.sin(a), Math.cos(a), 0, Math.sin(a), 2 * Math.PI * b.r * b.h / n]); }
      return out;
    }
    const X = b.sx / 2, Z = b.sz / 2, faces = [[b.sy * b.sz, 1, 0], [b.sy * b.sz, -1, 0], [b.sy * b.sx, 0, 1], [b.sy * b.sx, 0, -1]], total = faces.reduce((s, q) => s + q[0], 0);
    for (const [area, nx, nz] of faces) {
      const m = Math.max(1, Math.round(n * area / total));
      for (let i = 0; i < m; i++) { const u = rng.range(-1, 1), y = 0.2 + rng() * b.sy; out.push(nx ? [nx * X, y, u * Z, nx, 0, 0, area / m] : [u * X, y, nz * Z, 0, 0, nz, area / m]); }
    }
    return out;
  }

  /* Follow every moving object through one pass. Returns those the radar sees. */
  function follow(scene, world, f, yaw, env, seconds, maxR, skins) {
    const keys = Math.max(2, Math.ceil(seconds / KEY) + 1), every = Math.round(LOOK / KEY);
    const rec = scene.movers.map((m, i) => ({ m, pts: skins[i], pose: [], amp: [], seen: false }));
    for (let k = 0; k < keys; k++) {
      if (k) scene.stepMovers(KEY, null);
      for (const q of rec) {
        const m = q.m, a = m.yaw - yaw, L = f.toSlider([m.x, m.y, m.z]);
        q.pose.push([L[0], L[1], L[2], a]);
        if (k % every) continue;
        const near = L[1] > -3 && Math.hypot(L[0], L[1]) < maxR + 3, c = Math.cos(m.yaw), s = Math.sin(m.yaw), mat = m.shapes[0].mat;
        q.amp.push(q.pts.map(([x, y, z, nx, , nz, area]) => {
          if (!near) return 0;
          const p = [m.x + x * c - z * s, m.y + y, m.z + x * s + z * c], d = [p[0] - f.o[0], p[1] - f.o[1], p[2] - f.o[2]], r = Math.hypot(...d);
          const cosT = -((nx * c - nz * s) * d[0] + (nx * s + nz * c) * d[2]) / r;
          if (cosT <= 0.02 || r > maxR || r < 0.3 || f.toSlider(p)[1] < 0.2) return 0;
          const T = world.trace(f.o, d.map(v => v / r), r);
          if (T.solid) return 0;
          q.seen = true;
          return Math.sqrt(R.sigma0(mat, cosT) * area) * beam(Math.asin(d[1] / r)) * Math.pow(10, -(airLoss(env, r, leafPath(T.leaves, r)) + (T.glass ? 6 : 0)) / 20);
        }));
      }
    }
    return rec.filter(q => q.seen).map(q => ({ kind: q.m.kind, step_s: KEY, look_s: LOOK, points: q.pts.map(p => p.slice(0, 3)), pose: q.pose, amplitude: q.amp }));
  }

  /* place: slider center {x, z, height above the ground, yaw} with yaw as in scenes.js.
   * Options: rays, maxR, reflectors, edge, passes, seconds (one pass), pause (between passes), moving, seed, env. */
  function capture(scene, place, options = {}) {
    const o = Object.assign({ rays: 60000, maxR: 30, reflectors: 5, edge: 0.1, passes: 1, seconds: 50, pause: 20, moving: true, seed: 1, env: scene.env || {} }, options);
    const rng = P.makeRng(o.seed), at = { x: place.x, z: place.z, yaw: place.yaw, y: scene.standY(place.x, place.z) + place.height };
    if (![at.x, at.y, at.z, at.yaw].every(Number.isFinite) || Math.max(Math.abs(at.x), Math.abs(at.z)) > scene.half) throw new Error('place the slider inside the scene');
    const f = frame(at), movers = scene.movers, world = new P.World(scene), saved = movers.map(m => ({ s: m.s, v: m.v, walked: m.walked })), clock = scene.clock;
    try {
      scene.movers = [];
      if (scene.objs.some(b => !b.leaf && inside(b, f.o, 0.1))) throw new Error('the slider is inside an object. Move it');
      const points = [], outline = [], cols = Math.round(Math.sqrt(o.rays * 1.4)), rows = Math.round(o.rays / cols), A = 55 * DEG, lo = -50 * DEG, hi = 30 * DEG;
      const da = 2 * A / cols, de = (hi - lo) / rows;
      let nearest = Infinity;
      const add = (h, d, el, loss) => {
        if (h.t < 0.3 || h.t > o.maxR) return;
        const cosT = h.n ? Math.min(1, Math.abs(d[0] * h.n[0] + d[1] * h.n[1] + d[2] * h.n[2])) : 1, patch = h.t * h.t * da * de * Math.cos(el) / Math.max(0.02, cosT);
        const p = f.toSlider([f.o[0] + d[0] * h.t, f.o[1] + d[1] * h.t, f.o[2] + d[2] * h.t]);
        points.push([p[0], p[1], p[2], Math.sqrt(R.sigma0(h.mat, cosT) * patch) * beam(el) * Math.pow(10, -loss / 20)]);
        if (h.obj && h.mat !== 'leaf') outline.push(p.map(v => +v.toFixed(3)));
      };
      for (let i = 0; i < cols; i++) for (let j = 0; j < rows; j++) {
        const az = -A + (i + rng()) * da, el = lo + (j + rng()) * de, d3 = f.toScene(Math.sin(az) * Math.cos(el), Math.cos(az) * Math.cos(el), Math.sin(el)), d = d3.map((v, a) => v - f.o[a]);
        const T = world.trace(f.o, d, o.maxR), L = P.leafEvent(T.leaves, rng);
        if (T.solid && Math.abs(az) < 0.3 && Math.abs(el) < 0.1) nearest = Math.min(nearest, T.solid.t);
        if (L && (!T.solid || L.t < T.solid.t)) add(L, d, el, airLoss(o.env, L.t, leafPath(T.leaves, L.t)));
        if (T.glass) add(T.glass, d, el, airLoss(o.env, T.glass.t, leafPath(T.leaves, T.glass.t)));
        if (T.solid) add(T.solid, d, el, airLoss(o.env, T.solid.t, leafPath(T.leaves, T.solid.t)) + (T.glass ? 6 : 0));
      }
      const targets = placeReflectors(scene, world, f, o.env, o.reflectors, o.edge, rng);
      const passes = [];
      for (let k = 0; k < o.passes; k++) passes.push({ movers: [] });
      if (o.moving && movers.length) {
        scene.movers = movers;
        const still = { trace: (a, d, r) => { scene.movers = []; try { return world.trace(a, d, r); } finally { scene.movers = movers; } } };
        const skins = movers.map(m => skin(m.shapes[0], m.kind === 'person' ? 80 : 300, rng));
        for (const pass of passes) {
          pass.movers = follow(scene, still, f, at.yaw, o.env, o.seconds, o.maxR, skins);
          for (let t = 0; t < o.pause; t += KEY) scene.stepMovers(KEY, null);
        }
      }
      const thin = Math.max(1, Math.ceil(outline.length / 6000));
      return { points, outline: outline.filter((_, i) => i % thin === 0), targets, passes, nearest, place: Object.assign({}, place) };
    } finally {
      scene.movers = movers;
      movers.forEach((m, i) => { Object.assign(m, saved[i]); scene.advance(m, 0); }); scene.clock = clock;
    }
  }
  function inside(b, p, gap) {
    if (b.k === 'cyl') return Math.hypot(p[0] - b.x, p[2] - b.z) < b.r + gap && p[1] > b.y0 - gap && p[1] < b.y0 + b.h + gap;
    if (b.k === 'ell') return ((p[0] - b.x) / (b.rx + gap)) ** 2 + ((p[1] - b.y) / (b.ry + gap)) ** 2 + ((p[2] - b.z) / (b.rz + gap)) ** 2 < 1;
    const x = p[0] - b.x, z = p[2] - b.z;
    return Math.abs(x * b.c - z * b.s) < b.sx / 2 + gap && Math.abs(p[1] - b.y) < b.sy / 2 + gap && Math.abs(x * b.s + z * b.c) < b.sz / 2 + gap;
  }

  const api = { capture, frame, beam };
  if (node) module.exports = api; else root.SimScan = api;
})(typeof window !== 'undefined' ? window : globalThis);
