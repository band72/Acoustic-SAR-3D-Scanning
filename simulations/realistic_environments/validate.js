/* Checks the physics and scenes without a browser: node validate.js [--write]
 * Each scene and condition runs in its own process. */
const P = require('./physics.js'), { SCENES } = require('./scenes.js');
let bad = 0;
const check = (name, ok, info = '') => { if (!ok) bad++; console.log(`${ok ? 'ok  ' : 'FAIL'} ${name} ${info}`); };
const near = (a, b, tol) => Math.abs(a - b) <= tol;

check('ISO 9613-1 at 1 kHz, 20 C, 50%', near(P.isoAbsorption(1000, 20, 50) * 1000, 4.66, 0.05), (P.isoAbsorption(1000, 20, 50) * 1000).toFixed(2) + ' dB/km');
check('ISO 9613-1 at 21 kHz, 20 C, 50%', near(P.isoAbsorption(21000, 20, 50), 0.565, 0.005), P.isoAbsorption(21000, 20, 50).toFixed(3) + ' dB/m');
check('speed of sound at 20 C', near(P.speedOfSound(20), 343.21, 0.02));
{ // closed-form ray intersections
  const yaw = 0.5, b = { k: 'box', x: 5, y: 1, z: 0, sx: 2, sy: 2, sz: 2, c: 1, s: 0 };
  check('ray hits box face', near(P.hitShape([0, 1, 0], [1, 0, 0], b).t, 4, 1e-9));
  const r = Object.assign({}, b, { c: Math.cos(yaw), s: Math.sin(yaw), sx: 40 }), h = P.hitShape([5, 1, 9], [0, 0, -1], r);
  check('ray hits rotated wall', near(h.t, 9 - 1 / Math.cos(yaw), 1e-9) && near(h.n[2], Math.cos(yaw), 1e-9));
  check('ray hits cylinder', near(P.hitShape([0, 1, 0], [1, 0, 0], { k: 'cyl', x: 5, z: 0, y0: 0, h: 2, r: 0.5 }).t, 4.5, 1e-9));
  check('ray hits ellipsoid', near(P.hitShape([0, 1, 0], [1, 0, 0], { k: 'ell', x: 5, y: 1, z: 0, rx: 2, ry: 1, rz: 1 }).t, 3, 1e-9));
}
const { execFile } = require('child_process');
{ // camera depth error against the textbook stereo formula, z^2 * disparity / (focal * baseline)
  const s = new P.Simulator(SCENES.park(), 1), y = s.pose.yaw, side = [Math.cos(y + Math.PI / 4), 0, Math.sin(y + Math.PI / 4)], ahead = [Math.cos(y), 0, Math.sin(y)];
  s.cfg.multiview = false; check('single stereo pair at 10 m', near(s.cameraSigma(10, side), 100 * 0.25 / (1060 * 0.12), 1e-9), (s.cameraSigma(10, side) * 100).toFixed(1) + ' cm');
  s.cfg.multiview = true; check('combined views help sideways, not straight ahead', s.cameraSigma(10, side) < 0.05 && s.cameraSigma(10, ahead) > 0.19, `${(s.cameraSigma(10, side) * 100).toFixed(1)} and ${(s.cameraSigma(10, ahead) * 100).toFixed(1)} cm`);
}
{ // track adjustment
  const n = 101, q = new Array(100).fill(1), x = P.solveTrack(n, q, [[0, 0, 1e-9], [100, 5, 1e-9]], []);
  check('adjustment spreads drift evenly between control points', near(x[50], 2.5, 1e-5) && near(x[20], 1, 1e-5));
  const rel = [[0, 100, 4, 1e-4], [2, 98, 1, 0.5]], abs = [[0, 0, 1e-4], [40, 1, 2]], y = P.solveTrack(n, q, abs, rel); let worst = 0;
  for (let i = 0; i < n; i++) { let g = 0; if (i) g += y[i] - y[i - 1]; if (i < 100) g += y[i] - y[i + 1]; for (const [k, z, v] of abs) if (k === i) g += (y[i] - z) / v; for (const [a, b, z, v] of rel) { if (a === i) g -= (y[b] - y[a] - z) / v; if (b === i) g += (y[b] - y[a] - z) / v; } worst = Math.max(worst, Math.abs(g)); }
  check('adjustment with loop closure is a least-squares minimum', worst < 1e-3, worst.toExponential(1));
}
{ // real check points, using made-up numbers with known answers
  const M = require('./measured.js'), f = M.parse(M.HEADER + '\r\nforest,,radar,a,0,0,0,0.03,0.04,0,5,5.02,"x, y"\r\nforest,,radar,b,1,1,1,1,1,1.12,20,19.98,\nforest,,radar,c,,,,,,,30,30.02,\npark,,lidar,d,0,0,0,1,0,0,,,\nforest,,radar,e,0,0,,1,0,0,,,\nforest,,sonar,f,0,0,0,1,0,0,,,\n'), r = M.summarize(f.rows, 'forest').radar;
  check('real check points give the known errors', r.points === 3 && near(r.rmse, Math.sqrt((0.0025 + 0.0144) / 2), 1e-9) && near(r.near, 0.05, 1e-9) && near(r.p95, 0.12, 1e-9) && near(r.rangeRmse, 0.02, 1e-9));
  check('bad check-point rows are reported, other scenes kept apart', f.errors.length === 2 && !M.summarize(f.rows, 'forest').lidar && M.summarize(f.rows, 'park').lidar.points === 1, f.errors.join('; '));
  const real = M.parse(require('fs').readFileSync(__dirname + '/measured_checkpoints.csv', 'utf8')); check('measured_checkpoints.csv is readable', !real.errors.length, `${real.rows.length} real check points`);
}
const rows = [];
function layoutChecks(id) {
  const S = SCENES[id](), W = new P.World(S);
  // Grid tracing must agree with testing every object
  const rng = P.makeRng(5); let miss = 0;
  S.resetMovers();
  for (let i = 0; i < 1500; i++) {
    const p = S.pathAt(rng() * S.length), a = rng() * 6.283, e = rng.range(-0.4, 0.4), o = [p.x, p.y + 1.2, p.z], d = [Math.cos(a) * Math.cos(e), Math.sin(e), Math.sin(a) * Math.cos(e)];
    let best = W.groundHit(o, d, 40); best = best ? best.t : Infinity;
    for (const b of S.objs.concat(S.movers.flatMap(m => m.shapes))) if (!b.leaf && b.mat !== 'glass') { const h = P.hitShape(o, d, b); if (h && h.t > 1e-4 && h.t < 40) best = Math.min(best, h.t); }
    const g = W.trace(o, d, 40).solid; if (Math.abs((g ? g.t : Infinity) - best) > 1e-6 && !(g === null && best === Infinity)) miss++;
  }
  check(`${id}: grid tracing matches brute force`, miss === 0, `${miss}/1500 differ, ${S.objs.length} objects`);
  // The rover must not drive through anything
  let clear = Infinity, where = '';
  for (let s = 0; s < S.length; s += 0.25) {
    const p = S.pathAt(s);
    for (const b of S.objs) {
      if (b.leaf) continue;
      const lo = b.k === 'cyl' ? b.y0 : b.y - (b.k === 'ell' ? b.ry : b.sy / 2), hi = b.k === 'cyl' ? b.y0 + b.h : b.y + (b.k === 'ell' ? b.ry : b.sy / 2);
      if (hi < p.y + 0.2 || lo > p.y + 1.4) continue;
      const dx = p.x - b.x, dz = p.z - b.z; let q;
      if (b.k === 'box') q = Math.hypot(Math.max(0, Math.abs(dx * b.c - dz * b.s) - b.sx / 2), Math.max(0, Math.abs(dx * b.s + dz * b.c) - b.sz / 2)); else q = Math.hypot(dx, dz) - (b.k === 'cyl' ? b.r : Math.max(b.rx, b.rz));
      if (q < clear) { clear = q; where = `${b.mat} at ${b.x.toFixed(1)}, ${b.z.toFixed(1)}`; }
    }
  }
  check(`${id}: rover route is clear`, clear > 0.4, `${clear.toFixed(2)} m, nearest ${where}; route ${S.length.toFixed(0)} m`);
}
function measure(id, cond) {
  const per = { }, fix = [];
  for (const seed of [1, 2, 3, 4, 5]) {
    const sim = new P.Simulator(SCENES[id](), seed);
    const opt = { 'no survey': [0, false], 'loops only': [0, true], 'control only': [25, false] }[cond]; if (opt) { [sim.cfg.control, sim.cfg.loops] = opt; sim.reset(); }
      const mode = { 'weak RTK': 'site', 'ideal RTK': 'rtk' }[cond]; if (mode) { sim.cfg.positioning = mode; sim.reset(); } if (cond === 'dark + fog') Object.assign(sim.env, { light: 0.03, visM: 25 });
    for (let k = 0; k < (sim.scene.length + 15) / 0.12; k++) { sim.stepPose(0.1); sim.scene.stepMovers(0.1, sim.pose); sim.scan(0.1); }
    sim.adjust(); const r = sim.summary(); fix.push([100 * sim.fixTime / sim.time, sim.maxGap]); for (const s in r) (per[s] = per[s] || []).push(r[s]);
  }
  for (const s in per) {
    const m = k => per[s].reduce((a, r) => a + (r[k] || 0), 0) / 5;
    rows.push([id, cond, s, Math.round(m('points')), (m('detect') * 100).toFixed(1), (m('rangeRmse') * 100).toFixed(1), (m('rmse') * 100).toFixed(1), (m('p95') * 100).toFixed(0), (m('near') * 100).toFixed(1), Math.round(m('moving')), Math.round(m('ghost')), cond.includes('RTK') || id === 'office' ? '' : fix[0][0].toFixed(0), cond.includes('RTK') || id === 'office' ? '' : fix[0][1].toFixed(0)]);
  }
}
const head = ['scene', 'condition', 'sensor', 'points', 'detected_pct', 'range_rmse_cm', 'position_rmse_cm', 'position_p95_cm', 'rmse_within_10m_cm', 'moving_removed', 'ghost_points', 'rtk_fixed_pct', 'longest_gap_m'];
if (process.argv[2] === '--job') {
  const [, , , id, cond] = process.argv;
  if (cond === 'layout') layoutChecks(id); else { measure(id, cond); process.stdout.write(JSON.stringify(rows)); }
  process.exit(bad ? 1 : 0);
}
const job = (id, cond) => new Promise(res => execFile(process.execPath, [__filename, '--job', id, cond], (e, out, err) => { if (e) { bad++; if (err) console.log(err); } res(out); }));
(async () => {
  const ids = Object.keys(SCENES), conds = ['clear', 'dark + fog', 'no survey', 'loops only', 'control only', 'ideal RTK', 'weak RTK'];
  for (const out of await Promise.all(ids.map(id => job(id, 'layout')))) process.stdout.write(out.split('\n').filter(l => /^(ok|FAIL) +(forest|park|city|office)/.test(l)).join('\n') + '\n');
  const runs = ids.flatMap(id => conds.filter(c => id !== 'office' ? c !== 'weak RTK' || id !== 'park' : !c.includes('RTK')).map(c => [id, c]));
  const res = new Array(runs.length), cpus = require('os').cpus().length, workers = process.env.CI ? cpus : Math.max(1, cpus - 3); let next = 0;
  await Promise.all(Array.from({ length: workers }, async () => { while (next < runs.length) { const i = next++; res[i] = await job(...runs[i]); } }));
  for (const r of res) { const i = r.indexOf('[['); if (i >= 0) rows.push(...JSON.parse(r.slice(i))); }
  check('every scene produced statistics', rows.length === runs.length * 4, rows.length + ' rows');
  console.log('\n' + [head, ...rows].map(r => r.map((c, i) => String(c).padEnd([8, 11, 9][i] || 17)).join(' ')).join('\n'));
  if (process.argv.includes('--write')) require('fs').writeFileSync(__dirname + '/simulated_results.csv', [head, ...rows].map(r => r.join(',')).join('\n') + '\n');
  console.log(bad ? `\n${bad} check(s) failed` : '\nAll checks passed');
  process.exit(bad ? 1 : 0);
})();
