/* Checks for radar_odometry.js, and the results table used in the paper.
 * Run: node validate.js            checks, with a comparison over 10 loops and 20 truck scenes
 *      node validate.js --write    also saves results.json */
const { Worker, isMainThread, parentPort, workerData } = require('worker_threads');
const os = require('os'), fs = require('fs'), path = require('path');
const R = require('./radar_odometry.js');

function trial({ scenario, seed }) {
  const cfg = { ...R.DEFAULTS, seed }, w = R.makeWorld(scenario, cfg), od = R.METHODS.map(m => new R.Odometry(m.id, cfg, w.truth[0])), map = new R.Mapper(cfg);
  let n = 0, peak = 0;
  for (let i = 0; i < w.frames; i++) {
    const s = w.scan(i); n += s.points.length; peak = Math.max(peak, s.points.filter(p => p.kind === 1).length / s.points.length);
    od.forEach(o => { o.step(s); if (o.id === 'radar' && scenario === 'loop') map.step(o.pose, s, o.last.inliers); });
  }
  const out = { scenario, seed, loops: od.find(o => o.id === 'loop').closer.closed.length, points: n / w.frames, peak, scores: Object.fromEntries(od.map(o => [o.id, R.score(o.path, w.truth)])) };
  if (scenario === 'loop') {
    const ref = R.visibleReference(w, cfg), rand = R.rng(seed), some = map.raw.map(p => [rand(), p]).sort((a, b) => a[0] - b[0]).slice(0, map.global.length).map(p => p[1]);
    const m = A => { const acd = R.chamfer(A, ref); return { points: A.length, acd, scd: acd + R.chamfer(ref, A) }; };
    out.map = { none: m(map.raw), random: m(some), filtered: m(map.global) };
  }
  return out;
}

if (!isMainThread) { for (const j of workerData) parentPort.postMessage(trial(j)); }
else (async () => {
  let bad = 0;
  const check = (name, ok, info = '') => { if (!ok) bad++; console.log(`${ok ? 'ok  ' : 'FAIL'} ${name} ${info}`); };
  const near = (a, b, t) => Math.abs(a - b) <= t, D = Math.PI / 180, clean = { ...R.DEFAULTS, sigR: 0, sigAz: 0, sigV: 0, clutter: 0, traffic: false, gyroBias: 0, gyroNoise: 0 };

  { // Pose maths
    const u = [0.8, 0.05, 0.03], T = R.exp(u), I = R.mul(T, R.inv(T));
    check('Log undoes Exp', R.log(T).every((x, i) => near(x, u[i], 1e-12)));
    check('a pose times its inverse is no motion', I.every(x => near(x, 0, 1e-12)));
  }
  { // Eq. 5: compare the slope formula with a small change in the motion
    const dt = 0.1, L = 2.5, az = 0.6, f = d => R.predictDoppler(az, R.sensorVelocity(d.map(x => x / dt), L)), J = [-Math.cos(az) / dt, -Math.sin(az) / dt, -Math.sin(az) * L / dt];
    check('Doppler slopes match a small-change test', J.every((j, k) => { const h = [0, 0, 0]; h[k] = 1e-6; return near(f(h) / 1e-6, j, 1e-5); }));
  }
  { // Loop closure: a square drive whose links agree must be recovered exactly from a bent first guess
    const rand = R.rng(4), true_ = [[0, 0, 0]], turn = i => R.exp([4, 0, i % 5 === 4 ? Math.PI / 2 : 0.05]); for (let i = 0; i < 19; i++) true_.push(R.mul(true_[i], turn(i)));
    const w = [400, 400, 9000], links = true_.slice(1).map((p, i) => ({ i, j: i + 1, Z: R.mul(R.inv(true_[i]), p), w })); links.push({ i: 0, j: 19, Z: R.mul(R.inv(true_[0]), true_[19]), w });
    const X = R.optimiseGraph(true_.map((p, i) => i ? p.map((v, k) => v + (rand() - 0.5) * (k < 2 ? 1 : 0.1)) : p), links, 20);
    check('path correction recovers a known path', X && X.every((p, i) => Math.hypot(p[0] - true_[i][0], p[1] - true_[i][1]) < 1e-6));
    const c = { ...R.DEFAULTS, seed: 2 }, W = R.makeWorld('truck', c), o = new R.Odometry('loop', c, W.truth[0]); for (let i = 0; i < W.frames; i++) o.step(W.scan(i));
    check('no loop is claimed on a straight road', o.closer.closed.length === 0);
  }
  { // Perfect data must give nearly perfect answers
    const w = R.makeWorld('loop', clean), od = R.METHODS.map(m => new R.Odometry(m.id, clean, w.truth[0])); let err = 0;
    for (let i = 0; i < 150; i++) { const s = w.scan(i); for (const p of s.points) err = Math.max(err, Math.abs(p.vd - R.predictDoppler(p.az, R.sensorVelocity(w.vel[i], clean.lever)))); od.forEach(o => o.step(s)); }
    check('noise-free Doppler follows Eq. 3', err < 1e-9);
    const v = od[1].v, t = w.vel[149]; check('noise-free speed and turn rate recovered', near(v[0], t[0], 1e-6) && near(v[2], t[2], 1e-6));
    for (const o of od.slice(1)) { const s = R.score(o.path, w.truth.slice(0, 150)); check(`noise-free ${o.id}: under 1 cm a step`, s.rpe < 0.01, `${(s.rpe * 1000).toFixed(1)} mm`); }
  }
  { // Every number printed in the paper's worked examples
    const say = (name, got, want, t) => check(`worked example, ${name}`, near(got, want, t), `${got.toFixed(5)}`);
    const lam = 299792458 / 77e9; say('1 wavelength mm', lam * 1e3, 3.893, 5e-4); say('1 Doppler shift Hz', 2 * 10 / lam, 5137, 0.5);
    say('2 x', 2.5 + 20 * Math.cos(30 * D), 19.82, 5e-3); say('2 y', 20 * Math.sin(30 * D), 10, 1e-9);
    say('3 at 60 deg', R.predictDoppler(60 * D, [10, 0]), -5, 1e-9);
    const vS = R.sensorVelocity([8, 0, 0.3], 2.5); say('4 sideways', vS[1], 0.75, 1e-12); say('4 Doppler', R.predictDoppler(30 * D, vS), -7.303, 5e-4);
    const two = R.fitSensorVelocity([{ az: 0, vd: -8 }, { az: 30 * D, vd: -7.303 }]); say('5 v_x', two[0], 8, 1e-3); say('5 v_y', two[1], 0.75, 1e-3);
    const ls = R.fitSensorVelocity([{ az: 0, vd: -8.1 }, { az: 30 * D, vd: -7.2 }, { az: -30 * D, vd: -6.6 }]); say('6 v_x', ls[0], 8.0205, 5e-5); say('6 v_y', ls[1], 0.6, 1e-9);
    const N = (P, w) => Math.log(1 - P) / Math.log(1 - w * w); say('7 half fixed', N(0.99, 0.5), 16.01, 5e-3); say('7 one in five', N(0.99, 0.2), 112.8, 0.05);
    const T = R.mul(R.inv([10, 5, 0.10]), [10.7947, 5.0918, 0.13]), g = R.log(T).map(x => x / 0.1); say('8 speed', g[0], 8, 5e-3); say('8 sideways', g[1], 0, 5e-3); say('8 turn rate', g[2], 0.3, 1e-9);
    say('9 truck Doppler', R.predictDoppler(20 * D, [8, 0]) + 5.5 * Math.sin(20 * D), -5.636, 5e-4); say('9 expected', R.predictDoppler(20 * D, [8, 0]), -7.518, 5e-4); say('9 blind angle', Math.asin(0.5 / 5.5) / D, 5.22, 5e-3);
    const q = R.apply([0.8, 0.1, 5 * D], 20, 4); say('10 x', q[0], 20.375, 5e-4); say('10 y', q[1], 5.828, 5e-4);
    say('11 weight 0.1 m', R.gmWeight(0.1, 0.5), 0.925, 5e-4); say('11 weight 1.5 m', R.gmWeight(1.5, 0.5), 0.01, 1e-9);
    const s = R.solve3([[2, 0, 0], [0, 2, 20], [0, 20, 250]], [0.2, 0.24, 2.9]); say('12 dx', s[0], 0.1, 1e-9); say('12 dy', s[1], 0.02, 1e-9); say('12 turn', s[2], 0.01, 1e-9);
    say('13 blended step', (0.9 * 0.9 + 0.1 * 8 / 0.1) / (0.9 + 0.1 / 0.01), 0.8083, 5e-5);
    const A = [[0, 0], [2, 0.5], [4, 3]], B = [[0, 0.3], [2, 0], [4, 0]]; say('14 ACD', R.chamfer(A, B), 3.1133, 5e-5); say('14 SCD', R.chamfer(A, B) + R.chamfer(B, A), 4.6433, 5e-5);
    const tr = (deg, side) => R.forwardVote([0, 1e-7, 2e-7].map(d => ({ az: deg * D + d, vd: R.predictDoppler(deg * D, [8, 0]) + side * Math.sin(deg * D) })), 0, R.DEFAULTS).v;
    say('15 post', tr(30, 0), 8, 1e-5); say('15 truck 20 left', tr(20, 5.5), 6.00, 5e-3); say('15 truck 20 right', tr(-20, 5.5), 10.00, 5e-3); say('15 truck 40 left', tr(40, 5.5), 3.38, 6e-3);
    say('16 heading deg', 0.2 * 10, 2, 1e-9); say('16 sideways m', 0.5 * 8 * 0.2 * D * 100, 1.40, 5e-3);
    const one = [1, 1, 1], line = m => R.optimiseGraph([[0, 0, 0], [m[0], 0, 0], [m[0] + m[1], 0, 0], [m[0] + m[1] + m[2], 0, 0]], [...m.map((z, i) => ({ i, j: i + 1, Z: [z, 0, 0], w: one })), { i: 0, j: 3, Z: [0, 0, 0], w: one }]).map(p => p[0]);
    const l = line([10.2, 5.1, -14.9]); say('17 stop 1', l[1], 10.1, 1e-6); say('17 stop 2', l[2], 15.1, 1e-6); say('17 stop 3', l[3], 0.1, 1e-6);
    const pr = line([8.1, 4.1, -11.9]); say('problem 11 stop 1', pr[1], 8.025, 1e-6); say('problem 11 stop 2', pr[2], 12.05, 1e-6); say('problem 11 stop 3', pr[3], 0.075, 1e-6);
    say('problem 10', -(-5.90 + 0.1 * 2.5 * Math.sin(-40 * D)) / Math.cos(40 * D), 7.91, 5e-3);
    const e = R.mul(R.inv([0.8, 0, 0.02]), [0.83, 0.04, 0.03]); say('18 step error m', Math.hypot(e[0], e[1]), 0.05, 1e-9); say('18 step error deg', e[2] / D, 0.573, 5e-4);
  }

  // Comparison, spread over the processor cores (one is left free)
  const jobs = [...Array(10).keys()].map(i => ({ scenario: 'loop', seed: i + 1 })).concat([...Array(20).keys()].map(i => ({ scenario: 'truck', seed: i + 1 })));
  const n = Math.max(1, Math.min(4, os.cpus().length - 1)), out = [];
  await Promise.all([...Array(n).keys()].map(k => new Promise((ok, no) => { const w = new Worker(__filename, { workerData: jobs.filter((_, i) => i % n === k) }); w.on('message', m => out.push(m)); w.on('error', no); w.on('exit', ok); })));
  out.sort((a, b) => a.scenario.localeCompare(b.scenario) || a.seed - b.seed);
  const med = a => { a = [...a].sort((x, y) => x - y); const h = a.length >> 1; return a.length % 2 ? a[h] : (a[h - 1] + a[h]) / 2; }, sum = {};
  for (const sc of ['loop', 'truck']) {
    const t = out.filter(o => o.scenario === sc); sum[sc] = { runs: t.length, points: med(t.map(o => o.points)), peak: med(t.map(o => o.peak)), methods: {} };
    console.log(`\n${R.SCENARIOS[sc]}: ${t.length} runs, ${sum[sc].points.toFixed(0)} points a scan. Medians:`);
    for (const m of R.METHODS) {
      const g = k => t.map(o => o.scores[m.id][k]), end = g('end'), r = sum[sc].methods[m.id] = { rpe: med(g('rpe')), rpeDeg: med(g('rpeDeg')), mean: med(g('mean')), end: med(end), worst: Math.max(...end), lost: end.filter(e => e > 5).length };
      console.log(`  ${m.name.padEnd(24)} step ${(r.rpe * 100).toFixed(2)} cm ${r.rpeDeg.toFixed(3)} deg   average off ${r.mean.toFixed(2)} m   end ${r.end.toFixed(2)} m   worst ${r.worst.toFixed(1)} m   over 5 m off: ${r.lost}`);
    }
  }
  const loops = out.filter(o => o.map); sum.map = {};
  for (const k of ['none', 'random', 'filtered']) { sum.map[k] = Object.fromEntries(['points', 'acd', 'scd'].map(f => [f, med(loops.map(o => o.map[k][f]))])); console.log(`  map ${k.padEnd(9)} ${sum.map[k].points.toFixed(0)} points  ACD ${sum.map[k].acd.toFixed(2)} m²  SCD ${sum.map[k].scd.toFixed(2)} m²`); }
  console.log('');
  const L = sum.loop.methods, K = sum.truck.methods;
  check('city block: Doppler methods beat plain ICP per step', ['kellner', 'filter', 'radar', 'both'].every(m => L[m].rpe < L.icp.rpe / 3));
  check('truck: the velocity filter beats Doppler only', K.filter.rpeDeg < K.kellner.rpeDeg / 3 && K.filter.lost < K.kellner.lost);
  check('truck: gyro + radar ICP is lost less often than the filter', K.gyro.lost < K.filter.lost);
  check('city block: loop closure lowers the average error along the path', L.loop.mean < L.gyro.mean * 0.7 && L.loop.lost === 0);
  check('map filter moves the map closer to the truth', sum.map.filtered.acd < sum.map.random.acd && sum.map.filtered.scd < sum.map.random.scd);
  if (process.argv.includes('--write')) fs.writeFileSync(path.join(__dirname, 'results.json'), JSON.stringify({ note: 'Simulated. Written by: node validate.js --write', summary: sum, runs: out }, null, 1));
  console.log(bad ? `${bad} check(s) failed` : 'All checks passed'); process.exitCode = bad ? 1 : 0;
})();
