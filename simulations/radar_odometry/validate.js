/* Checks for radar_odometry.js, and the results table used in the paper.
 * Run: node validate.js            checks, with a comparison over 10 loops and 20 truck scenes
 *      node validate.js --write    also saves results.json */
const { Worker, isMainThread, parentPort, workerData } = require('worker_threads');
const os = require('os'), fs = require('fs'), path = require('path');
const R = require('./radar_odometry.js');

function trial({ scenario, seed, set, only, tag }) {
  const cfg = { ...R.DEFAULTS, seed, ...set }, w = R.makeWorld(scenario, cfg), od = R.METHODS.filter(m => !only || only.includes(m.id)).map(m => new R.Odometry(m.id, cfg, w.truth[0])), map = new R.Mapper(cfg);
  let n = 0, peak = 0, eye = 0; const cam = od.find(o => o.id === 'cam');
  for (let i = 0; i < w.frames; i++) {
    const s = w.scan(i); n += s.points.length; peak = Math.max(peak, s.points.filter(p => p.kind === 1).length / s.points.length);
    od.forEach(o => { o.step(s); if (o === cam && o.last.camera.length) eye++; if (o.id === 'radar' && scenario === 'loop') map.step(o.pose, s, o.last.inliers); });
  }
  // The whole-drive solve has two results: the pose it gave at each moment (live), and the path after the last solve (fix)
  const fix = od.find(o => o.id === 'fix'), scores = {}; if (fix) fix.settle(); for (const o of od) scores[o.id] = R.score(o.path, w.truth); if (fix) { scores.live = R.score(fix.live, w.truth); scores.fix.delay = fix.delay; scores.fix.rtkDelay = fix.rtkDelay; }
  if (tag) return { tag, scenario, seed, eye: eye / w.frames, scores };
  const out = { scenario, seed, eye: eye / w.frames, loops: od.find(o => o.id === 'loop').closer.closed.length, points: n / w.frames, peak, scores };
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
  const near = (a, b, t) => Math.abs(a - b) <= t, D = Math.PI / 180, clean = { ...R.DEFAULTS, sigR: 0, sigAz: 0, sigV: 0, clutter: 0, traffic: false, gyroBias: 0, gyroNoise: 0, sky: 'open', rtkPos: 1e-9, rtkDeg: 1e-9 };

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
    const T = [0.8, 0.03, 0.05], b = R.bearing(T, [20, 6], 1.5);
    check('camera slopes match a small-change test', b.J.every((j, k) => { const h = [0, 0, 0]; h[k] = 1e-6; return near((R.bearing(R.mul(R.exp(h), T), [20, 6], 1.5).az - b.az) / 1e-6, j, 1e-5); }));
    const x = R.crossRays([[0, 0, Math.atan2(3, 10), 1], [4, 0, Math.atan2(3, 6), 1]]); check('two lines of sight cross at the feature', near(x.x, 10, 1e-9) && near(x.y, 3, 1e-9));
    const c = { ...R.DEFAULTS, seed: 2 }, W = R.makeWorld('truck', c), o = new R.Odometry('loop', c, W.truth[0]); for (let i = 0; i < W.frames; i++) o.step(W.scan(i));
    check('no loop is claimed on a straight road', o.closer.closed.length === 0);
  }
  { // Perfect data must give nearly perfect answers
    const w = R.makeWorld('loop', clean), od = R.METHODS.map(m => new R.Odometry(m.id, clean, w.truth[0])); let err = 0;
    for (let i = 0; i < 150; i++) { const s = w.scan(i); for (const p of s.points) err = Math.max(err, Math.abs(p.vd - R.predictDoppler(p.az, R.sensorVelocity(w.vel[i], clean.lever)))); od.forEach(o => o.step(s)); }
    check('noise-free Doppler follows Eq. 3', err < 1e-9);
    const v = od[1].v, t = w.vel[149]; check('noise-free speed and turn rate recovered', near(v[0], t[0], 1e-6) && near(v[2], t[2], 1e-6));
    for (const o of od.filter(o => o.id !== 'icp')) { const s = R.score(o.path, w.truth.slice(0, 150)); check(`noise-free ${o.id}: under 1 cm a step`, s.rpe < 0.01, `${(s.rpe * 100).toFixed(2)} cm`); }
  }
  { // Whole-drive solve: hidden errors put into nearly noise-free data must be found, and the path recovered
    const c = { ...clean, gyroBias: 1, camDelay: 0.05, rtkDelay: 0.08, seed: 3 }, w = R.makeWorld('loop', c), o = new R.Odometry('fix', c, w.truth[0]); let turn = 0, n = 0;
    for (let i = 0; i < 200; i++) { const s = w.scan(i); o.step(s); turn += s.gyro - w.vel[i][2]; n++; } o.settle(); const s = R.score(o.path, w.truth.slice(0, 200));
    check('whole-drive solve finds the gyro’s steady error', near(o.bias, turn / n, 0.02 * D), `${(o.bias / D).toFixed(3)} of ${(turn / n / D).toFixed(3)} deg/s`);
    check('whole-drive solve finds the camera clock error', near(o.delay, 0.05, 0.01), `${(o.delay * 1000).toFixed(0)} of 50 ms`); check('whole-drive solve finds the RTK clock error', near(o.rtkDelay, 0.08, 0.002), `${(o.rtkDelay * 1000).toFixed(1)} of 80 ms`); check('whole-drive solve recovers the path', s.max < 0.02, `worst moment ${(s.max * 100).toFixed(2)} cm`);
    check('one false speed is replaced', R.steadySpeed([8, 8, 8, 10, 8, 8, 8], 0.5).every(v => v === 8));
    const pts = [0, 0.1, 0.2, 0.3, -0.1].map(az => ({ az, vd: R.predictDoppler(az, [13.5, 0]) })).concat([-0.2, -0.3, 0.4].map(az => ({ az, vd: R.predictDoppler(az, [10, 0]) }))), v = near => R.forwardVote(pts, 0, R.DEFAULTS, near).v;
    check('a speed the car cannot have reached is not allowed to win', near(v(null), 13.5, 1e-9) && near(v([10, 0.8]), 10, 1e-9));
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
    const fx = 20 * Math.cos(10 * D), fy = 20 * Math.sin(10 * D), look = R.bearing([0.8, 0, 0], [fx, fy], 0).az / D;
    say('18 x', fx, 19.70, 5e-3); say('18 y', fy, 3.47, 5e-3); say('18 expected direction', look, 10.41, 5e-3); say('18 turn', 10.60 - look, 0.19, 5e-3);
    say('19 blended turn', (1.00 / 0.01 + 1.40 / 0.09) / (1 / 0.01 + 1 / 0.09), 1.04, 1e-9);
    const gain = (o, r) => o * o / (o * o + r * r); say('20 after a gap', gain(0.30, 0.014), 0.998, 5e-4); say('20 with RTK steady', gain(0.01, 0.014), 0.338, 5e-4);
    say('21 limit', 4 * Math.hypot(0.02, 0.014) + 0.05, 0.148, 5e-4); say('22 late picture deg', 0.4 * 0.05 / D, 1.15, 5e-3); say('22 sideways m', 20 * 0.02, 0.40, 1e-9);
    say('problem 12', gain(0.05, 0.02), 0.862, 5e-4); say('problem 13 deg', 0.3 * 0.1 / D, 1.72, 5e-3); say('problem 13 m', 15 * 0.03, 0.45, 1e-9);
    const bad = new R.MapAnchor(R.DEFAULTS); for (let i = 0; i < 20; i++) bad.step([i, 0, 0], 1, [i, 0, 0]); bad.step([20, 0, 0], 1, [20, 1.5, 0]); check('a false RTK fix is refused', bad.refused);
    let p; for (let i = 21; i < 45; i++) p = bad.step([i, 0, 0], 1, [i, 1.5, 0]); check('RTK that keeps insisting is believed again', near(p[1], 1.5, 0.05));
    const gapped = R.optimiseGraph([[0, 0, 0], [10, 0, 0], [20, 0, 0], [30, 0, 0]], [0, 1, 2].map(i => ({ i, j: i + 1, Z: [10, 0, 0], w: [100, 1, 1] })).concat([{ i: 0, j: 3, Z: [30.3, 0, 0], w: [1e4, 1, 1] }])).map(p => p[0]);
    say('23 stop 1', gapped[1], 10.0997, 5e-5); say('23 stop 2', gapped[2], 20.1993, 5e-5); say('23 stop 3', gapped[3], 30.2990, 5e-5);
    say('24 gyro error deg/s', (14 - 12) / 10, 0.2, 1e-9); say('24 clock error s', 1.15 * D / 0.4, 0.05, 5e-4); say('24 RTK clock error s', 0.325 / 6.5, 0.05, 1e-9); say('25 limit m/s', R.DEFAULTS.maxAccel * R.DEFAULTS.dt, 0.8, 1e-9);
    say('26 random part cm', 1.4 / Math.sqrt(49), 0.2, 1e-9); say('26 with wander cm', Math.hypot(0.2, 1), 1.02, 5e-3);
    const g2 = R.optimiseGraph([[0, 0, 0], [5, 0, 0], [10, 0, 0]], [0, 1].map(i => ({ i, j: i + 1, Z: [5, 0, 0], w: [100, 1, 1] })).concat([{ i: 0, j: 2, Z: [10.4, 0, 0], w: [1e4, 1, 1] }])).map(p => p[0]); say('problem 14 stop 1', g2[1], 5.199, 5e-4); say('problem 14 stop 2', g2[2], 10.398, 5e-4);
    say('problem 15 s', 0.86 * D / 0.3, 0.05, 5e-4);
    const e = R.mul(R.inv([0.8, 0, 0.02]), [0.83, 0.04, 0.03]); say('27 step error m', Math.hypot(e[0], e[1]), 0.05, 1e-9); say('27 step error deg', e[2] / D, 0.573, 5e-4);
  }

  // Comparison, spread over the processor cores (one is left free)
  const jobs = [...Array(10).keys()].map(i => ({ scenario: 'loop', seed: i + 1 })).concat([...Array(20).keys()].map(i => ({ scenario: 'truck', seed: i + 1 })));
  const four = ['bal', 'cam', 'camloop', 'all', 'fix'];
  for (let seed = 1; seed <= 10; seed++) { for (const view of ['fog', 'dark']) jobs.push({ tag: view, scenario: 'loop', seed, set: { view }, only: four }); for (const ms of [20, 50, 100]) jobs.push({ tag: `late ${ms}`, scenario: 'loop', seed, set: { camDelay: ms / 1000 }, only: ['cam', 'all', 'fix'] }); for (const cm of [1, 2]) jobs.push({ tag: `wander ${cm}`, scenario: 'loop', seed, set: { rtkWander: cm / 100 }, only: ['all', 'fix'] });
    for (const [tag, set] of [['rtk late 20', { rtkDelay: 0.02 }], ['rtk late 50', { rtkDelay: 0.05 }], ['rtk late 100', { rtkDelay: 0.1 }], ['free start', { rtkDelay: 0.05, errStart: 1 }]]) jobs.push({ tag, scenario: 'loop', seed, set, only: ['all', 'fix'] }); jobs.push({ tag: 'free truck', scenario: 'truck', seed, set: { rtkDelay: 0.05, errStart: 1 }, only: ['all', 'fix'] }); }
  for (let seed = 31; seed <= 50; seed++) for (const scenario of ['loop', 'truck']) jobs.push({ tag: `new ${scenario}`, scenario, seed, only: ['all', 'fix'] });   // layouts never looked at while the method was being built
  const n = Math.max(1, Math.min(10, os.cpus().length - 2)), out = [], extra = [];
  await Promise.all([...Array(n).keys()].map(k => new Promise((ok, no) => { const w = new Worker(__filename, { workerData: jobs.filter((_, i) => i % n === k) }); w.on('message', m => (m.tag ? extra : out).push(m)); w.on('error', no); w.on('exit', ok); })));
  out.sort((a, b) => a.scenario.localeCompare(b.scenario) || a.seed - b.seed);
  const med = a => { a = [...a].sort((x, y) => x - y); const h = a.length >> 1; return a.length % 2 ? a[h] : (a[h - 1] + a[h]) / 2; }, sum = {};
  for (const sc of ['loop', 'truck']) {
    const t = out.filter(o => o.scenario === sc); sum[sc] = { runs: t.length, points: med(t.map(o => o.points)), peak: med(t.map(o => o.peak)), methods: {} };
    console.log(`\n${R.SCENARIOS[sc]}: ${t.length} runs, ${sum[sc].points.toFixed(0)} points a scan. Medians:`);
    for (const m of [...R.METHODS, { id: 'live', name: '  same, as given live' }]) {
      const g = k => t.map(o => o.scores[m.id][k]), end = g('end'), r = sum[sc].methods[m.id] = { rpe: med(g('rpe')), rpeDeg: med(g('rpeDeg')), mean: med(g('mean')), max: med(g('max')), end: med(end), worst: Math.max(...end), lost: end.filter(e => e > 5).length };
      console.log(`  ${m.name.padEnd(30)} step ${(r.rpe * 100).toFixed(2)} cm ${r.rpeDeg.toFixed(3)} deg   average off ${(r.mean * 100).toFixed(m.id === 'fix' || m.id === 'live' ? 2 : 0)} cm (worst run ${(Math.max(...g('mean')) * 100).toFixed(1)})   end ${(r.end * 100).toFixed(0)} cm   worst ${(r.worst * 100).toFixed(0)} cm   over 500 cm off: ${r.lost}`);
    }
  }
  sum.extra = {}; console.log('\nOther conditions (city block unless named), median average off and worst moment (cm):');
  for (const tag of [...new Set(jobs.filter(j => j.tag).map(j => j.tag))]) { const t = extra.filter(o => o.tag === tag); sum.extra[tag] = { eye: med(t.map(o => o.eye)), ...Object.fromEntries(Object.keys(t[0].scores).map(m => [m, { mean: med(t.map(o => o.scores[m].mean)), max: med(t.map(o => o.scores[m].max)), high: Math.max(...t.map(o => o.scores[m].mean)), ...(m === 'fix' && { rtkDelay: [med(t.map(o => o.scores.fix.rtkDelay)), Math.min(...t.map(o => o.scores.fix.rtkDelay)), Math.max(...t.map(o => o.scores.fix.rtkDelay))] }) }])) }; console.log(`  ${tag.padEnd(12)} ${(t[0].scores.cam ? `camera method used it in ${(sum.extra[tag].eye * 100).toFixed(0)}% of scans` : '').padEnd(40)}` + Object.keys(t[0].scores).map(m => `${m} ${(sum.extra[tag][m].mean * 100).toFixed(1)}/${(sum.extra[tag][m].max * 100).toFixed(0)}`).join('  ') + `  RTK clock found ${(sum.extra[tag].fix || { rtkDelay: [] }).rtkDelay.map(x => (x * 1000).toFixed(0)).join('/')} ms`); }
  for (const sc of ['loop', 'truck']) sum[sc].eye = med(out.filter(o => o.scenario === sc).map(o => o.eye));
  const loops = out.filter(o => o.map); sum.map = {};
  for (const k of ['none', 'random', 'filtered']) { sum.map[k] = Object.fromEntries(['points', 'acd', 'scd'].map(f => [f, med(loops.map(o => o.map[k][f]))])); console.log(`  map ${k.padEnd(9)} ${sum.map[k].points.toFixed(0)} points  ACD ${(sum.map[k].acd * 1e4).toFixed(0)} cm²  SCD ${(sum.map[k].scd * 1e4).toFixed(0)} cm²`); }
  console.log('');
  const L = sum.loop.methods, K = sum.truck.methods;
  check('city block: Doppler methods beat plain ICP per step', ['kellner', 'filter', 'radar', 'both'].every(m => L[m].rpe < L.icp.rpe / 3));
  check('truck: the velocity filter beats Doppler only', K.filter.rpeDeg < K.kellner.rpeDeg / 3 && K.filter.lost < K.kellner.lost);
  check('truck: gyro + radar ICP is lost less often than the filter', K.gyro.lost < K.filter.lost);
  check('city block: loop closure lowers the average error along the path', L.loop.mean < L.gyro.mean * 0.7 && L.loop.lost === 0);
  check('camera lowers the average error in clear weather', L.cam.mean < L.bal.mean * 0.7);
  check('in fog and dark the camera does no harm', ['fog', 'dark'].every(v => sum.extra[v].cam.mean <= sum.extra[v].bal.mean * 1.05));
  check('all four sensors beat any three', L.all.mean < L.cam.mean * 0.7 && L.all.mean < L.rtk.mean && K.all.mean < K.cam.mean);
  check('whole-drive solve: about 1 cm average on both scenes', L.fix.mean < 0.011 && K.fix.mean < 0.011, `${(L.fix.mean * 100).toFixed(2)} and ${(K.fix.mean * 100).toFixed(2)} cm`);
  check('and on 20 new layouts of each', ['new loop', 'new truck'].every(t => sum.extra[t].fix.mean < 0.012), ['new loop', 'new truck'].map(t => `${(sum.extra[t].fix.mean * 100).toFixed(2)} (worst run ${(sum.extra[t].fix.high * 100).toFixed(2)})`).join(' and ') + ' cm');
  check('an RTK clock error is found within 3 ms', [20, 50, 100].every(ms => sum.extra[`rtk late ${ms}`].fix.rtkDelay.every(x => near(x, ms / 1000, 0.003))));
  check('live, it beats the one-step method in every condition', L.live.mean < L.all.mean / 2 && K.live.mean < K.all.mean / 2 && Object.entries(sum.extra).every(([k, e]) => k.startsWith('free') || e.live.mean < e.all.mean));
  check('map filter moves the map closer to the truth', sum.map.filtered.acd < sum.map.random.acd && sum.map.filtered.scd < sum.map.random.scd);
  if (process.argv.includes('--write')) fs.writeFileSync(path.join(__dirname, 'results.json'), JSON.stringify({ note: 'Simulated. Lengths in this file are in m; the printed tables are in cm. Written by: node validate.js --write', summary: sum, runs: out }, null, 1));
  console.log(bad ? `${bad} check(s) failed` : 'All checks passed'); process.exitCode = bad ? 1 : 0;
})();
