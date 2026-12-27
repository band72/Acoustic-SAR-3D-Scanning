/* Checks for radar.js and scan.js. Run: node validate_scan.js */
const P = require('./physics.js'), R = require('./radar.js'), { SCENES } = require('./scenes.js'), S = require('./scan.js');
let bad = 0;
const check = (name, ok, info = '') => { if (!ok) bad++; console.log(`${ok ? 'ok  ' : 'FAIL'} ${name} ${info}`); };
const dB = v => 10 * Math.log10(v), DEG = Math.PI / 180, near = (a, b, t) => Math.abs(a - b) <= t;

{ // Ulaby et al. 1998, read from the curves in Fig. 11a: smooth and rough soil at 95 GHz
  const at = (ks, deg) => dB(R.rough(0.13, ks, Math.cos(deg * DEG)));
  check('smooth soil at 70 and 80 degrees', near(at(1.6, 70), -21, 1.5) && near(at(1.6, 80), -28.7, 1.5), `${at(1.6, 70).toFixed(1)} and ${at(1.6, 80).toFixed(1)} dB, paper -21.0 and -28.7`);
  check('rough soil at 70 and 88 degrees', near(at(8.7, 70), -14, 1.5) && near(at(8.7, 88), -18.6, 1.5), `${at(8.7, 70).toFixed(1)} and ${at(8.7, 88).toFixed(1)} dB, paper -14.0 and -18.6`);
  check('concrete reflects 15 to 17% head-on', near(R.SURFACES.concrete.g0, 0.16, 0.012), R.SURFACES.concrete.g0.toFixed(3));
  // A large metal plate at distance h must return what a mirror does: cross-section pi h²
  let sum = 0; const h = 5, dr = 0.002; for (let r = dr / 2; r < 5; r += dr) { const D = Math.hypot(r, h); sum += R.sigma0('metal', h / D) * 2 * Math.PI * r * dr * (h / D) ** 4; }
  check('a metal plate acts as a mirror', near(dB(sum / (Math.PI * h * h)), 0, 0.5), `${dB(sum / (Math.PI * h * h)).toFixed(2)} dB from a perfect mirror`);
  check('a 10 cm corner reflector is 29 m²', near(R.cornerReflector(0.1), 29.1, 0.3), R.cornerReflector(0.1).toFixed(1));
  check('every material has radar data', Object.keys(P.MATERIALS).every(m => R.sigma0(m, 0.5) > 0));
}
{ // Slider frame
  const f = S.frame({ x: 3, y: 1.5, z: -2, yaw: 0.7 }), p = f.toScene(1, 4, 0.5), q = f.toSlider(p);
  check('slider frame reverses exactly', near(q[0], 1, 1e-9) && near(q[1], 4, 1e-9) && near(q[2], 0.5, 1e-9));
  const g = S.frame({ x: 0, y: 1, z: 0, yaw: 0 }).toScene(0, 1, 0);
  check('forward is the direction of yaw', near(g[0], 1, 1e-9) && near(g[2], 0, 1e-9));
}
const SPOTS = { forest: 0, park: 0.1, city: 0.02, office: 0.55 };
for (const id of Object.keys(SCENES)) {
  const s = SCENES[id](); s.resetMovers();
  for (let i = 0; i < 100; i++) s.stepMovers(0.1, null);
  const before = JSON.stringify([s.clock, s.movers.map(m => [m.x, m.z, m.s, m.v, m.yaw])]), objs = s.objs.length, pose = s.pathAt(SPOTS[id] * s.length), t0 = Date.now();
  const place = { x: pose.x, z: pose.z, yaw: pose.yaw, height: 1.2 }, c = S.capture(s, place, { passes: 2, seconds: 50 }), ms = Date.now() - t0;
  check(`${id}: scene unchanged`, before === JSON.stringify([s.clock, s.movers.map(m => [m.x, m.z, m.s, m.v, m.yaw])]) && objs === s.objs.length);
  check(`${id}: points are finite and in front`, c.points.length > 5000 && c.points.every(p => p.every(Number.isFinite) && p[1] > 0 && p[3] >= 0 && Math.hypot(p[0], p[1], p[2]) <= 30.001), `${c.points.length} points in ${ms} ms`);
  check(`${id}: reflectors placed in view`, c.targets.length >= 4, c.targets.length + ' reflectors');
  // Points lie on real surfaces: a separate ray at each point must hit there
  const f = S.frame({ x: place.x, z: place.z, yaw: place.yaw, y: s.standY(place.x, place.z) + 1.2 }), keep = s.movers; s.movers = [];
  const w = new P.World(s); let miss = 0, n = 0;
  for (let i = 0; i < c.points.length; i += 97) { const q = f.toScene(...c.points[i]), d = q.map((v, a) => v - f.o[a]), r = Math.hypot(...d), T = w.trace(f.o, d.map(v => v / r), 31); n++; if (![T.solid, T.glass].some(h => h && near(h.t, r, 0.02)) && !T.leaves.some(l => r >= l[0] - 1e-6 && r <= l[1] + 1e-6)) miss++; }
  s.movers = keep;
  check(`${id}: points lie on surfaces`, miss / n < 0.01, `${miss} of ${n} missed`);
  const mv = c.passes.flatMap(p => p.movers), fast = mv.map(m => Math.max(...m.pose.slice(1).map((q, i) => Math.hypot(q[0] - m.pose[i][0], q[1] - m.pose[i][1])).filter(v => v < 50).map(v => v / m.step_s)) /* cars restart at the end of their lane */);
  check(`${id}: moving objects stay within their speed`, fast.every((v, i) => v <= (mv[i].kind === 'car' ? 8.1 : 2.9)), `${mv.length} seen${mv.length ? ', fastest ' + Math.max(...fast).toFixed(1) + ' m/s' : ''}`);
  console.log(`     size ${(JSON.stringify(c).length / 1e6).toFixed(1)} MB, nearest ahead ${c.nearest.toFixed(1)} m`);
}
{
  const s = SCENES.office(); s.resetMovers(); const b = s.objs.find(o => o.k === 'box' && o.sy > 1.5 && Math.abs(o.x) < s.half && Math.abs(o.z) < s.half); let msg = '';
  try { S.capture(s, { x: b.x, z: b.z, yaw: 0, height: 1 }); } catch (e) { msg = e.message; }
  check('refuses a slider inside an object', /inside/.test(msg), msg);
  msg = ''; try { S.capture(s, { x: 999, z: 0, yaw: 0, height: 1 }); } catch (e) { msg = e.message; }
  check('refuses a slider outside the scene', /inside the scene/.test(msg), msg);
}
console.log(bad ? `${bad} check(s) FAILED` : 'All checks passed');
process.exit(bad ? 1 : 0);
