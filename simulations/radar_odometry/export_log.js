/* Writes a simulated drive as a log file for the Linux program in rig_fusion/.
 * Run: node export_log.js loop|truck SEED OUT_FOLDER [settings as JSON]
 * Files: drive.jsonl     what the four sensors reported (the program's input)
 *        truth.csv       where the car really was
 *        reference.json  what radar_odometry.js makes of the same rounded readings */
'use strict';
const fs = require('fs'), path = require('path'), R = require('./radar_odometry.js');
const [scenario, seedText, out, extra] = process.argv.slice(2), seed = Number(seedText);
if (!R.SCENARIOS[scenario] || !Number.isInteger(seed) || !out) { console.error('Usage: node export_log.js loop|truck SEED OUT_FOLDER [settings as JSON]'); process.exit(2); }

const round = (x, n) => Number(x.toFixed(n)), deg = 180 / Math.PI;
const cfg = { ...R.DEFAULTS, seed, ...JSON.parse(extra || '{}') }, w = R.makeWorld(scenario, cfg), fix = new R.Odometry('fix', cfg, w.truth[0]);
const start = w.truth[0], lines = [JSON.stringify({ type: 'header', format: 'rig-log', version: 1, dt: cfg.dt, start: start.map(x => round(x, 6)), simulated: true })];
for (let i = 0; i < w.frames; i++) {
  const s = w.scan(i), f = { type: 'frame', seq: i, t: round(i * cfg.dt, 6), gyro: round(s.gyro, 7), rtk: s.rtk && s.rtk.map(x => round(x, 5)), radar: s.points.map(p => [round(p.r, 3), round(p.az, 5), round(p.vd, 3)]), camera: s.camera.map(m => [m.id, round(m.az, 6)]) };
  lines.push(JSON.stringify(f));
  fix.step({ gyro: f.gyro, rtk: f.rtk, points: f.radar.map(([r, az, vd]) => ({ r, az, vd, x: cfg.lever + r * Math.cos(az), y: r * Math.sin(az) })), camera: f.camera.map(([id, az]) => ({ id, az })) });
}
fix.settle();
const csv = ['t_s,x_cm,y_cm,heading_deg', ...w.truth.map((p, i) => [round(i * cfg.dt, 6), round(p[0] * 100, 4), round(p[1] * 100, 4), round(p[2] * deg, 6)].join(','))];
fs.mkdirSync(out, { recursive: true });
fs.writeFileSync(path.join(out, 'drive.jsonl'), lines.join('\n') + '\n');
fs.writeFileSync(path.join(out, 'truth.csv'), csv.join('\n') + '\n');
fs.writeFileSync(path.join(out, 'reference.json'), JSON.stringify({ path: fix.path, live: fix.live, bias: fix.bias, camera_delay: fix.delay, rtk_delay: fix.rtkDelay }) + '\n');
console.log(`${w.frames} frames, average error ${(R.score(fix.path, w.truth).mean * 100).toFixed(2)} cm finished, ${(R.score(fix.live, w.truth).mean * 100).toFixed(2)} cm live`);
