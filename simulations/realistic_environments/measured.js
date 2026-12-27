/* Real test results: reads a check-point CSV and computes the same error figures as the simulator. */
(function (root) {
  'use strict';
  const HEADER = 'scene,date,sensor,point_id,ref_x_m,ref_y_m,ref_z_m,meas_x_m,meas_y_m,meas_z_m,ref_range_m,meas_range_m,notes';
  const SCENES = ['forest', 'park', 'city', 'office'], SENSORS = ['lidar', 'radar', 'acoustic', 'camera'];
  const POS = ['ref_x_m', 'ref_y_m', 'ref_z_m', 'meas_x_m', 'meas_y_m', 'meas_z_m'], RANGE = ['ref_range_m', 'meas_range_m'];

  /* Returns { rows, errors }. A row needs all six coordinates, or both ranges, or all eight. */
  function parse(text) {
    const lines = text.replace(/^\uFEFF/, '').split(/\r?\n/), rows = [], errors = []; let head = null;
    lines.forEach((line, i) => {
      if (!line.trim() || line[0] === '#' || /^,+$/.test(line.trim())) return;
      const c = line.split(',').map(v => v.trim().replace(/^"|"$/g, ''));
      if (!head) { head = c.map(v => v.toLowerCase()); const miss = ['scene', 'sensor', ...POS, ...RANGE].filter(k => !head.includes(k)); if (miss.length) throw new Error('missing columns: ' + miss.join(', ')); return; }
      const get = k => c[head.indexOf(k)] || '', bad = m => errors.push(`line ${i + 1}: ${m}`);
      const scene = get('scene').toLowerCase().replace('office_warehouse', 'office'), sensor = get('sensor').toLowerCase();
      if (!SCENES.includes(scene)) return bad(`unknown scene "${scene}"`);
      if (!SENSORS.includes(sensor)) return bad(`unknown sensor "${sensor}"`);
      const read = keys => { const v = keys.map(get), n = v.filter(x => x !== '').length; return n === 0 ? null : n < keys.length || v.some(x => !isFinite(x)) ? undefined : v.map(Number); };
      const p = read(POS), r = read(RANGE);
      if (p === undefined) return bad('incomplete or invalid coordinates');
      if (r === undefined) return bad('incomplete or invalid ranges');
      if (!p && !r) return bad('no measurement');
      rows.push({ scene, sensor, date: get('date'), e: p ? Math.hypot(p[3] - p[0], p[4] - p[1], p[5] - p[2]) : NaN, R: r ? r[0] : NaN, dr: r ? r[1] - r[0] : NaN });
    });
    if (!head) throw new Error('the file is empty');
    return { rows, errors };
  }

  const rms = a => a.length ? Math.sqrt(a.reduce((s, v) => s + v * v, 0) / a.length) : NaN;
  /* Same definitions as Simulator.summary(): 3D position error, 95% rounded up to 1 cm, "near" is up to 10 m. */
  function summarize(rows, scene) {
    const out = {};
    for (const k of SENSORS) {
      const a = rows.filter(r => r.scene === scene && r.sensor === k), e = a.map(r => r.e).filter(isFinite).sort((x, y) => x - y);
      if (a.length) out[k] = { points: a.length, rangeRmse: rms(a.map(r => r.dr).filter(isFinite)), rmse: rms(e), near: rms(a.filter(r => r.R <= 10 && isFinite(r.e)).map(r => r.e)), p95: e.length ? Math.ceil(e[Math.ceil(0.95 * e.length) - 1] * 100 - 1e-6) / 100 : NaN };
    }
    return out;
  }
  const api = { HEADER, parse, summarize };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.SimMeasured = api;
})(typeof window !== 'undefined' ? window : globalThis);
