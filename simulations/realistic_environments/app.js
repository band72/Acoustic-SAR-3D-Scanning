/* Page controller: builds the panel, runs the simulator and draws the measured points. */
(function () {
  'use strict';
  const T = window.THREE, P = window.SimPhysics, id = document.body.dataset.scene, q = new URLSearchParams(location.search);
  const load = document.getElementById('load'), $ = s => document.querySelector(s);
  if (!T || !T.OrbitControls) { load.textContent = 'The 3D library could not be downloaded. Connect to the internet and reload.'; return; }
  const COL = { lidar: [0.95, 0.95, 0.92], radar: [1.0, 0.55, 0.12], acoustic: [0.2, 0.85, 0.95], camera: [0.55, 0.9, 0.35] }, MAX = 400000;
  const pages = [['forest', 'Forest'], ['park', 'Park'], ['city', 'City'], ['office', 'Office and warehouse']];
  const file = { forest: 'forest.html', park: 'park.html', city: 'city.html', office: 'office_warehouse.html' };

  setTimeout(() => { try { start(); } catch (e) { load.textContent = 'This page could not start 3D graphics: ' + e.message; throw e; } }, 30);

  function start() {
    const S = window.SimScenes.SCENES[id](), sim = new P.Simulator(S, Number(q.get('seed')) || 1), indoor = S.indoor;
    const view = new window.SimView(S, $('#view')), cam = view.camera, orbit = new T.OrbitControls(cam, view.renderer.domElement);
    const st = { run: true, rate: 1, mode: q.get('cam') || 'follow', show: q.get('show') || 'both', color: 'sensor', time: 'day', moved: 0 };
    orbit.enableDamping = true; orbit.maxPolarAngle = 1.53; orbit.minDistance = 1.2; orbit.maxDistance = 160;

    const slider = (k, label, min, max, step, val, fmt) => `<label class="sl"><span>${label}</span><output id="o_${k}"></output><input type="range" id="${k}" min="${min}" max="${max}" step="${step}" value="${val}"></label>`;
    const times = indoor ? [['day', 'Lights on'], ['dusk', 'Dimmed'], ['night', 'Power out']] : [['day', 'Day'], ['dusk', 'Dusk'], ['night', 'Night']];
    const group = (g, list, on) => `<div class="row" role="group">${list.map(([v, t]) => `<button data-g="${g}" data-v="${v}" aria-pressed="${v === on}">${t}</button>`).join('')}</div>`;
    $('#side').innerHTML = `<button id="fold" aria-expanded="true">Hide</button><h1>${S.title}</h1>
<nav>${pages.map(([k, t]) => `<a href="${file[k]}"${k === id ? ' aria-current="page"' : ''}>${t}</a>`).join('')}</nav><p>${S.blurb}</p>
<div class="row"><button id="run">Pause</button><button id="reset">Restart</button></div>${slider('rate', 'Simulation speed', 1, 8, 1, 1)}
<h2>View</h2>${group('mode', [['follow', 'Follow'], ['rover', 'On board'], ['orbit', 'Free'], ['top', 'Overhead']], st.mode)}${group('show', [['scene', 'Scene'], ['both', 'Scene + points'], ['points', 'Points only']], st.show)}
<label>Color points by <select id="color"><option value="sensor">sensor</option><option value="error">position error</option><option value="height">height</option></select></label><p id="key" style="margin-top:4px"></p>
<h2>Sensors</h2>${Object.entries(P.SENSORS).map(([k, s]) => `<label class="ck"><input type="checkbox" data-s="${k}" checked><i style="background:rgb(${COL[k].map(v => v * 255 | 0)})"></i>${s.name}</label>`).join('')}
<h2>Positioning</h2>${indoor ? '' : group('gps', [['vslam', 'RTK + visual SLAM'], ['rtk', 'RTK, never lost']].concat(id === 'park' ? [] : [['site', 'Weak RTK, no SLAM']]), 'vslam')}${slider('cp', 'Control point spacing', 0, 50, 5, 25)}<label class="ck"><input type="checkbox" id="lc" checked>Close loops on revisited places</label><p id="gpsnote"></p>
<h2>Conditions</h2>${group('time', times, 'day')}${slider('vis', indoor ? 'Smoke visibility' : 'Fog visibility', 1, 3.3, 0.05, 3.3)}${indoor ? '' : slider('rain', 'Rain', 0, 50, 1, 0)}${slider('temp', 'Air temperature', -10, 40, 1, sim.env.tempC)}${slider('rh', 'Humidity', 10, 100, 5, sim.env.rh)}
<h2>Camera</h2><label class="ck"><input type="checkbox" id="mv" checked>Combine views while driving</label>
<h2>Radar</h2>${slider('ap', 'Synthetic aperture', 0.2, 4, 0.1, 1)}${slider('mo', 'Uncorrected motion', 0, 1, 0.05, 0.2)}<p id="focus"></p>
<h2>Real test results</h2><div class="row"><button id="realload">Load check points (CSV)</button><button id="realtpl">Blank CSV</button></div><input type="file" id="realfile" accept=".csv,text/csv" hidden><p id="realnote" role="status">None loaded. The numbers in brackets will show real minus simulated, in cm.</p>
<h2>Export</h2><div class="row"><button id="csv">CSV with true positions</button><button id="ply">PLY point cloud</button></div>
<p id="note">All readings are simulated, except the rows marked Real. The model values are assumptions listed in README.md.</p>`;

    // Points: a ring buffer, so memory stays fixed on long runs
    const pos = new Float32Array(MAX * 3), col = new Float32Array(MAX * 3), geo = new T.BufferGeometry(), store = new Array(MAX); let head = 0, count = 0;
    geo.setAttribute('position', new T.BufferAttribute(pos, 3).setUsage(T.DynamicDrawUsage)); geo.setAttribute('color', new T.BufferAttribute(col, 3).setUsage(T.DynamicDrawUsage)); geo.setDrawRange(0, 0);
    const pm = new T.PointsMaterial({ size: 0.045, vertexColors: true, sizeAttenuation: true, toneMapped: false, fog: false }), cloud = new T.Points(geo, pm); cloud.frustumCulled = false; view.scene.add(cloud);
    const paint = (i, p) => { let c = COL[p.s]; if (st.color === 'error') { const t = Math.min(1, p.e / 0.5); c = t < 0.5 ? [0.15 + 1.6 * t, 0.75, 0.3 - 0.4 * t] : [0.95, 0.75 - 1.2 * (t - 0.5), 0.1]; } else if (st.color === 'height') { const t = Math.max(0, Math.min(1, (p.y + 1) / (indoor ? 9 : 16))); c = [0.25 + 0.75 * t, 0.35 + 0.55 * Math.sin(Math.PI * t), 0.9 - 0.7 * t]; } col.set(c, i * 3); };
    const push = list => {
      if (!list.length) return; const from = head;
      for (const p of list) { store[head] = p; pos[head * 3] = p.x; pos[head * 3 + 1] = p.y; pos[head * 3 + 2] = p.z; paint(head, p); head = (head + 1) % MAX; if (count < MAX) count++; }
      geo.setDrawRange(0, count); for (const a of [geo.attributes.position, geo.attributes.color]) { if (head > from && a.updateRange.count === -1) { a.updateRange.offset = from * 3; a.updateRange.count = (head - from) * 3; } else a.updateRange.offset = 0, a.updateRange.count = -1; a.needsUpdate = true; }
    };
    const recolor = () => { for (let i = 0; i < count; i++) paint(i, store[i]); const a = geo.attributes.color; a.updateRange.offset = 0; a.updateRange.count = -1; a.needsUpdate = true; $('#key').textContent = { sensor: '', error: 'Green is under 10 cm, yellow about 25 cm, red 50 cm or more.', height: 'Blue is low, orange is high.' }[st.color]; };

    const fmt = { cp: v => +v ? v + ' m' : 'none', rate: v => v + '×', vis: v => { const m = Math.pow(10, v); return m > 1900 ? 'clear' : m.toFixed(0) + ' m'; }, rain: v => +v ? v + ' mm/h' : 'none', temp: v => v + ' °C', rh: v => v + ' %', ap: v => (+v).toFixed(1) + ' m', mo: v => (+v).toFixed(2) + ' mm' };
    const readControls = () => {
      for (const k in fmt) if ($('#' + k)) $('#o_' + k).textContent = fmt[k]($('#' + k).value);
      const e = sim.env, vis = Math.pow(10, $('#vis').value); st.rate = +$('#rate').value; e.visM = vis > 1900 ? 20000 : vis; e.rain = $('#rain') ? +$('#rain').value : 0; e.tempC = +$('#temp').value; e.rh = +$('#rh').value;
      e.light = { day: 1, dusk: 0.35, night: indoor ? 0.02 : id === 'forest' ? 0.02 : 0.12 }[st.time]; sim.cfg.apertureM = +$('#ap').value; sim.cfg.motionMm = +$('#mo').value;
      const F = sim.focusLoss(); $('#focus').textContent = F > 0.1 ? `Focused. At 20 m the image cell is ${(P.LAMBDA * 20 / (2 * sim.cfg.apertureM) * 100).toFixed(1)} cm wide.` : 'Not focused: motion errors blur the image, so only the coarse antenna beam is left.';
    };
    let envKey = ''; const applyEnv = () => { readControls(); const k = [st.time, sim.env.visM.toFixed(0), sim.env.rain > 0].join(); if (k !== envKey) { envKey = k; view.setConditions(sim.env, st.time); } };
    const applyShow = () => { view.world.visible = st.show !== 'points'; view.sky.visible = !indoor && st.show !== 'points'; cloud.visible = st.show !== 'scene'; pm.size = st.show === 'points' ? 0.06 : 0.045; if (!indoor) view.scene.background = st.show === 'points' ? new T.Color(0x14171a) : null; };
    const surveyOn = () => { const on = sim.cfg.positioning === 'vslam' || indoor; $('#cp').disabled = $('#lc').disabled = !on; };
    $('#cp').onchange = $('#lc').onchange = () => { sim.cfg.control = +$('#cp').value; sim.cfg.loops = $('#lc').checked; $('#reset').click(); };
    // Re-solve the track every few seconds and move the drawn points with it
    let solved = 0, solveGap = 4000; const out = [0, 0, 0, 0];
    const refine = () => { if (!sim.track || !sim.log || !sim.adjust()) return; for (let i = 0; i < count; i++) { const p = store[i]; if (p.i < 0) continue; sim.pointAt(p.i, out); p.x = pos[i * 3] = out[0]; p.y = pos[i * 3 + 1] = out[1]; p.z = pos[i * 3 + 2] = out[2]; p.e = out[3]; if (st.color !== 'sensor') paint(i, p); } for (const a of [geo.attributes.position, geo.attributes.color]) { a.updateRange.offset = 0; a.updateRange.count = -1; a.needsUpdate = true; } };
    const gpsNote = () => { surveyOn(); const add = sim.track ? ` Control points sighted: ${sim.track.seen}. ${!sim.cfg.loops ? '' : sim.loopCount ? `Loop closed, ${sim.loopCount} matches.` : `Loop closes after ${Math.max(0, S.length - sim.s).toFixed(0)} m.`}` : ''; if (indoor) { $('#gpsnote').textContent = (sim.track ? 'No satellites. SLAM drift is corrected afterwards.' : S.gnss.label + '.') + add; return; } if (sim.cfg.positioning !== 'vslam') { $('#gpsnote').textContent = sim.gnss.label + '.'; return; }
      const pct = sim.time ? Math.round(100 * sim.fixTime / sim.time) : 100; $('#gpsnote').textContent = `${sim.fixed ? 'RTK fixed.' : `No RTK fix for ${sim.gap.toFixed(0)} m. ${sim.canSee ? 'Visual SLAM and weak RTK are holding position.' : 'Too dark or foggy for the camera, so wheels and weak RTK only.'}`} Sky visible: ${Math.round(100 * sim.skyAt(sim.s))}%. Fixed for ${pct}% of the run, longest gap ${sim.maxGap.toFixed(0)} m.${add}`; };
    const applyMode = () => { orbit.enabled = st.mode === 'orbit' || st.mode === 'top'; const p = sim.pose, H = S.half; if (view.outsideView) view.outsideView.visible = !orbit.enabled; if (st.mode === 'top') { cam.position.set(0, H * (indoor ? 1.45 : 1.6), H * (indoor ? 0.75 : 0.85)); orbit.target.set(0, 0, 0); } else if (st.mode === 'orbit') { cam.position.set(p.x - Math.cos(p.yaw) * 6, p.y + (indoor ? 2.3 : 4), p.z - Math.sin(p.yaw) * 6); orbit.target.set(p.x, p.y + 1, p.z); } orbit.update(); first = true; };
    let first = true;

    document.querySelectorAll('[data-g]').forEach(b => b.onclick = () => { st[b.dataset.g] = b.dataset.v; document.querySelectorAll(`[data-g=${b.dataset.g}]`).forEach(o => o.setAttribute('aria-pressed', o === b)); if (b.dataset.g === 'gps') { sim.cfg.positioning = st.gps; gpsNote(); $('#reset').click(); } else if (b.dataset.g === 'time') applyEnv(); else if (b.dataset.g === 'show') applyShow(); else applyMode(); });
    document.querySelectorAll('[data-s]').forEach(c => c.onchange = () => { sim.cfg.on[c.dataset.s] = c.checked; });
    document.querySelectorAll('#side input[type=range]').forEach(i => i.oninput = applyEnv);
    $('#mv').onchange = e => { sim.cfg.multiview = e.target.checked; $('#reset').click(); };
    $('#color').onchange = e => { st.color = e.target.value; recolor(); };
    $('#run').onclick = () => { st.run = !st.run; $('#run').textContent = st.run ? 'Pause' : 'Resume'; };
    $('#reset').onclick = () => { sim.reset(); view.setControl(sim.control); head = count = 0; solved = 0; st.moved = 0; geo.setDrawRange(0, 0); applyMode(); table(); };
    $('#fold').onclick = () => { const c = $('#side').classList.toggle('closed'); $('#fold').textContent = c ? 'Controls' : 'Hide'; $('#fold').setAttribute('aria-expanded', !c); };
    const save = (name, text) => { const a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([text])); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); };
    $('#csv').onclick = () => { refine(); const e = sim.env, L = [`# SIMULATED DATA scene=${id} seed=${sim.seed} temp_c=${e.tempC} rh_pct=${e.rh} visibility_m=${e.visM.toFixed(0)} rain_mm_h=${e.rain} light=${e.light} camera=${sim.cfg.multiview ? 'multiview' : 'stereo'} positioning=${indoor ? 'slam' : sim.cfg.positioning} control_m=${sim.track ? sim.cfg.control : 0} loops=${!!sim.track && sim.cfg.loops} aperture_m=${sim.cfg.apertureM} motion_mm=${sim.cfg.motionMm}`, 'time_s,sensor,x_m,y_up_m,z_m,true_x_m,true_y_m,true_z_m,range_m,range_error_m,position_error_m,snr_db,material']; for (let i = 0; i < count; i++) { const p = store[i]; L.push([p.t.toFixed(1), p.s, p.x.toFixed(3), p.y.toFixed(3), p.z.toFixed(3), p.tx.toFixed(3), p.ty.toFixed(3), p.tz.toFixed(3), p.R.toFixed(3), p.dr.toFixed(4), p.e.toFixed(4), p.snr.toFixed(1), p.mat].join()); } save(`simulated_${id}_seed${sim.seed}.csv`, L.join('\n') + '\n'); };
    $('#ply').onclick = () => { refine(); const L = ['ply', 'format ascii 1.0', 'comment SIMULATED DATA, z up', `element vertex ${count}`, 'property float x', 'property float y', 'property float z', 'property uchar red', 'property uchar green', 'property uchar blue', 'end_header']; for (let i = 0; i < count; i++) { const p = store[i]; L.push(`${p.x.toFixed(3)} ${(-p.z).toFixed(3)} ${p.y.toFixed(3)} ${[0, 1, 2].map(k => Math.round(255 * Math.min(1, col[i * 3 + k]))).join(' ')}`); } save(`simulated_${id}_seed${sim.seed}.ply`, L.join('\n') + '\n'); };

    const cm = v => isFinite(v) ? (v * 100).toFixed(1) + ' cm' : '–';
    // Real results: measured_checkpoints.csv when served from a website, or a file the user picks
    let real = {};
    const showReal = (text, name) => {
      const msg = $('#realnote');
      try { const m = window.SimMeasured.parse(text); real = window.SimMeasured.summarize(m.rows, id); const n = Object.values(real).reduce((s, v) => s + v.points, 0);
        msg.textContent = (n ? `${n} real check points for this scene, from ${name}.` : `No real check points for this scene in ${name} yet.`) + (m.errors.length ? ` Skipped ${m.errors.length} row${m.errors.length > 1 ? 's' : ''}: ${m.errors.slice(0, 3).join('; ')}${m.errors.length > 3 ? '; …' : ''}.` : ''); table();
      } catch (e) { msg.textContent = `Could not read ${name}: ${e.message}. The table is unchanged.`; }
    };
    let picked = false;
    $('#realfile').onchange = e => { const f = e.target.files[0]; if (!f) return; picked = true; f.text().then(t => showReal(t, f.name)); e.target.value = ''; };
    $('#realload').onclick = () => $('#realfile').click();
    $('#realtpl').onclick = () => save('measured_checkpoints.csv', window.SimMeasured.HEADER + '\n');
    if (location.protocol.startsWith('http')) fetch('measured_checkpoints.csv').then(r => r.ok ? r.text() : null).then(t => { if (t && !picked) showReal(t, 'measured_checkpoints.csv'); }).catch(() => {});

    const p95 = v => v > 0 ? (v * 100).toFixed(0) + ' cm' : '–';
    const versus = (v, s, show) => { if (!isFinite(v)) return '–'; const d = (v - s) * 100; return show(v) + (isFinite(d) ? ` <small>(${d < 0 ? '−' : '+'}${Math.abs(d).toFixed(show === p95 ? 0 : 1)})</small>` : ''); };
    const realRow = (m, v) => m ? `<tr class="real"><td>Real</td><td>${m.points.toLocaleString('en')}</td><td>–</td><td>${versus(m.rangeRmse, v.rangeRmse, cm)}</td><td>${versus(m.rmse, v.rmse, cm)}</td><td>${versus(m.p95, v.p95, p95)}</td><td>${versus(m.near, v.near, cm)}</td><td>–</td></tr>` : '<tr class="real none"><td>Real</td><td colspan="7">not measured yet</td></tr>';
    function table() { const r = sim.summary(); $('#data').innerHTML = `<table><caption>Simulated error after ${sim.time.toFixed(0)} s and ${sim.s.toFixed(0)} m, with real test results below each sensor</caption><thead><tr><th>Sensor</th><th>Points</th><th>Returns</th><th>Range error</th><th>Position error</th><th>95% within</th><th>Error up to 10 m</th><th>Ghosts</th></tr></thead><tbody>${Object.entries(r).map(([k, v]) => `<tr><td>${P.SENSORS[k].name}, simulated</td><td>${v.points.toLocaleString('en')}</td><td>${v.shots ? (v.detect * 100).toFixed(0) + '%' : '–'}</td><td>${cm(v.rangeRmse)}</td><td>${cm(v.rmse)}</td><td>${p95(v.p95)}</td><td>${cm(v.near)}</td><td>${v.ghost.toLocaleString('en')}</td></tr>${realRow(real[k], v)}`).join('')}</tbody></table>`; }

    const resize = () => { if (innerWidth && innerHeight) view.resize(innerWidth, innerHeight); }; addEventListener('resize', resize); resize();
    const step = dt => { const s0 = sim.s; sim.stepPose(dt); S.stepMovers(dt, sim.pose); st.moved += sim.s - s0; push(sim.scan(dt)); };
    const look = new T.Vector3(), want = new T.Vector3(), aim = new T.Vector3(); let yawS = sim.pose.yaw;
    function moveCamera(dt) {
      const p = sim.pose; let d = p.yaw - yawS; d = Math.atan2(Math.sin(d), Math.cos(d)); yawS += first ? d : d * Math.min(1, dt * 2);
      if (st.mode === 'follow') { const back = indoor ? 2.6 : 5, up = indoor ? 1.9 : 2.6; want.set(p.x - Math.cos(yawS) * back, p.y + up, p.z - Math.sin(yawS) * back); aim.set(p.x + Math.cos(yawS) * 3, p.y + 1.1, p.z + Math.sin(yawS) * 3); }
      else if (st.mode === 'rover') { want.set(p.x + Math.cos(yawS) * 0.3, p.y + 1.3, p.z + Math.sin(yawS) * 0.3); aim.set(p.x + Math.cos(yawS) * 6, p.y + 1.2, p.z + Math.sin(yawS) * 6); }
      else { orbit.update(); return; }
      const a = first || st.mode === 'rover' ? 1 : Math.min(1, dt * 4 * st.rate); cam.position.lerp(want, a); look.lerp(aim, a); cam.lookAt(look); first = false;
    }
    applyEnv(); applyShow(); applyMode(); recolor(); gpsNote(); view.setControl(sim.control);
    for (let i = 0, n = (Number(q.get('skip')) || 0) * 10; i < n; i++) step(0.1); // ?skip=60 starts one minute in
    refine(); first = true; table(); load.remove();
    let last = performance.now(), acc = 0, frame = 0, tick = 0;
    window.simDebug = { sim, view, st, orbit, step, refine, get count() { return count; } };
    const loop = now => {
      const dt = Math.min(0.05, (now - last) / 1000); last = now;
      if (st.run) { acc += dt * st.rate; while (acc >= 1 / 30) { acc -= 1 / 30; const s0 = sim.s; sim.stepPose(1 / 30); S.stepMovers(1 / 30, sim.pose); st.moved += sim.s - s0; if (++tick % 3 === 0) push(sim.scan(0.1)); } }
      view.update(sim.time, sim.pose, st.moved); moveCamera(dt); view.draw(frame);
      for (const a of [geo.attributes.position, geo.attributes.color]) { a.updateRange.offset = 0; a.updateRange.count = -1; }
      if (st.run && now - solved > solveGap) { const t = performance.now(); refine(); solveGap = Math.max(4000, 80 * (performance.now() - t)); solved = now; }
      if (frame++ % 30 === 0) { table(); gpsNote(); } requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }
})();
