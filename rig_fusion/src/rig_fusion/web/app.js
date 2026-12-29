/* The page asks the server for news a few times a second and draws it. Lengths arrive in metres and are shown in centimetres. */
'use strict';
const $ = id => document.getElementById(id), app = $('app'), canvas = $('canvas'), ctx = canvas.getContext('2d');
const wide = matchMedia('(min-width: 700px) and (min-height: 501px)'); // map and readings are always in view
const el = (tag, text, props = {}) => Object.assign(document.createElement(tag), text === undefined ? {} : { textContent: text }, props);
const cm = m => (m * 100).toLocaleString(undefined, { maximumFractionDigits: 0 }) + ' cm';

// ---------- talking to the server ----------
class Problem extends Error { constructor(status, text) { super(text); this.status = status; } }
async function ask(path, options = {}) {
  let r;
  try { r = await fetch('api/' + path, options); } catch { throw new Problem(0, 'The Linux computer does not answer. Trying again…'); }
  const got = await r.json().catch(() => ({}));
  if (r.status === 401) { login(); throw new Problem(401, 'This device needs the access code'); }
  if (!r.ok) throw new Problem(r.status, got.error || 'The request failed');
  return got;
}
const send = (path, body = {}) => ask(path, { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Rig-Fusion': '1' }, body: JSON.stringify(body) });
const notice = text => { $('notice').textContent = text || ''; $('notice').hidden = !text; };
const guard = work => async e => { e?.preventDefault?.(); notice(''); try { await work(e); } catch (x) { if (x.status !== 401) notice(x.message); } };

// ---------- access code ----------
function login() { app.hidden = true; $('login').hidden = false; }
$('login').addEventListener('submit', async e => {
  e.preventDefault(); $('login-error').textContent = '';
  try { await send('login', { code: $('code').value }); $('login').hidden = true; $('code').value = ''; start(); } catch (x) { $('login-error').textContent = x.message; }
});

// ---------- tabs ----------
const tabs = [...document.querySelectorAll('[data-tab][role=tab]')];
function show(tab) {
  if (wide.matches && tab === 'map') tab = 'drives';
  app.dataset.tab = tab;
  for (const b of tabs) { const on = b.dataset.tab === tab; b.setAttribute('aria-selected', on); b.tabIndex = on ? 0 : -1; }
  draw();
}
$('tabs').addEventListener('click', e => { const t = e.target.closest('[data-tab]'); if (t) { show(t.dataset.tab); scrollTo(0, 0); } });
$('tabs').addEventListener('keydown', e => {
  const move = { ArrowRight: 1, ArrowLeft: -1 }[e.key]; if (!move) return;
  const seen = tabs.filter(b => b.offsetParent), next = seen[(seen.indexOf(document.activeElement) + move + seen.length) % seen.length]; show(next.dataset.tab); next.focus();
});
wide.addEventListener('change', () => show(app.dataset.tab));

// ---------- drives, checks and settings ----------
let settings = [];
async function refresh() {
  const s = await ask('status'); settings = s.settings; $('which').hidden = !s.live; $('recorder').hidden = !s.sensors;
  $('list').replaceChildren(...s.drives.map(d => {
    const li = el('li'), text = el('div'), go = el('button', 'Run');
    text.append(el('b', d.name === 'demo' ? 'Demo: a truck crosses' : d.name), el('small', d.name === 'demo' ? 'Simulated, 13 seconds' : `${(d.size / 1e6).toFixed(1)} MB${d.surveyed ? ', with surveyed path' : ''}`));
    go.setAttribute('aria-label', `Run ${d.name}`); go.onclick = guard(async () => { await send('run', { drive: d.name, speed: Number($('speed').value) }); choose('replay'); show('map'); });
    li.append(text, go); return li;
  }));
  const was = $('check-drive').value; $('check-drive').replaceChildren(...s.drives.map(d => el('option', d.name === 'demo' ? 'Demo' : d.name, { value: d.name }))); if (s.drives.some(d => d.name === was)) $('check-drive').value = was;
  if (!s.live && which === 'live') choose('replay');
  return s;
}
$('stop').onclick = guard(() => send('stop'));

// ---------- recording with the sensors ----------
const room = m => `The disk has room for ${m < 120 ? m + ' minutes' : Math.floor(m / 60) + ' hours'}`;
const SENSOR = { clock: 'Timing board', rtk: 'RTK', imu: 'IMU', radar: 'Radar', camera: 'Camera' };
let recording = false, sensorTurn = 0;
async function sensors(turn = ++sensorTurn) {
  let wait = 3000;
  try {
    const r = await ask('sensors'); if (turn !== sensorTurn) return;
    const ended = recording && !r.running; recording = r.running; wait = r.busy ? 1000 : 3000;
    $('record').textContent = recording ? 'Stop recording' : r.busy ? 'Solving the path…' : 'Start recording'; $('record').disabled = r.busy && !recording;
    $('record-note').textContent = r.message || (recording ? `${r.sensors.length ? r.frames ? r.frames + ' frames' : 'Waiting for a fixed RTK position' : 'Starting the sensors…'}${r.minutes_left === null ? '' : '. ' + room(r.minutes_left)}` : '');
    $('record-note').className = r.message ? 'bad' : '';
    pairs($('sensors'), recording ? r.sensors.map(s => [SENSOR[s.name] || s.name, (s.good ? '✓ ' : '✗ ') + s.text, s.good ? 'good' : 'bad']) : []);
    if (ended) { await refresh(); sensorTurn === turn && setTimeout(() => refresh().catch(() => {}), 4000); }
  } catch (x) { if (x.status === 401) return; }
  setTimeout(() => { if (turn === sensorTurn) sensors(turn); }, document.hidden ? 5000 : wait);
}
$('record').onclick = guard(async () => { $('record').disabled = true; try { await send(recording ? 'record/stop' : 'record'); if (!recording) choose('live'); } finally { sensors(); } });
$('file').onchange = guard(async () => {
  const files = [...$('file').files]; $('sent').hidden = false;
  try {
    for (const f of files) await new Promise((done, fail) => { // fetch cannot report how much has been sent
      const x = new XMLHttpRequest(); x.open('PUT', 'api/drives/' + encodeURIComponent(f.name)); x.setRequestHeader('X-Rig-Fusion', '1');
      x.upload.onprogress = e => { if (e.lengthComputable) $('sent').value = e.loaded / e.total; };
      x.onload = () => { let why = ''; try { why = JSON.parse(x.responseText).error; } catch { /* no reason given */ } if (x.status === 201) done(); else fail(new Problem(x.status, `${f.name}: ${why || 'the upload failed'}`)); };
      x.onerror = () => fail(new Problem(0, `${f.name}: the upload was interrupted`)); x.send(f);
    });
  } finally { $('sent').hidden = true; $('file').value = ''; await refresh(); }
});
const pairs = (into, rows) => into.replaceChildren(...rows.map(([name, value, kind]) => { const d = el('div'); d.append(el('dt', name), el('dd', value, { className: kind || '' })); return d; }));
$('check-go').onclick = guard(async () => {
  $('check-go').disabled = true; $('check-result').replaceChildren(el('p', 'Checking…'));
  try {
    const r = await ask('check?drive=' + encodeURIComponent($('check-drive').value)), dl = el('dl');
    pairs(dl, [['Frames', r.frames], ['Length', r.seconds + ' s'], ['Missing frames', r.missing_frames], ['Unreadable lines', r.unreadable_lines], ['Longest time without RTK', r.longest_without_rtk_s + ' s'], ['Radar points per scan', r.radar_points_per_scan], ['Camera features per scan', r.camera_features_per_scan], ['Starting position', r.start_known ? 'Given' : 'From RTK']]);
    const list = el('ul', undefined, { className: 'bad' }); list.append(...r.problems.map(p => el('li', p)));
    $('check-result').replaceChildren(r.problems.length ? list : el('p', 'No problems found', { className: 'good' }), dl);
  } catch (x) { $('check-result').replaceChildren(); throw x; } finally { $('check-go').disabled = false; }
});
function fields(values) {
  const groups = Map.groupBy ? Map.groupBy(values, s => s.group) : values.reduce((m, s) => m.set(s.group, [...(m.get(s.group) || []), s]), new Map());
  $('fields').replaceChildren(...[...groups].map(([group, list]) => {
    const set = el('fieldset'); set.append(el('legend', group));
    for (const s of list) { const l = el('label', undefined, { className: 'field' }); l.append(el('span', s.label), el('input', undefined, { type: 'number', inputMode: s.low < 0 ? 'text' : 'decimal', name: s.name, id: 'set-' + s.name, value: s.value, min: s.low, max: s.high, step: s.whole ? 1 : 'any', required: true }), el('span', s.unit)); set.append(l); }
    return set;
  }));
}
$('form').onsubmit = guard(async () => {
  const body = {}; for (const i of $('fields').querySelectorAll('input')) body[i.name] = i.valueAsNumber;
  await send('settings', body); $('form').querySelector('.main').textContent = 'Saved'; setTimeout(() => { $('form').querySelector('.main').textContent = 'Save'; }, 1500); await refresh();
});
$('defaults').onclick = () => { for (const s of settings) $('set-' + s.name).value = s.default; };

// ---------- the drive being shown ----------
let which = 'replay', d = blank(), view = { x: 0, y: 0, k: 8, fit: true, follow: false }, asking = 0;
function blank() { return { count: 0, revision: 0, after: 0, scans: [], path: [], truth: [], summary: null }; }
function choose(name) { which = name; d = blank(); view.fit = true; asking++; for (const b of $('which').children) b.setAttribute('aria-pressed', b.dataset.which === name); readings(); draw(); poll(asking); }
$('which').onclick = e => { const b = e.target.closest('[data-which]'); if (b) choose(b.dataset.which); };
async function poll(turn) {
  let wait = 250;
  try {
    const r = await ask(`session?which=${which}&count=${d.count}&after=${d.after}&revision=${d.revision}`); if (turn !== asking) return;
    if (r.count !== d.count) { const began = d.count !== 0; d = blank(); d.count = r.count; if (began) view.fit = true; }
    const ended = d.summary?.state !== r.summary.state && ['finished', 'failed'].includes(r.summary.state);
    d.summary = r.summary; if (r.truth) d.truth = r.truth;
    for (const s of r.scans) { while (d.path.length < s[0]) d.path.push(s.slice(2, 5)); d.path[s[0]] = s.slice(2, 5); d.scans.push(s); }
    d.after += r.scans.length;
    if (r.path) { r.path.poses.forEach((p, i) => { d.path[r.path.from + i] = p; }); d.revision = r.revision; }
    if (ended && r.summary.message) notice(r.summary.message);
    if (r.scans.length || r.path || ended) { readings(); draw(); }
    wait = r.more ? 0 : r.summary.state === 'running' ? 200 : 1000; if (lost) { lost = false; notice(''); }
  } catch (x) {
    if (turn !== asking || x.status === 401) return;
    if (x.status === 0) { lost = true; notice(x.message); } else if (x.status !== 404) notice(x.message);
    wait = 1500; readings();
  }
  setTimeout(() => { if (turn === asking) poll(turn); }, document.hidden ? 3000 : wait);
}
let lost = false;
function readings() {
  const s = d.summary, now = d.scans.at(-1), at = d.path.at(-1), running = s?.state === 'running';
  $('empty').hidden = d.path.length > 0; $('empty').textContent = which === 'live' ? 'Waiting for the sensors. The drive appears here when the first frame arrives.' : 'Open the Drives list and run one. The demo needs no files.';
  $('state').textContent = !s ? 'No drive open' : `${s.name}: ${{ waiting: 'waiting', running: which === 'live' ? 'live' : 'playing', finished: 'finished', failed: 'failed' }[s.state]}${s.simulated ? ', simulated' : ''}`;
  $('stop').hidden = !(running && which === 'replay'); $('saves').hidden = s?.state !== 'finished';
  $('save-path').href = 'api/path.csv?which=' + which; $('save-summary').href = 'api/summary.json?which=' + which;
  pairs($('now'), !now ? [] : [['East', cm(at[0])], ['North', cm(at[1])], ['Heading', (at[2] * 180 / Math.PI).toFixed(1) + '°'], ['Speed', now[5].toFixed(1) + ' m/s', now[6] ? '' : 'bad'], ['RTK', now[7] ? 'Good' : 'None', now[7] ? 'good' : 'bad'], ['Camera features', now[8]]]);
  const fix = x => x.toFixed(1), rows = !now ? [] : [['Time', fix(now[1]) + ' s'], ['Driven', cm(s.distance_cm / 100)]];
  if (now && s.error_finished) rows.push(['Average error, finished', fix(s.error_finished.average_cm) + ' cm']);
  if (now && s.error_live) rows.push(['Average error, live', fix(s.error_live.average_cm) + ' cm']);
  if (now) { rows.push(['RTK clock late by', fix(s.rtk_delay_ms) + ' ms'], ['Gyroscope error', s.gyro_error_deg_per_s.toFixed(2) + '°/s']); if (s.lost_scans || s.bad_lines) rows.push(['Lost scans', s.lost_scans], ['Lines skipped', s.bad_lines]); }
  pairs($('found'), rows);
}

// ---------- map ----------
const layers = { path: true, live: false, truth: true, dots: true };
$('legend').onclick = e => { const b = e.target.closest('[data-layer]'); if (!b) return; const k = b.dataset.layer; layers[k] = !layers[k]; b.setAttribute('aria-pressed', layers[k]); draw(); };
let due = 0; function draw() { if (!due) due = requestAnimationFrame(() => { due = 0; paint(); }); }
function paint() {
  const w = canvas.clientWidth, h = canvas.clientHeight, dpr = Math.min(devicePixelRatio || 1, 3); if (!w || !h) return;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
  const color = n => { probe.style.color = `var(--${n})`; return getComputedStyle(probe).color; };
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0); ctx.clearRect(0, 0, w, h);
  const top = Math.min(h * .3, $('legend').offsetHeight + 16), low = 60, all = d.truth.length ? d.path.concat(d.truth) : d.path;
  if (view.fit && all.length) {
    let a = Infinity, b = Infinity, c = -Infinity, e = -Infinity; for (const p of all) { a = Math.min(a, p[0]); c = Math.max(c, p[0]); b = Math.min(b, p[1]); e = Math.max(e, p[1]); }
    view.k = Math.min(60, (w - 48) / Math.max(4, c - a), Math.max(40, h - top - low) / Math.max(4, e - b)); view.x = (a + c) / 2; view.y = (b + e) / 2 + (top - low) / 2 / view.k;
  }
  if (view.follow && d.path.length) { const p = d.path.at(-1); view.x = p[0]; view.y = p[1]; }
  const { k } = view, X = x => w / 2 + (x - view.x) * k, Y = y => h / 2 - (y - view.y) * k;
  const step = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000].find(s => s * k > 55) || 10000; ctx.strokeStyle = color('line'); ctx.lineWidth = .5; ctx.beginPath();
  for (let x = Math.ceil((view.x - w / 2 / k) / step) * step; X(x) < w; x += step) { ctx.moveTo(X(x), 0); ctx.lineTo(X(x), h); }
  for (let y = Math.ceil((view.y - h / 2 / k) / step) * step; Y(y) > 0; y += step) { ctx.moveTo(0, Y(y)); ctx.lineTo(w, Y(y)); } ctx.stroke();
  if (layers.dots) {
    ctx.fillStyle = color('dots'); ctx.globalAlpha = .45; const r = Math.max(1, Math.min(2.5, k * .12)), skip = Math.max(1, Math.floor(d.scans.length / 1500));
    for (let i = d.scans.length - 1; i >= 0; i -= skip) { const s = d.scans[i], p = d.path[s[0]], c = Math.cos(p[2]) / 100, n = Math.sin(p[2]) / 100, q = s[9]; if (Math.hypot(X(p[0]) - w / 2, Y(p[1]) - h / 2) > w + h + 60 * k) continue; for (let j = 0; j < q.length; j += 2) ctx.fillRect(X(p[0] + c * q[j] - n * q[j + 1]) - r / 2, Y(p[1] + n * q[j] + c * q[j + 1]) - r / 2, r, r); } ctx.globalAlpha = 1;
  }
  const line = (pts, name, width, dash = []) => { if (pts.length < 2) return; ctx.strokeStyle = color(name); ctx.lineWidth = width; ctx.setLineDash(dash); ctx.lineJoin = 'round'; ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(X(p[0]), Y(p[1])) : ctx.moveTo(X(p[0]), Y(p[1]))); ctx.stroke(); ctx.setLineDash([]); };
  if (layers.path) line(d.path, 'path', 3.5); if (layers.live) line(d.scans.map(s => [s[2], s[3]]), 'live', 2); if (layers.truth) line(d.truth, 'truth', 1.5, [6, 5]);
  const p = d.path.at(-1); if (p) { ctx.save(); ctx.translate(X(p[0]), Y(p[1])); ctx.rotate(-p[2]); ctx.fillStyle = color('ink'); ctx.strokeStyle = color('panel'); ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(13, 0); ctx.lineTo(-9, 8); ctx.lineTo(-5, 0); ctx.lineTo(-9, -8); ctx.closePath(); ctx.stroke(); ctx.fill(); ctx.restore(); }
  if (d.path.length) { ctx.fillStyle = ctx.strokeStyle = color('ink'); ctx.lineWidth = 2; ctx.beginPath(); const room = $('zoom').offsetLeft - 30, bar = [5000, 2000, 1000, 500, 200, 100, 50, 20, 10, 5, 2, 1, .5, .2, .1, .05].find(s => s * k <= Math.min(room, 130)) || .02; ctx.moveTo(12, h - 20); ctx.lineTo(12, h - 14); ctx.lineTo(12 + bar * k, h - 14); ctx.lineTo(12 + bar * k, h - 20); ctx.stroke(); ctx.font = '13px system-ui, sans-serif'; ctx.fillText(cm(bar), 14, h - 24); }
}
const probe = el('i', undefined, { hidden: false }); probe.style.display = 'none'; document.body.append(probe);
const free = () => { view.fit = false; view.follow = false; $('follow').setAttribute('aria-pressed', false); };
function zoom(f, x = canvas.clientWidth / 2, y = canvas.clientHeight / 2, keep = false) {
  const w = canvas.clientWidth, h = canvas.clientHeight, k = Math.min(2000, Math.max(.05, view.k * f)), mx = view.x + (x - w / 2) / view.k, my = view.y - (y - h / 2) / view.k;
  if (!keep) view.fit = false; view.x = mx - (x - w / 2) / k; view.y = my + (y - h / 2) / k; view.k = k; draw();
}
$('in').onclick = () => zoom(1.5); $('out').onclick = () => zoom(1 / 1.5); $('fit').onclick = () => { free(); view.fit = true; draw(); };
$('follow').onclick = () => { view.follow = !view.follow; view.fit = false; if (view.follow) view.k = Math.max(view.k, 8); $('follow').setAttribute('aria-pressed', view.follow); draw(); };
canvas.addEventListener('wheel', e => { e.preventDefault(); zoom(Math.exp(-e.deltaY * (e.deltaMode ? .05 : .0015)), e.offsetX, e.offsetY); }, { passive: false });
const fingers = new Map(); // one finger moves the map, two also zoom it
canvas.addEventListener('pointerdown', e => { canvas.setPointerCapture(e.pointerId); fingers.set(e.pointerId, [e.offsetX, e.offsetY]); });
canvas.addEventListener('pointermove', e => {
  if (!fingers.has(e.pointerId)) return; const mid = () => { const q = [...fingers.values()].slice(0, 2), x = q.reduce((s, p) => s + p[0], 0) / q.length, y = q.reduce((s, p) => s + p[1], 0) / q.length; return [x, y, q[1] ? Math.hypot(q[0][0] - q[1][0], q[0][1] - q[1][1]) : 0]; };
  const a = mid(); fingers.set(e.pointerId, [e.offsetX, e.offsetY]); const b = mid(); if (b[0] === a[0] && b[1] === a[1] && b[2] === a[2]) return;
  free(); view.x -= (b[0] - a[0]) / view.k; view.y += (b[1] - a[1]) / view.k; if (a[2] > 10 && b[2] > 10) zoom(b[2] / a[2], b[0], b[1]); draw();
});
for (const n of ['pointerup', 'pointercancel']) canvas.addEventListener(n, e => fingers.delete(e.pointerId));
new ResizeObserver(draw).observe(canvas); matchMedia('(prefers-color-scheme: dark)').addEventListener('change', draw);

// ---------- start ----------
async function start() {
  try { const s = await refresh(); $('login').hidden = true; app.hidden = false; fields(settings); show('map'); choose(s.live ? 'live' : 'replay'); if (s.sensors) sensors(); }
  catch (x) { if (x.status !== 401) { app.hidden = false; show('map'); notice(x.message); setTimeout(start, 2000); } }
}
start();
