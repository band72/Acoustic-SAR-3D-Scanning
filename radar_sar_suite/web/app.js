'use strict';
const $ = s => document.querySelector(s), $$ = s => [...document.querySelectorAll(s)];
const state = { scan: null, ranges: null, image: null, compare: null };
const RAMP = ['#191919', '#0e3d7e', '#1757ac', '#2370cd', '#338ced', '#6aabf1', '#9dc8f7', '#cce3fd', '#ffffff'].map(h => [1, 3, 5].map(i => parseInt(h.slice(i, i + 2), 16)));
const INK = '#a6a6a6', GRID = '#383838', SERIES = '#338ced', MARK = '#e76624';

function shade(t) { // 0 to 1 along the ramp
  const p = Math.max(0, Math.min(1, t)) * (RAMP.length - 1), i = Math.min(RAMP.length - 2, Math.floor(p));
  return RAMP[i].map((v, k) => v + (RAMP[i + 1][k] - v) * (p - i));
}
function el(tag, text, cls) { const e = document.createElement(tag); if (text !== undefined) e.textContent = text; if (cls) e.className = cls; return e; }
function table(head, rows) {
  const t = el('table');
  if (head) { const r = t.createTHead().insertRow(); head.forEach(h => r.append(el('th', h))); }
  const b = t.createTBody(); rows.forEach(c => { const r = b.insertRow(); c.forEach(v => r.append(el('td', v))); });
  return t;
}
const mm = (v, d = 1) => v === null || v === undefined ? '–' : (v * 1000).toFixed(d) + ' mm';
const signed = v => (v < 0 ? '−' : '+') + Math.abs(v * 1000).toFixed(1) + ' mm';
const values = form => Object.fromEntries([...new FormData(form)].map(([k, v]) => [k, v]));
const fail = m => { $('#error').textContent = m || ''; $('#error').hidden = !m; };

async function post(action, body) {
  let r;
  try { r = await fetch('/api/' + action, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) }); } catch { throw new Error('The suite is not running any more. Start it again in the terminal.'); }
  const out = await r.json(); if (!r.ok) throw new Error(out.error.charAt(0).toUpperCase() + out.error.slice(1) + (/[.!?]$/.test(out.error) ? '' : '.')); return out;
}
// Long jobs: one at a time, with progress
let working = false;
async function job(work) {
  if (working) return; working = true; fail(); const buttons = $$('main button'); buttons.forEach(b => b.disabled = true);
  const show = setTimeout(() => $('#busy').hidden = false, 250);
  const poll = setInterval(async () => { try { const p = await (await fetch('/api/progress')).json(); $('#busy progress').value = p.part; $('#busy span').textContent = p.text; } catch { /* the job itself reports a lost server */ } }, 300);
  try { return await work(); } catch (e) { fail(e.message); } finally { clearTimeout(show); clearInterval(poll); $('#busy').hidden = true; $('#busy progress').value = 0; $('#busy span').textContent = ''; buttons.forEach(b => b.disabled = false); working = false; }
}

// Charts
function canvas(c, height) { const w = c.clientWidth || 600, h = height || c.clientHeight, k = devicePixelRatio || 1; c.width = w * k; c.height = h * k; c.style.height = h + 'px'; const g = c.getContext('2d'); g.scale(k, k); g.font = '12px system-ui,sans-serif'; g.clearRect(0, 0, w, h); return [g, w, h]; }
function ticks(a, b, n) { const raw = (b - a) / n, p = 10 ** Math.floor(Math.log10(raw)), s = [1, 2, 5, 10].map(v => v * p).find(v => v >= raw), out = []; for (let i = Math.ceil(a / s - 1e-9); i * s <= b + 1e-9 * s; i++) out.push(+(i * s).toFixed(6)); return out; }
function axes(g, box, x, y, xl, yl, grid) {
  g.fillStyle = INK; g.strokeStyle = GRID; g.lineWidth = 1; g.textAlign = 'center'; g.textBaseline = 'top';
  for (const t of ticks(x.a, x.b, box.w / 80)) { const p = x.at(t); if (grid) { g.beginPath(); g.moveTo(p, box.y); g.lineTo(p, box.y + box.h); g.stroke(); } g.fillText(t, p, box.y + box.h + 6); }
  g.fillText(xl, box.x + box.w / 2, box.y + box.h + 22); g.textAlign = 'right'; g.textBaseline = 'middle';
  for (const t of ticks(y.a, y.b, box.h / 45)) { const p = y.at(t); if (grid) { g.beginPath(); g.moveTo(box.x, p); g.lineTo(box.x + box.w, p); g.stroke(); } g.fillText(t, box.x - 7, p); }
  g.save(); g.translate(13, box.y + box.h / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center'; g.fillText(yl, 0, 0); g.restore();
}
const scale = (a, b, p, q) => ({ a, b, at: v => p + (v - a) / (b - a) * (q - p), of: v => a + (v - p) / (q - p) * (b - a) });
function hover(c, text) { c.onpointermove = e => { const r = c.getBoundingClientRect(), t = text(e.clientX - r.left, e.clientY - r.top), tip = $('#tip'); tip.hidden = !t; if (t) { tip.textContent = t; tip.style.left = Math.min(e.clientX + 14, innerWidth - tip.offsetWidth - 8) + 'px'; tip.style.top = Math.max(4, e.clientY - 34) + 'px'; } }; c.onpointerleave = () => $('#tip').hidden = true; }
function line(c, xs, ys, xl, yl, lo, hi, tip) {
  const paint = at => {
    const [g, w, h] = canvas(c, +(c.dataset.h ||= c.getAttribute('height'))), box = { x: 56, y: 12, w: w - 70, h: h - 54 }, x = scale(xs[0], xs[xs.length - 1], box.x, box.x + box.w), y = scale(lo, hi, box.y + box.h, box.y);
    axes(g, box, x, y, xl, yl, true); g.save(); g.beginPath(); g.rect(box.x, box.y, box.w, box.h); g.clip(); g.strokeStyle = SERIES; g.lineWidth = 1.5; g.beginPath(); xs.forEach((v, i) => g.lineTo(x.at(v), y.at(ys[i]))); g.stroke();
    if (at !== undefined) { g.strokeStyle = INK; g.lineWidth = 1; g.beginPath(); g.moveTo(x.at(xs[at]), box.y); g.lineTo(x.at(xs[at]), box.y + box.h); g.stroke(); } g.restore(); return [x, box];
  };
  const [x, box] = paint();
  hover(c, px => { if (px < box.x || px > box.x + box.w) { paint(); return ''; } const v = x.of(px); let a = 0, b = xs.length - 1; while (b - a > 1) { const m = (a + b) >> 1; xs[m] < v ? a = m : b = m; } const i = v - xs[a] < xs[b] - v ? a : b; paint(i); return tip(xs[i], ys[i]); });
  const leave = c.onpointerleave; c.onpointerleave = () => { leave(); paint(); };
}
const bytes = im => im.bytes || (im.bytes = Uint8Array.from(atob(im.data), c => c.charCodeAt(0)));
function bitmap(im, depth, light) { // first row at the bottom; light: dark parts are see-through
  const d = bytes(im), c = document.createElement('canvas'); c.width = im.cols; c.height = im.rows; const g = c.getContext('2d'), o = g.createImageData(im.cols, im.rows), lut = Array.from({ length: 256 }, (_, v) => shade(1 + (v / 255 - 1) * im.floor / depth));
  for (let r = 0; r < im.rows; r++) for (let k = 0; k < im.cols; k++) { const q = ((im.rows - 1 - r) * im.cols + k) * 4, s = lut[d[r * im.cols + k]]; o.data[q] = s[0]; o.data[q + 1] = s[1]; o.data[q + 2] = s[2]; o.data[q + 3] = light ? Math.max(0, Math.min(1, 1.4 * (1 + (d[r * im.cols + k] / 255 - 1) * im.floor / depth))) * 255 : 255; }
  g.putImageData(o, 0, 0); return c;
}
const levelAt = (im, u, v) => { const k = Math.min(im.cols - 1, Math.floor(u * im.cols)), r = Math.min(im.rows - 1, Math.floor(v * im.rows)), b = bytes(im)[r * im.cols + k]; return b ? ((b / 255 - 1) * im.floor).toFixed(0) + ' dB' : 'below −' + im.floor + ' dB'; };

// Plan
let planTimer;
async function plan() {
  try {
    const p = await post('plan', values($('#plan form'))); fail();
    $('#planout').replaceChildren(...p.problems.map(t => el('p', '⚠ ' + t, 'problem')), table(null, [
      ['Resolution along the slider', mm(p.cross)], ['Resolution in distance', mm(p.range)], ['Radar step per frame', `${mm(p.step, 2)} (limit ${mm(p.max_step, 2)})`],
      ['Frames', p.frames.toLocaleString('en')], ['Scan time', p.seconds.toFixed(0) + ' s'], ['File size', (p.bytes / 1e6).toFixed(0) + ' MB'],
      ['Position accuracy needed without autofocus', mm(p.tolerance, 2)], ['Longest range', p.max_range.toFixed(1) + ' m']]));
    $('#script').disabled = p.problems.length > 0;
  } catch (e) { $('#planout').replaceChildren(el('p', '⚠ ' + e.message, 'problem')); $('#script').disabled = true; }
}
$('#plan form').oninput = () => { clearTimeout(planTimer); planTimer = setTimeout(plan, 200); };
$('#plan form').onsubmit = e => e.preventDefault();
function save(name, blob) { const a = el('a'); a.href = URL.createObjectURL(blob); a.download = name; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 5000); }
$('#script').onclick = () => job(async () => save('slider_scan.lua', new Blob([(await post('script', values($('#plan form')))).text])));

// Capture
async function refresh() {
  const s = await post('status');
  if (!$('[name=scene]').options.length) for (const [k, v] of Object.entries(s.scenes)) $('[name=scene]').add(new Option(v, k));
  $('#files').replaceChildren(new Option(s.files.length ? 'Choose a file' : 'No recordings yet', ''), ...s.files.map(f => new Option(`${f.name}, ${f.megabytes} MB${f.simulated ? ', simulated' : ''}`, f.name)));
  if (!$('#place').options.length) { for (const [k, v] of Object.entries(s.places)) $('#place').add(new Option(v, k)); if (!$('#place').options.length) $('[data-tab=scene]').hidden = true; }
  state.groups = s.groups; $('#grouprow').hidden = !s.groups.length; $('#group').replaceChildren(new Option('Choose a scan', ''), ...s.groups.map(g => new Option(`${g.name.replace(/^simulated_/, '')}, ${g.passes.length} passes`, g.name)));
  if (s.scan) loaded(s.scan, true);
}
function loaded(scan, keep) {
  state.scan = scan; if (!keep) { state.ranges = state.image = state.compare = null; drawImage(); $('#cmpout').replaceChildren(el('p', 'Form an image, then compare its targets with your surveyed points.', 'hint')); }
  const now = $('#now'); now.replaceChildren(`${scan.name}: ${scan.frames} frames over ${scan.length.toFixed(2)} m${scan.lost ? `, ${scan.lost} skipped for lost packets` : ''}`); if (scan.simulated) now.append(' ', el('strong', 'Simulated', 'sim'));
  $('#delay').textContent = scan.delay_mm ? `Subtracting ${scan.delay_mm.toFixed(1)} mm.` : 'Not calibrated.';
  if (keep && ($('[name=survey]').value || $('[name=known_m]').value)) return; // keep what the user typed
  const t = scan.truth ? scan.truth.targets : [], ahead = t.find(p => Math.abs(p.x) < 0.005);
  $('[name=known_m]').value = ahead ? Math.hypot(ahead.y, ahead.z).toFixed(4) : '';
  $('[name=survey]').value = t.length ? 'name,x_m,y_m,z_m\n' + t.map(p => [p.name.replace(/,/g, ''), p.x, p.y, p.z].join()).join('\n') : '';
}
$('#simform').onsubmit = e => { e.preventDefault(); job(async () => { loaded(await post('simulate', values(e.target))); await refresh(); go('range'); }); };
$('#loadform').onsubmit = e => { e.preventDefault(); job(async () => { const v = values(e.target); v.path = v.path || $('#files').value; loaded(await post('load', v)); go('range'); }); };

// Range
async function ranges() { if (!state.scan) return fail('Load or simulate a recording first.'); state.ranges = await post('ranges', { far_m: $('#far').value }); $('#rangewarn').replaceChildren(...state.ranges.warnings.map(t => el('p', '⚠ ' + t, 'problem'))); drawRanges(); }
function drawRanges() {
  const r = state.ranges; if (!r || $('#range').hidden) return;
  line($('#profile'), r.range, r.db, 'Distance (m), before subtracting the delay', 'Strength (dB)', -80, 3, (x, y) => `${y.toFixed(0)} dB at ${x.toFixed(3)} m`);
  const c = $('#waterfall'), [g, w, h] = canvas(c, 340), box = { x: 56, y: 12, w: w - 70, h: h - 54 }, x = scale(r.x0, r.x1, box.x, box.x + box.w), y = scale(r.r0, r.r1, box.y + box.h, box.y);
  g.imageSmoothingEnabled = false; g.drawImage(bitmap(r.waterfall, 45), box.x, box.y, box.w, box.h); axes(g, box, x, y, 'Slider position (m)', 'Distance (m)');
  hover(c, (px, py) => { const u = (px - box.x) / box.w, v = 1 - (py - box.y) / box.h; return u < 0 || u > 1 || v < 0 || v > 1 ? '' : `${levelAt(r.waterfall, u, v)} at slider ${x.of(px).toFixed(2)} m, distance ${y.of(py).toFixed(2)} m`; });
}
$('#far').onchange = () => job(ranges);
$('#calform').onsubmit = e => { e.preventDefault(); job(async () => calibrated(await post('calibrate', values(e.target)))); };
$('#calclear').onclick = () => job(async () => calibrated(await post('calibrate', { known_m: 1, clear: true })));
function calibrated(scan) { loaded(scan, true); if (state.image) { state.image = null; drawImage(); } }

// Image
$('#imgform').onsubmit = e => { e.preventDefault(); job(async () => { const v = values(e.target); v.focus = !!v.focus; state.image = await post('image', v); drawImage(); }); };
let shown = null;
function drawImage() {
  $('#dyn').textContent = $('#dynamic').value + ' dB'; const r = state.image, c = $('#sar'); $('#png').disabled = $('#csv').disabled = !r;
  if ($('#image').hidden) return;
  if (!r) { $('#truerow').hidden = $('#inscene').hidden = $('#surface').hidden = true; $('#imgout').replaceChildren(el('p', state.scan ? 'Choose the area and form the image. It takes about 10 to 30 seconds.' : 'Load or simulate a recording first.', 'hint')); $('#targets').replaceChildren(); $('#motionfig').hidden = true; canvas(c, 420); hover(c, () => ''); return; }
  shown = paint(c, r, c.clientWidth || 600, true);
  const { x, y, box } = shown;
  hover(c, (px, py) => { const u = (px - box.x) / box.w, v = 1 - (py - box.y) / box.h; if (u < 0 || u > 1 || v < 0 || v > 1) return ''; const i = $('#marks').checked ? r.targets.findIndex(t => Math.hypot(x.at(t.x) - px, y.at(t.r) - py) < 12) : -1; if (i >= 0) { const t = r.targets[i]; return `Target ${i + 1}, ${t.db.toFixed(1)} dB\nx ${t.x.toFixed(4)} m, distance ${t.r.toFixed(4)} m`; } return `${levelAt(r.image, u, v)}\nx ${x.of(px).toFixed(2)} m, distance ${y.of(py).toFixed(2)} m`; });
  $('#truerow').hidden = !r.outline.length; $('#inscene').hidden = !(r.scan.truth && r.scan.truth.place); surfaceForm(r);
  const notes = r.warnings.map(t => el('p', '⚠ ' + t, 'problem')); if (r.coarse) notes.push(el('p', '⚠ The area is large, so pixels are coarser than the radar\'s resolution. Weak targets may be missed; choose a smaller area.', 'problem')); if (!r.scan.delay_mm) notes.push(el('p', '⚠ The radar delay is not calibrated, so distances have a constant error.', 'problem'));
  $('#imgout').replaceChildren(...notes, table(null, [['Smallest detail along the slider', `${mm(r.cross)} at ${r.cross_at.toFixed(1)} m`], ['Smallest detail in distance', mm(r.range)], ['Autofocus', r.focused ? `${r.gain.toFixed(1)}× sharper` : 'no change'], ...(r.focused ? [['Wobble corrected', r.motion_rms.toFixed(2) + ' mm RMS']] : [])]));
  $('#motionfig').hidden = !r.focused; if (r.focused) { const top = Math.max(0.1, ...r.motion.mm.map(Math.abs)) * 1.1; line($('#motion'), r.motion.x, r.motion.mm, 'Slider position (m)', 'mm', -top, top, (a, b) => `${b.toFixed(2)} mm at ${a.toFixed(3)} m`); }
  $('#targets').replaceChildren(table(['Target', 'x (m)', 'Distance (m)', 'Strength', 'Width'], r.targets.map((t, i) => [i + 1, t.x.toFixed(4), t.r.toFixed(4), t.db.toFixed(1) + ' dB', mm(t.width)])));
}
function paint(c, r, width, marks) {
  const span = (r.r1 - r.r0) / (r.x1 - r.x0), room = width - 74, high = Math.min(room * span, 680), box = { y: 14, h: high, w: high / span }; box.x = 58 + (room - box.w) / 2;
  c.style.width = ''; const [g] = canvas(c, Math.round(high + 60)), x = scale(r.x0, r.x1, box.x, box.x + box.w), y = scale(r.r0, r.r1, box.y + box.h, box.y);
  g.fillStyle = '#191919'; g.fillRect(0, 0, width, high + 60); g.drawImage(bitmap(r.image, +$('#dynamic').value), box.x, box.y, box.w, box.h); axes(g, { ...box, x: box.x }, x, y, 'Along the slider (m)', 'Distance (m)');
  if (marks && $('#truth').checked) { g.fillStyle = '#5fd38a'; for (const [px, pr] of r.outline) g.fillRect(x.at(px) - 0.75, y.at(pr) - 0.75, 1.5, 1.5); }
  if (marks && $('#marks').checked) { g.lineWidth = 1.5; g.strokeStyle = MARK; g.fillStyle = '#efefef'; g.textAlign = 'left'; g.textBaseline = 'middle'; r.targets.forEach((t, i) => { g.beginPath(); g.arc(x.at(t.x), y.at(t.r), 7, 0, 7); g.stroke(); if (i < 12) g.fillText(i + 1, x.at(t.x) + 10, y.at(t.r)); }); }
  if (r.scan.simulated) { g.fillStyle = '#fbb315'; g.textAlign = 'left'; g.textBaseline = 'top'; g.fillText('Simulated', box.x + 6, box.y + 6); }
  return { x, y, box };
}
$('#dynamic').oninput = $('#marks').onchange = $('#truth').onchange = drawImage;
$('#png').onclick = () => $('#sar').toBlob(b => save(state.image.scan.name.replace(/\.bin$/, '') + '.png', b));
$('#csv').onclick = () => { const r = state.image; save(r.scan.name.replace(/\.bin$/, '') + '_targets.csv', new Blob([(r.scan.simulated ? '# SIMULATED DATA\n' : '') + 'target,x_m,distance_m,strength_db,width_m\n' + r.targets.map((t, i) => [i + 1, t.x.toFixed(5), t.r.toFixed(5), t.db.toFixed(2), t.width === null ? '' : t.width.toFixed(5)].join()).join('\n') + '\n'])); };

// Compare
$('#cmpform').onsubmit = e => { e.preventDefault(); job(async () => {
  const r = await post('compare', { ...values(e.target), id: state.image ? state.image.id : undefined }), sim = r.simulated;
  $('#cmpout').replaceChildren(...(sim ? [el('p', '⚠ Simulated recording: this checks the processing, not real-world accuracy.', 'problem')] : []),
    el('p', r.matched ? `Found ${r.matched} of ${r.rows.length} points. Typical error (RMSE) ${mm(r.rmse)}: ${mm(r.rmse_x)} along the slider and ${mm(r.rmse_r)} in distance.${shift(r)}` : 'None of the surveyed points matched a target.'),
    table(['Point', 'x (m)', 'Distance (m)', 'Error along', 'Error in distance', 'Total'], r.rows.map(q => [q.name, q.x.toFixed(3), q.r.toFixed(3), ...(q.found ? [signed(q.dx), signed(q.dr), mm(q.error)] : ['not found', '–', '–'])])));
}); };

// A shift shared by all points comes from the setup, not from the radar
const shift = r => r.rmse_after_shift === null ? '' : ` All points share a shift of ${signed(r.shift_x)} along the slider and ${signed(r.shift_r)} in distance; without it the error is ${mm(r.rmse_after_shift)}. A shared shift usually comes from the start time, the antenna position or the radar delay.`;

// Scene: a 3D page that sends back what the radar sees
let ready = false, waiting = null;
function openScene(name, where = '') { ready = false; $('#place').value = name; $('#world').src = `/scenes/${name === 'office' ? 'office_warehouse' : name}.html${where}`; }
$('#place').onchange = e => openScene(e.target.value);
addEventListener('message', e => {
  if (e.origin !== location.origin || e.source !== $('#world').contentWindow || !e.data) return;
  if (e.data.type === 'ready') { ready = true; if (waiting) { e.source.postMessage(waiting, location.origin); waiting = null; } }
  if (e.data.type === 'scan') job(async () => {
    const scan = await post('scan_scene', e.data.body), t = scan.truth.targets.map(p => Math.hypot(p.y, p.z)); loaded(scan); await refresh(); $('#far').value = 15;
    const f = $('#imgform'), put = (k, v) => { f.elements[k].value = v; }; $('#dynamic').value = 62; const xs = scan.truth.targets.map(p => p.x); put('x0', Math.min(-2, ...xs.map(v => v - 0.3)).toFixed(1)); put('x1', Math.max(2, ...xs.map(v => v + 0.3)).toFixed(1)); put('r0', t.length ? Math.max(1, Math.min(...t) - 0.6).toFixed(1) : 2); put('r1', t.length ? (Math.max(...t) + 0.6).toFixed(1) : 8); if (scan.names.length > 1) usePasses(scan.names.map((n, i) => [n, e.data.body.heights[i]]), scan.truth); go('range');
  });
});
function toScene(message, truth = state.scan.truth) {
  const key = Object.entries($('#place').options).map(([, o]) => o).find(o => o.text === truth.scene).value, lift = truth.height_m || 0;
  message = { ...message, place: truth.place, targets: truth.targets.map(t => ({ ...t, z: t.z + lift })) }; tab('scene', true);
  if (ready && $('#place').value === key) $('#world').contentWindow.postMessage(message, location.origin); else { waiting = message; openScene(key); }
}
$('#inscene').onclick = () => { const r = state.image; toScene({ type: 'sar', url: bitmap(r.image, +$('#dynamic').value, true).toDataURL(), x0: r.x0, x1: r.x1, r0: r.r0, r1: r.r1 }); };

// 3D points from several heights
state.cloud = null;
function usePasses(passes, truth) {
  const f = $('#cloudform').elements, g = $('#imgform').elements; f.passes.value = 'file,height_m\n' + passes.map(p => p.join()).join('\n'); f.reference.value = '';
  if (!truth) return;
  for (const k of ['x0', 'x1', 'r0', 'r1']) f[k].value = g[k].value;
  const lift = truth.height_m || 0, t = [...truth.targets].sort((a, b) => Math.abs(a.x) - Math.abs(b.x))[0]; if (t) f.reference.value = [t.x, t.y, t.z + lift].map(v => +v.toFixed(4)).join(', ');
}
$('#group').onchange = e => { const g = state.groups.find(v => v.name === e.target.value); if (g) usePasses(g.passes); };
$('#cloudform').onsubmit = e => { e.preventDefault(); job(async () => {
  const v = values(e.target), c = values($('#loadform')); v.focus = !!v.focus;
  state.cloud = await post('cloud', { speed_mm_s: c.speed_mm_s, frame_ms: c.frame_ms, chirps: c.chirps, reversed: c.reversed, swap_iq: c.swap_iq, ...v }); state.cloud.area = Object.fromEntries(['x0', 'x1', 'r0', 'r1', 'z0', 'z1'].map(k => [k, +v[k]])); drawCloud();
}); };
function dots(c, points, xl, yl, xr, yr, at, bar) {
  const [g, w, h] = canvas(c, 300), box = { x: 56, y: 12, w: w - 70, h: h - 54 }, x = scale(...xr, box.x, box.x + box.w), y = scale(...yr, box.y + box.h, box.y); axes(g, box, x, y, xl, yl, true);
  for (const p of points) { const [px, py] = at(p); if (bar) { g.strokeStyle = SERIES; g.beginPath(); g.moveTo(x.at(px), y.at(py - p.error_z)); g.lineTo(x.at(px), y.at(py + p.error_z)); g.stroke(); } g.fillStyle = p.reference ? MARK : SERIES; g.beginPath(); g.arc(x.at(px), y.at(py), 4.5, 0, 7); g.fill(); }
  hover(c, (mx, my) => { const p = points.find(q => { const [a, b] = at(q); return Math.hypot(x.at(a) - mx, y.at(b) - my) < 10; }); return p ? `x ${p.x.toFixed(3)}, y ${p.y.toFixed(3)}, z ${p.z.toFixed(3)} m${p.reference ? '\nKnown reflector' : `\nHeight error about ${mm(p.error_z)}`}` : ''; });
}
function drawCloud() {
  const c = state.cloud; $$('[data-save]').forEach(b => b.disabled = !c); $('#cloudscene').hidden = !(c && c.place); if ($('#cloud').hidden) return;
  if (!c) { $('#cloudout').replaceChildren(el('p', 'One slider pass cannot measure height. Record two or more passes at different heights, or scan a scene with several passes, then list them here. Each pass takes about 15 to 60 seconds to process.', 'hint')); for (const k of ['#cloudtop', '#cloudside']) { canvas($(k), 300); hover($(k), () => ''); } $('#cloudlist').replaceChildren(); return; }
  const a = c.area, zs = c.points.map(p => p.z), low = Math.min(a.z0, ...zs), high = Math.max(a.z1, ...zs), scored = c.truth.filter(t => t.found), rms = k => Math.sqrt(scored.reduce((s, t) => s + t.error[k] ** 2, 0) / scored.length);
  $('#cloudout').replaceChildren(...(c.simulated ? [el('p', '⚠ Simulated recordings: this checks the processing, not real-world accuracy.', 'problem')] : []), ...c.warnings.map(t => el('p', '⚠ ' + t, 'problem')),
    el('p', `${c.points.length} points found, ${c.left_out.length} left out.` + (c.truth.length ? ` ${scored.length} of ${c.truth.length} known reflectors matched${scored.length ? `, with typical errors of ${mm(rms(0))} along, ${mm(rms(1))} outward and ${mm(rms(2))} in height` : ''}.` : '')));
  dots($('#cloudtop'), c.points, 'Along the slider (m)', 'Outward (m)', [a.x0, a.x1], [0, a.r1], p => [p.x, p.y]);
  dots($('#cloudside'), c.points, 'Outward (m)', 'Height (m)', [0, a.r1], [low, high], p => [p.y, p.z], true);
  $('#cloudlist').replaceChildren(table(['Point', 'x (m)', 'y (m)', 'z (m)', 'Height error', 'Strength', 'Passes'], c.points.map((p, i) => [p.reference ? `${i + 1}, known` : i + 1, p.x.toFixed(3), p.y.toFixed(3), p.z.toFixed(3), mm(p.error_z), p.strength.toFixed(1) + ' dB', p.passes])),
    ...(c.left_out.length ? [el('h2', 'Left out'), table(['x (m)', 'Distance (m)', 'Reason'], c.left_out.map(q => [q.x.toFixed(2), q.r.toFixed(2), q.reason]))] : []));
}
$$('[data-save]').forEach(b => b.onclick = () => job(async () => { const f = await post('export', { format: b.dataset.save }); save(f.name, new Blob([f.text])); drawCloud(); }));
$('#cloudscene').onclick = () => toScene({ type: 'cloud', points: state.cloud.points }, state.cloud.place);

// Walk: the radar is carried instead of sliding
state.walk = null;
$('#walkform').onsubmit = e => { e.preventDefault(); job(async () => { const v = values(e.target); v.focus = !!v.focus; v.use_angles = !!v.use_angles; state.walk = await post('walk', v); drawWalk(); }); };
function drawWalk() {
  if ($('#walk').hidden) return; const r = state.walk, c = $('#walkmap'); $('#walkpathfig').hidden = !r;
  if (!r) { $('#walkout').replaceChildren(el('p', 'Simulate someone walking past a scene with the radar, and see how good the tracking has to be. A 5 m walk takes about half a minute.', 'hint')); canvas(c, 300); hover(c, () => ''); $('#walklist').replaceChildren(); return; }
  const s = r.score, w = c.clientWidth || 600, span = (r.r1 - r.r0) / (r.x1 - r.x0), high = Math.min((w - 72) * span, 520), wide = high / span; const [g] = canvas(c, Math.round(high + 60)), box = { x: 58 + (w - 72 - wide) / 2, y: 14, w: wide, h: high }, x = scale(r.x0, r.x1, box.x, box.x + wide), y = scale(r.r0, r.r1, box.y + high, box.y);
  g.drawImage(bitmap(r.image, 45), box.x, box.y, box.w, box.h); axes(g, box, x, y, 'Along the walk (m)', 'Beside the path (m)');
  g.lineWidth = 1.5; g.strokeStyle = '#5fd38a'; for (const q of s.rows) { g.beginPath(); g.arc(x.at(q.x), y.at(q.r), 9, 0, 7); g.stroke(); } g.strokeStyle = '#7cc4ff'; for (const q of r.known) g.strokeRect(x.at(q.x) - 9, y.at(q.y) - 9, 18, 18); g.fillStyle = MARK; for (const p of r.points) { g.beginPath(); g.arc(x.at(p.x), y.at(p.y), 3, 0, 7); g.fill(); }
  g.fillStyle = '#fbb315'; g.textAlign = 'left'; g.textBaseline = 'top'; g.fillText('Simulated', box.x + 6, box.y + 6);
  hover(c, (px, py) => { const p = r.points.find(q => Math.hypot(x.at(q.x) - px, y.at(q.y) - py) < 10); return p ? `x ${p.x.toFixed(3)}, y ${p.y.toFixed(3)} m\nSeen in ${p.views} pieces, which differ by ${mm(p.spread)}${p.surveyed ? '\nSurveyed' : p.error ? '\nExpected error ' + mm(p.error) : ''}` : ''; });
  $('#walkout').replaceChildren(el('p', '⚠ Simulated walk: this tests the method, not real-world accuracy. Uneven ground and timing errors are left out.', 'problem'), ...r.warnings.map(t => el('p', '⚠ ' + t, 'problem')),
    ...(r.corrected && r.before !== null && s.rmse !== null ? [el('p', `The ${r.known.length} surveyed reflectors cut the typical error from ${mm(r.before)} to ${mm(s.rmse)}.`)] : []),
    el('p', `Found ${s.matched} of ${s.rows.length} ${r.known.length ? 'other ' : ''}reflectors` + (s.extra ? `, and ${s.extra} false point${s.extra > 1 ? 's' : ''}` : ' and no false points') + `. ${s.rmse === null ? '' : `Typical position error (RMSE) ${mm(s.rmse)}` + (s.rmse_after_shift === null ? '.' : `, or ${mm(s.rmse_after_shift)} relative to each other.`)}`),
    el('p', `${r.seconds.toFixed(1)} s of walking, ${r.frames.toLocaleString('en')} frames, imaged in ${r.pieces} overlapping pieces. Autofocus was used in ${r.focused}.`, 'hint'));
  const top = 1.15 * Math.max(1, ...r.path.up_mm.map(Math.abs)); line($('#walkpath'), r.path.x, r.path.up_mm, 'Along the walk (m)', 'mm', -top, top, (a, b) => `${b.toFixed(1)} mm at ${a.toFixed(2)} m`);
  $('#walklist').replaceChildren(table(['Reflector', 'x (m)', 'y (m)', 'Error along', 'Error sideways', 'Total'], s.rows.map(q => [q.name, q.x.toFixed(3), q.r.toFixed(3), ...(q.found ? [signed(q.dx), signed(q.dr), mm(q.error)] : ['not found', '–', '–'])])));
}

// Surface reflectivity
function surfaceForm(r) {
  const f = $('#surfform').elements; $('#surface').hidden = !r.targets.length || !window.SimRadar; f.target.replaceChildren(...r.targets.slice(0, 12).map((t, i) => new Option(`Target ${i + 1} at ${t.r.toFixed(2)} m`, i)));
  if (window.SimRadar && !f.material.options.length) for (const k of Object.keys(window.SimRadar.SURFACES)) f.material.add(new Option(k, k));
}
$('#surfform').onsubmit = e => { e.preventDefault(); job(async () => {
  const v = values(e.target), t = state.image.targets[v.target], m = await post('reflectivity', { ...v, id: state.image.id, ref_x: t.x, ref_r: t.r }), saved = (await post('surfaces')).adjust, model = 10 * Math.log10(window.SimRadar.sigma0(v.material, Math.cos(m.incidence_deg * Math.PI / 180))), by = m.db - model;
  const use = el('button', `Use this for ${v.material} in the scenes`), back = el('button', 'Remove all my measured values'); use.type = back.type = 'button';
  use.onclick = () => job(async () => { await post('surfaces', { set: { ...saved, [v.material]: by } }); use.disabled = true; use.textContent = 'Saved. New scans use it'; }); back.onclick = () => job(async () => { await post('surfaces', { set: {} }); back.textContent = 'Removed'; }); back.hidden = !Object.keys(saved).length;
  $('#surfout').replaceChildren(el('p', `Measured ${m.db.toFixed(1)} dB at ${m.incidence_deg.toFixed(0)}° from straight down. The model for ${v.material} gives ${model.toFixed(1)} dB.${m.looks < 30 ? ' The area is small, so expect an error of 1 dB or more.' : ''}`), ...(m.simulated ? [el('p', '⚠ This recording is simulated, so it cannot improve the model.', 'problem')] : [use]), back);
}); };

// Log: what the suite does, as it happens, from every window that uses it
const log = { last: 0, from: 0, lines: [], busy: false }, SIGN = { warning: '⚠ ', error: '✕ ', done: '✓ ' };
const clock = t => new Date(t * 1000).toLocaleTimeString('en-GB');
async function readLog() {
  if (log.busy || $('#log').hidden || document.hidden) return; log.busy = true;
  try {
    let got = await (await fetch('/api/log?after=' + log.last)).json(); if (got.last < log.last) { log.last = log.from = 0; log.lines = []; $('#loglines').replaceChildren(); got = await (await fetch('/api/log?after=0')).json(); } // the suite was restarted
    const box = $('#loglines'), follow = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
    for (const q of got.lines) { log.last = q.id; if (q.id <= log.from) continue; log.lines.push(q); const li = el('li', undefined, q.kind); li.append(el('time', clock(q.time)), el('span', (SIGN[q.kind] || '') + q.text)); box.append(li); }
    while (log.lines.length > 2000) { log.lines.shift(); box.firstChild.remove(); }
    $('#logempty').hidden = log.lines.length > 0; if (follow && got.lines.length) box.scrollTop = box.scrollHeight;
  } catch { /* the next job reports a lost server */ } finally { log.busy = false; }
}
setInterval(readLog, 500);
$('#logsteps').onchange = e => $('#loglines').classList.toggle('brief', !e.target.checked);
$('#logclear').onclick = () => { log.from = log.last; log.lines = []; $('#loglines').replaceChildren(); $('#logempty').hidden = false; };
$('#logsave').onclick = () => save('radar_suite_log.txt', new Blob([log.lines.map(q => `${clock(q.time)}  ${q.kind.padEnd(7)}  ${q.text}`).join('\n') + '\n']));
const go = name => { if ($('#log').hidden) tab(name); }; // a finished job does not pull you away from the log

function tab(name, keep) {
  if (name === 'scene' && !keep && !$('#world').getAttribute('src') && $('#place').options.length) openScene($('#place').value);
  $$('section').forEach(s => s.hidden = s.id !== name); $$('nav button').forEach(b => b.dataset.tab === name ? b.setAttribute('aria-current', 'page') : b.removeAttribute('aria-current')); history.replaceState(null, '', '#' + name); if (!working) fail();
  if (name === 'range' && state.scan && !state.ranges) (working ? ranges().catch(e => fail(e.message)) : job(ranges)); else if (name === 'range') drawRanges();
  if (name === 'image') drawImage(); if (name === 'cloud') drawCloud(); if (name === 'walk') drawWalk(); if (name === 'log') readLog();
}
$$('nav button').forEach(b => b.onclick = () => tab(b.dataset.tab));
let sized; addEventListener('resize', () => { clearTimeout(sized); sized = setTimeout(() => { drawRanges(); drawImage(); drawCloud(); drawWalk(); }, 120); });
const start = new URLSearchParams(location.hash.slice(1)), first = location.hash.slice(1);
plan(); refresh().catch(e => fail(e.message)).then(() => {
  const name = start.get('scene'), known = [...$('#place').options].some(o => o.value === name);
  if (known) openScene(name, '?' + new URLSearchParams(['x', 'z', 'yaw'].filter(k => isFinite(parseFloat(start.get(k)))).map(k => [k, parseFloat(start.get(k))])));
  tab(known || !first && $('#place').options.length ? 'scene' : $$('nav button').some(b => b.dataset.tab === first && !b.hidden) ? first : 'plan');
});
