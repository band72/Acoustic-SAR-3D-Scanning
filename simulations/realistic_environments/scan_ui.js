/* Radar scanning in the scene pages. Inside the Radar SAR Suite: place the slider and scan.
 * On the public site: a link that opens the same spot in the suite on the visitor's computer. */
(function () {
  'use strict';
  const T = window.THREE, id = document.body.dataset.scene, q = new URLSearchParams(location.search), suite = location.pathname.startsWith('/scenes/') && parent !== window;
  // Good first positions: a share of the rover's route, and a turn from its direction
  const SPOTS = { forest: [0, 0], park: [0.1, 0], city: [0.02, 0], office: [0.55, 0] };
  const wait = () => window.simDebug ? start(window.simDebug) : requestAnimationFrame(wait);
  if (T && T.OrbitControls) wait();

  function start(dbg) {
    const { sim, view, st, orbit } = dbg, S = sim.scene, $ = s => document.querySelector(s);
    if (!suite) {
      const a = document.createElement('p'); a.innerHTML = '<a id="radarscan" href="http://localhost:8765/">Scan this spot with radar</a><br><small>Opens the Radar SAR Suite, which must be running on this computer.</small>';
      $('#side nav').after(a);
      const link = $('#radarscan'), aim = () => { const p = sim.pose; link.href = `http://localhost:8765/#scene=${id}&x=${p.x.toFixed(2)}&z=${p.z.toFixed(2)}&yaw=${p.yaw.toFixed(3)}`; };
      link.onpointerdown = link.onfocus = aim; aim(); return;
    }
    const [share, turn] = SPOTS[id], home = S.pathAt(share * S.length), num = (k, d) => q.has(k) && isFinite(+q.get(k)) ? +q.get(k) : d;
    const place = { x: num('x', home.x), z: num('z', home.z), yaw: num('yaw', home.yaw + turn), height: num('h', 1.2) };
    let scanned = null;
    document.body.classList.add('scan'); st.run = false; $('[data-v=orbit]').click(); $('[data-g=show][data-v=scene]').click();

    const deg = () => ((Math.round(place.yaw * 180 / Math.PI) % 360) + 360) % 360, row = (k, label, min, max, step, val) => `<label class="sl"><span>${label}</span><output id="v_${k}"></output><input type="range" id="${k}" min="${min}" max="${max}" step="${step}" value="${val}"></label>`;
    const box = document.createElement('form'); box.id = 'scan'; box.className = 'panel';
    box.innerHTML = `<h1>Radar scan</h1><p>Click the ground to move the slider. Drag to look around.</p>
${row('yaw', 'Facing', 0, 359, 1, deg())}${row('sh', 'Slider height', 0.5, 2.5, 0.1, place.height)}${row('len', 'Slider length', 0.3, 2, 0.1, 1)}
${row('n', 'Passes at different heights', 1, 6, 1, 1)}${row('gap', 'Height between passes', 0.1, 0.5, 0.05, 0.3)}${row('wob', 'Hidden slider wobble', 0, 3, 0.1, 0.5)}${row('ref', 'Corner reflectors', 0, 8, 1, 5)}
<label class="ck"><input type="checkbox" id="mov" checked>People and traffic keep moving</label>
<div class="row"><button id="go">Scan</button><button type="button" id="turn">Look from the slider</button></div>
<label class="ck" id="imgrow" hidden><input type="checkbox" id="showimg" checked>Show the radar's results</label><p id="scanmsg" role="status"></p>`;
    document.body.append(box);
    const val = k => +$('#' + k).value, show = { yaw: v => v + '°', sh: v => (+v).toFixed(1) + ' m', len: v => (+v).toFixed(1) + ' m', n: v => v, gap: v => (+v).toFixed(2) + ' m', wob: v => (+v).toFixed(1) + ' mm', ref: v => v };

    // The slider, its stand and the area it looks at
    const rig = new T.Group(), result = new T.Group(), mat = (c, o = 1) => new T.MeshBasicMaterial({ color: c, transparent: o < 1, opacity: o, side: T.DoubleSide, depthWrite: o === 1, toneMapped: false, fog: false });
    const bar = new T.Mesh(new T.BoxGeometry(0.07, 0.07, 1), mat(0xf0a63a)), head = new T.Mesh(new T.BoxGeometry(0.06, 0.12, 0.12), mat(0x2370cd)), leg = new T.Mesh(new T.CylinderGeometry(0.02, 0.02, 1, 8), mat(0xc0c4bd));
    const fan = new T.Mesh(new T.RingGeometry(0.6, 8, 40, 1, -Math.PI / 6, Math.PI / 3).rotateX(-Math.PI / 2), mat(0xf0a63a, 0.16)), edge = new T.LineSegments(new T.EdgesGeometry(fan.geometry), new T.LineBasicMaterial({ color: 0xf0a63a, toneMapped: false, fog: false }));
    rig.add(bar, head, leg, fan, edge); view.scene.add(rig, result);
    const base = () => S.standY(place.x, place.z);
    function draw() {
      place.yaw = val('yaw') * Math.PI / 180; place.height = val('sh'); for (const k in show) $('#v_' + k).textContent = show[k]($('#' + k).value); $('#gap').disabled = val('n') < 2;
      rig.position.set(place.x, base() + place.height, place.z); rig.rotation.y = -place.yaw; bar.scale.z = val('len'); head.position.set(0.06, 0, 0); leg.scale.y = place.height; leg.position.y = -place.height / 2;
    }
    function look(fromSlider) {
      const y = base() + place.height, c = Math.cos(place.yaw), s = Math.sin(place.yaw), back = fromSlider ? -0.1 : S.indoor ? 3 : 5;
      view.camera.position.set(place.x - c * back, y + (fromSlider ? 0.15 : S.indoor ? 1 : 2), place.z - s * back); orbit.target.set(place.x + c * 4, y - 0.4, place.z + s * 4); orbit.update();
    }
    box.oninput = draw; $('#turn').onclick = () => look(true);
    let down = null; const canvas = view.renderer.domElement;
    canvas.addEventListener('pointerdown', e => { down = [e.clientX, e.clientY]; });
    canvas.addEventListener('pointerup', e => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 5) return;
      const r = canvas.getBoundingClientRect(), v = new T.Vector3((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2, 0.5).unproject(view.camera).sub(view.camera.position).normalize();
      const p = view.camera.position, h = sim.world.trace([p.x, p.y, p.z], [v.x, v.y, v.z], 80).solid;
      if (!h || h.n[1] < 0.7 || h.obj && h.obj.y > 0.6) return say('Choose a spot on the ground.');
      place.x = p.x + v.x * h.t; place.z = p.z + v.z * h.t; say(''); draw();
    });
    const say = t => { $('#scanmsg').textContent = t; };

    box.onsubmit = async e => {
      e.preventDefault(); say('Tracing what the radar sees…'); await new Promise(r => setTimeout(r, 30));
      try {
        const a = await (await fetch('/api/surfaces', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' })).json(); for (const k in window.SimRadar.adjust) delete window.SimRadar.adjust[k]; Object.assign(window.SimRadar.adjust, a.adjust);
        const n = val('n'), length = val('len'), v = window.SimScan.capture(S, place, { passes: n, seconds: length / 0.02, reflectors: val('ref'), moving: $('#mov').checked, rays: 40000, env: sim.env });
        if (v.nearest < 1) return say('Something stands less than 1 m in front of the slider. Move or turn it.');
        if (v.points.length < 50) return say('There is almost nothing in view from here. Move or turn the slider.');
        v.points = v.points.map(p => [+p[0].toFixed(4), +p[1].toFixed(4), +p[2].toFixed(4), +p[3].toPrecision(3)]);
        scanned = { place: { ...place }, targets: v.targets }; clear(); marks(); say('');
        parent.postMessage({ type: 'scan', body: { scene: id, place: { ...place }, view: v, length_m: length, step_mm: 1, speed_mm_s: 20, motion_mm: val('wob'), heights: Array.from({ length: n }, (_, i) => +(i * val('gap')).toFixed(3)) } }, location.origin);
      } catch (err) { say(err.message.charAt(0).toUpperCase() + err.message.slice(1) + '.'); }
    };

    // Results, laid back into the scene where they were captured
    const frame = () => window.SimScan.frame({ ...scanned.place, y: S.standY(scanned.place.x, scanned.place.z) + scanned.place.height });
    const clear = () => { while (result.children.length) { const m = result.children[0]; result.remove(m); m.geometry.dispose(); if (m.material.map) m.material.map.dispose(); m.material.dispose(); } };
    const ball = (p, r, c) => { const m = new T.Mesh(new T.SphereGeometry(r, 16, 12), mat(c, 0.6)); m.position.set(...p); result.add(m); };
    function marks() { const f = frame(); for (const t of scanned.targets) { const p = f.toScene(t.x, t.y, t.z), y = S.standY(p[0], p[2]), stake = new T.Mesh(new T.CylinderGeometry(0.015, 0.015, p[1] - y, 6), mat(0xc0c4bd)); stake.position.set(p[0], (p[1] + y) / 2, p[2]); result.add(stake); const m = new T.Mesh(new T.OctahedronGeometry(0.07), mat(0xf4f6f2)); m.position.set(...p); result.add(m); } }
    addEventListener('message', e => {
      if (e.origin !== location.origin || e.source !== parent || !e.data) return; const d = e.data;
      if (!['sar', 'cloud'].includes(d.type) || !d.place) return;
      scanned = { place: d.place, targets: d.targets }; Object.assign(place, d.place); $('#yaw').value = deg(); $('#sh').value = place.height; draw(); clear(); marks(); $('#imgrow').hidden = false; $('#showimg').checked = result.visible = true;
      const f = frame();
      if (d.type === 'cloud') for (const p of d.points) ball(f.toScene(p.x, p.y, p.z), 0.12, 0x2370cd);
      else {
        // Laid on the ground: a point on the ground at distance r lies sqrt(r² - height²) ahead
        const g = new T.PlaneGeometry(1, 1, 30, 60), uv = g.attributes.uv, at = g.attributes.position, h = scanned.place.height;
        for (let i = 0; i < uv.count; i++) { const x = d.x0 + uv.getX(i) * (d.x1 - d.x0), r = d.r0 + uv.getY(i) * (d.r1 - d.r0), p = f.toScene(x, Math.sqrt(Math.max(0, r * r - h * h)), 0); at.setXYZ(i, p[0], S.standY(p[0], p[2]) + 0.04, p[2]); }
        const m = mat(0xffffff, 0.99); m.map = new T.TextureLoader().load(d.url); m.map.encoding = T.sRGBEncoding; result.add(new T.Mesh(g, m));
      }
      const y = base() + place.height, cy = Math.cos(place.yaw), sy = Math.sin(place.yaw); view.camera.position.set(place.x - cy * 2.5, y + (S.indoor ? 1.6 : 4), place.z - sy * 2.5); orbit.target.set(place.x + cy * 4, y - 0.4, place.z + sy * 4); orbit.update();
    });
    $('#showimg').onchange = e => { result.visible = e.target.checked; };
    draw(); look(false); parent.postMessage({ type: 'ready', scene: id }, location.origin); window.scanDebug = { place, draw, look, result };
  }
})();
