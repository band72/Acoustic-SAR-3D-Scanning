/* Turns a scene layout into a lit, textured three.js (r128) scene. Textures are drawn in code. */
(function (root) {
  'use strict';
  const T = root.THREE, { makeRng } = root.SimPhysics, { segDist } = root.SimScenes;
  const css = (r, g, b, a = 1) => `rgba(${r | 0},${g | 0},${b | 0},${a})`;

  function canvasTex(w, h, draw, srgb = true, repeat = true) {
    const c = document.createElement('canvas'); c.width = w; c.height = h;
    draw(c.getContext('2d'), w, h, makeRng(w * 7 + h));
    const t = new T.CanvasTexture(c);
    if (repeat) t.wrapS = t.wrapT = T.RepeatWrapping;
    if (srgb) t.encoding = T.sRGBEncoding;
    t.anisotropy = 8; return t;
  }
  function speckle(g, w, h, r, n, amp, base, size = 2) {
    for (let i = 0; i < n; i++) { const v = r.range(-amp, amp); g.fillStyle = css(base[0] + v, base[1] + v, base[2] + v, r.range(0.15, 0.6)); const s = r.range(0.5, size); g.fillRect(r() * w, r() * h, s, s); }
  }
  function blotch(g, w, h, r, n, col, rad, a) {
    for (let i = 0; i < n; i++) {
      const x = r() * w, y = r() * h, q = r.range(rad * 0.3, rad), gr = g.createRadialGradient(x, y, 0, x, y, q);
      gr.addColorStop(0, css(...col, a)); gr.addColorStop(1, css(...col, 0)); g.fillStyle = gr; g.fillRect(x - q, y - q, 2 * q, 2 * q);
    }
  }
  const plainTex = (base, amp = 18, n = 9000) => canvasTex(512, 512, (g, w, h, r) => { g.fillStyle = css(...base); g.fillRect(0, 0, w, h); blotch(g, w, h, r, 40, base.map(v => v * 0.8), 120, 0.22); blotch(g, w, h, r, 30, base.map(v => Math.min(255, v * 1.15)), 110, 0.2); speckle(g, w, h, r, n, amp, base); });

  const TEX = {
    bark: () => canvasTex(256, 512, (g, w, h, r) => { g.fillStyle = '#5b4a3a'; g.fillRect(0, 0, w, h); for (let i = 0; i < 900; i++) { const x = r() * w, y = r() * h, v = r.range(35, 125); g.strokeStyle = css(v * 1.05, v * 0.88, v * 0.7, 0.55); g.lineWidth = r.range(1, 5); g.beginPath(); g.moveTo(x, y); g.bezierCurveTo(x + r.range(-8, 8), y + 20, x + r.range(-8, 8), y + 40, x + r.range(-6, 6), y + r.range(40, 100)); g.stroke(); } }),
    brick: (a = [140, 74, 58]) => canvasTex(512, 512, (g, w, h, r) => { g.fillStyle = '#a39a8e'; g.fillRect(0, 0, w, h); const bh = 32, bw = 85.33; for (let y = 0; y < 16; y++) for (let x = -1; x < 7; x++) { const v = r.range(-24, 24); g.fillStyle = css(a[0] + v, a[1] + v * 0.8, a[2] + v * 0.7); g.fillRect(x * bw + (y % 2 ? bw / 2 : 0) + 2, y * bh + 2, bw - 4, bh - 4); } speckle(g, w, h, r, 9000, 40, a); }),
    plank: () => canvasTex(512, 512, (g, w, h, r) => { for (let i = 0; i < 6; i++) { const v = r.range(-14, 14); g.fillStyle = css(150 + v, 112 + v, 74 + v); g.fillRect(0, i * h / 6, w, h / 6 - 2); for (let k = 0; k < 40; k++) { g.strokeStyle = css(90, 62, 38, r.range(0.08, 0.3)); const y = i * h / 6 + r() * h / 6; g.beginPath(); g.moveTo(0, y); g.bezierCurveTo(w / 3, y + r.range(-5, 5), w * 2 / 3, y + r.range(-5, 5), w, y); g.stroke(); } } }),
    cardboard: () => canvasTex(512, 512, (g, w, h, r) => { g.fillStyle = '#b08a5e'; g.fillRect(0, 0, w, h); speckle(g, w, h, r, 9000, 16, [176, 138, 94]); g.strokeStyle = 'rgba(70,48,28,.75)'; g.lineWidth = 3; for (let i = 0; i <= 2; i++) { g.strokeRect(0, i * h / 2, w, 1); g.strokeRect(i * w / 2, 0, 1, h); } for (let i = 0; i < 2; i++) for (let j = 0; j < 2; j++) { const x = i * w / 2, y = j * h / 2; g.fillStyle = 'rgba(214,190,150,.85)'; g.fillRect(x, y + h / 4 - 14, w / 2, 26); g.fillStyle = '#ece8df'; g.fillRect(x + 150, y + 165, 74, 54); g.fillStyle = '#222'; for (let k = 0; k < 16; k++) g.fillRect(x + 157 + k * 3.8, y + 172, r.range(1, 3), 26); g.fillRect(x + 157, y + 204, 48, 4); } }),
    pallet: () => canvasTex(256, 256, (g, w, h) => { g.fillStyle = '#2a2018'; g.fillRect(0, 0, w, h); for (let i = 0; i < 8; i++) { g.fillStyle = i % 2 ? '#a88962' : '#97794f'; g.fillRect(i * w / 8 + 2, 0, w / 8 - 6, h); } }),
    cladding: () => canvasTex(256, 256, (g, w, h) => { for (let i = 0; i < 8; i++) { const gr = g.createLinearGradient(i * 32, 0, i * 32 + 32, 0); gr.addColorStop(0, '#8d959b'); gr.addColorStop(0.15, '#cfd5d8'); gr.addColorStop(0.7, '#bcc3c7'); gr.addColorStop(1, '#848c92'); g.fillStyle = gr; g.fillRect(i * 32, 0, 32, h); } }),
    dock: () => canvasTex(256, 256, (g, w, h) => { g.fillStyle = '#c9cdcf'; g.fillRect(0, 0, w, h); for (let i = 0; i < 8; i++) { g.fillStyle = '#8b9196'; g.fillRect(0, i * 32, w, 3); g.fillStyle = '#e2e5e6'; g.fillRect(0, i * 32 + 3, w, 3); } }),
    block: () => canvasTex(512, 512, (g, w, h, r) => { g.fillStyle = '#9d9a94'; g.fillRect(0, 0, w, h); for (let y = 0; y < 8; y++) for (let x = -1; x < 5; x++) { const v = r.range(-7, 7); g.fillStyle = css(186 + v, 183 + v, 176 + v); g.fillRect(x * 128 + (y % 2 ? 64 : 0) + 2, y * 64 + 2, 124, 60); } speckle(g, w, h, r, 9000, 18, [180, 177, 170]); }),
    fabric: () => canvasTex(128, 128, (g, w, h, r) => { g.fillStyle = '#fff'; g.fillRect(0, 0, w, h); for (let y = 0; y < h; y += 2) for (let x = 0; x < w; x += 2) { const v = r.range(195, 255); g.fillStyle = css(v, v, v); g.fillRect(x, y, 2, 2); } }),
    paver: () => canvasTex(512, 512, (g, w, h, r) => { for (let y = 0; y < 4; y++) for (let x = 0; x < 4; x++) { const v = r.range(-9, 9); g.fillStyle = css(166 + v, 162 + v, 154 + v); g.fillRect(x * 128, y * 128, 128, 128); } blotch(g, w, h, r, 40, [90, 86, 80], 70, 0.18); speckle(g, w, h, r, 14000, 26, [160, 156, 148]); g.strokeStyle = 'rgba(80,76,70,.8)'; g.lineWidth = 2.5; for (let i = 0; i < 5; i++) { g.strokeRect(i * 128, -1, 0, h + 2); g.strokeRect(-1, i * 128, w + 2, 0); } }),
    ceiling: () => canvasTex(512, 512, (g, w, h, r) => { g.fillStyle = '#e9e8e3'; g.fillRect(0, 0, w, h); speckle(g, w, h, r, 8000, 25, [205, 204, 198]); g.strokeStyle = '#b5b5b0'; g.lineWidth = 5; for (let i = 0; i <= 4; i++) { g.strokeRect(i * 128, 0, 0, h); g.strokeRect(0, i * 128, w, 0); } })
  };

  function leafTexture(kind) {
    return canvasTex(256, 256, (g, w, h, r) => {
      g.clearRect(0, 0, w, h);
      if (kind === 'conifer') {
        g.strokeStyle = '#4c3a28'; g.lineWidth = 4; g.beginPath(); g.moveTo(w / 2, h); g.lineTo(w / 2, 8); g.stroke();
        for (let i = 0; i < 15; i++) {
          const y = h - 6 - i * 16, len = (1 - i / 16) * 112 * r.range(0.8, 1.05) + 8;
          for (const s of [-1, 1]) {
            const ex = w / 2 + s * len, ey = y - len * 0.42; g.strokeStyle = '#43372a'; g.lineWidth = 1.5; g.beginPath(); g.moveTo(w / 2, y); g.lineTo(ex, ey); g.stroke();
            for (let k = 0; k < len / 3.4; k++) { const t = k / (len / 3.4), x = w / 2 + s * len * t, yy = y - len * 0.42 * t, v = r.range(-20, 24); g.strokeStyle = css(84 + v, 116 + v, 66 + v * 0.6); g.lineWidth = 1.8; for (const e of [-1, 1]) { g.beginPath(); g.moveTo(x, yy); g.lineTo(x + s * 5, yy + e * r.range(4, 7.5)); g.stroke(); } }
          }
        }
      } else if (kind === 'grass') {
        for (let i = 0; i < 70; i++) { const x = r.range(20, w - 20), v = r.range(-22, 26), hh = r.range(80, 240); g.fillStyle = css(98 + v, 122 + v, 58 + v * 0.5); g.beginPath(); g.moveTo(x - 3, h); g.quadraticCurveTo(x, h - hh * 0.6, x + r.range(-36, 36), h - hh); g.quadraticCurveTo(x + 4, h - hh * 0.5, x + 4, h); g.fill(); }
      } else {
        g.strokeStyle = '#54432f'; g.lineWidth = 3; for (let i = 0; i < 7; i++) { g.beginPath(); g.moveTo(w / 2, h / 2); g.lineTo(r.range(30, w - 30), r.range(30, h - 30)); g.stroke(); }
        for (let i = 0; i < 150; i++) {
          const a = r() * 6.28, q = Math.sqrt(r()) * 108, x = w / 2 + q * Math.cos(a), y = h / 2 + q * Math.sin(a), v = r.range(-24, 30), s = r.range(9, 16);
          g.save(); g.translate(x, y); g.rotate(r() * 6.28); g.fillStyle = css(88 + v, 118 + v, 52 + v * 0.5); g.beginPath(); g.moveTo(-s, 0); g.quadraticCurveTo(0, -s * 0.75, s, 0); g.quadraticCurveTo(0, s * 0.75, -s, 0); g.fill(); g.strokeStyle = css(140 + v, 160 + v, 90, 0.5); g.lineWidth = 0.8; g.beginPath(); g.moveTo(-s, 0); g.lineTo(s, 0); g.stroke(); g.restore();
        }
      }
    }, true, false);
  }

  /* Facade tile: 4 bays by 4 floors, with colour, gloss and night-light maps that line up. */
  function facade(style) {
    const S = 1024, wall = { brick: [138, 78, 62], brick2: [116, 92, 76], stone: [186, 176, 158], plaster: [204, 192, 170], glassy: [58, 68, 76] }[style], q = S / 4, rects = [];
    const rg = makeRng(style.length * 91 + style.charCodeAt(1)), g0 = style === 'glassy';
    for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) rects.push({ x: i * q + (g0 ? 6 : q * 0.24), y: j * q + (g0 ? 8 : q * 0.16), w: g0 ? q - 12 : q * 0.52, h: g0 ? q * 0.78 : q * 0.62, blind: rg() < 0.55 ? rg.range(0.12, 0.8) : 0, lit: rg() < 0.4, v: rg() });
    const map = canvasTex(S, S, (g, w, h, r) => {
      g.fillStyle = css(...wall); g.fillRect(0, 0, w, h);
      if (style.startsWith('brick')) for (let y = 0; y < 128; y++) for (let x = -1; x < 33; x++) { const v = r.range(-20, 20); g.fillStyle = css(wall[0] + v, wall[1] + v * 0.8, wall[2] + v * 0.7); g.fillRect(x * 32 + (y % 2) * 16 + 1, y * 8 + 1, 30, 6.4); }
      else if (style === 'stone') { g.strokeStyle = 'rgba(90,82,70,.4)'; g.lineWidth = 2; for (let y = 0; y < 16; y++) { g.strokeRect(-2, y * 64, w + 4, 64); for (let x = 0; x < 8; x++) g.strokeRect(x * 128 + (y % 2) * 64, y * 64, 0, 64); } }
      blotch(g, w, h, r, 60, wall.map(v => v * 0.7), 130, 0.16); speckle(g, w, h, r, 16000, 18, wall);
      for (const b of rects) {
        if (!g0) { g.fillStyle = 'rgba(0,0,0,.35)'; g.fillRect(b.x - 5, b.y - 5, b.w + 10, b.h + 10); g.fillStyle = css(214, 208, 196); g.fillRect(b.x - 12, b.y + b.h + 2, b.w + 24, 13); g.fillStyle = css(198, 190, 176); g.fillRect(b.x - 8, b.y - 18, b.w + 16, 13); }
        const gr = g.createLinearGradient(0, b.y, 0, b.y + b.h); gr.addColorStop(0, css(70, 88, 100)); gr.addColorStop(1, css(26, 34, 40)); g.fillStyle = gr; g.fillRect(b.x, b.y, b.w, b.h);
        if (b.blind) { g.fillStyle = css(205, 200, 186, 0.8); g.fillRect(b.x, b.y, b.w, b.h * b.blind); g.fillStyle = 'rgba(90,86,78,.35)'; for (let k = 0; k < b.h * b.blind; k += 6) g.fillRect(b.x, b.y + k, b.w, 1.5); }
        g.strokeStyle = g0 ? '#1f262b' : '#e4e0d6'; g.lineWidth = 6; g.strokeRect(b.x, b.y, b.w, b.h); g.fillStyle = g.strokeStyle; g.fillRect(b.x + b.w / 2 - 2.5, b.y, 5, b.h); if (!g0) g.fillRect(b.x, b.y + b.h * 0.45, b.w, 5);
      }
    });
    const rough = canvasTex(S / 2, S / 2, (g, w, h) => { g.fillStyle = 'rgb(0,225,0)'; g.fillRect(0, 0, w, h); for (const b of rects) { g.fillStyle = 'rgb(0,26,90)'; g.fillRect(b.x / 2, (b.y + b.h * b.blind * 0.5) / 2, b.w / 2, b.h * (1 - b.blind * 0.5) / 2); } }, false);
    const glow = canvasTex(S / 2, S / 2, (g, w, h) => { g.fillStyle = '#000'; g.fillRect(0, 0, w, h); for (const b of rects) if (b.lit) { g.fillStyle = b.v < 0.75 ? css(255, 205, 135) : css(215, 230, 255); g.fillRect(b.x / 2 + 2, b.y / 2 + 2, b.w / 2 - 4, b.h / 2 - 4); } });
    return new T.MeshStandardMaterial({ map, roughnessMap: rough, metalnessMap: rough, roughness: 1, metalness: 1, emissiveMap: glow, emissive: 0xffffff, emissiveIntensity: 0, envMapIntensity: 1.1 });
  }

  /* Merges shapes that share a material, with texture coordinates in real metres. */
  class Batch {
    constructor() { this.p = []; this.n = []; this.u = []; this.c = []; this.i = []; }
    geo(g, m, color, uvs) {
      const base = this.p.length / 3, P = g.attributes.position, N = g.attributes.normal, U = g.attributes.uv, nm = new T.Matrix3().getNormalMatrix(m), v = new T.Vector3();
      for (let i = 0; i < P.count; i++) {
        v.fromBufferAttribute(P, i).applyMatrix4(m); this.p.push(v.x, v.y, v.z);
        v.fromBufferAttribute(N, i).applyMatrix3(nm).normalize(); this.n.push(v.x, v.y, v.z);
        const s = uvs ? uvs(i) : [1, 1]; this.u.push(U.getX(i) * s[0], U.getY(i) * s[1]); this.c.push(color.r, color.g, color.b);
      }
      if (g.index) for (let i = 0; i < g.index.count; i++) this.i.push(base + g.index.getX(i)); else for (let i = 0; i < P.count; i++) this.i.push(base + i);
    }
    build(mat, cast = true) {
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.Float32BufferAttribute(this.p, 3)); g.setAttribute('normal', new T.Float32BufferAttribute(this.n, 3));
      g.setAttribute('uv', new T.Float32BufferAttribute(this.u, 2)); g.setAttribute('color', new T.Float32BufferAttribute(this.c, 3)); g.setIndex(this.i);
      const m = new T.Mesh(g, mat); m.castShadow = cast; m.receiveShadow = true; return m;
    }
  }
  const BOX = new T.BoxGeometry(1, 1, 1), CYL = new T.CylinderGeometry(1, 1, 1, 16), CONE = new T.CylinderGeometry(0.72, 1, 1, 9, 1);
  const mtx = (x, y, z, sx, sy, sz, yaw = 0, rx = 0, rz = 0) => new T.Matrix4().compose(new T.Vector3(x, y, z), new T.Quaternion().setFromEuler(new T.Euler(rx, yaw, rz, 'YXZ')), new T.Vector3(sx, sy, sz));
  const between = (a, b, r) => { const d = new T.Vector3().subVectors(b, a), l = d.length(); return new T.Matrix4().compose(a.clone().addScaledVector(d, 0.5), new T.Quaternion().setFromUnitVectors(new T.Vector3(0, 1, 0), d.normalize()), new T.Vector3(r, l, r)); };

  class View {
    constructor(scene, holder) {
      this.S = scene; this.batches = {}; this.mats = {}; this.night = [];
      const r = this.renderer = new T.WebGLRenderer({ antialias: true, powerPreference: 'high-performance', preserveDrawingBuffer: true });
      r.setPixelRatio(Math.min(devicePixelRatio, 1.75)); r.outputEncoding = T.sRGBEncoding; r.toneMapping = T.ACESFilmicToneMapping; r.shadowMap.enabled = true; r.shadowMap.type = T.PCFSoftShadowMap; r.shadowMap.autoUpdate = false;
      holder.appendChild(r.domElement);
      this.scene = new T.Scene(); this.camera = new T.PerspectiveCamera(55, 1, 0.08, 900); this.world = new T.Group(); this.scene.add(this.world);
      this.materials(); this.lights(); this.ground(); this.objects(); this.trees(); this.dress(); this.moversAndRover();
      for (const k in this.batches) this.world.add(this.batches[k].build(this.mats[k], k !== 'glass' && k !== 'lit'));
    }
    mat(k, o) { this.mats[k] = new T.MeshStandardMaterial(Object.assign({ vertexColors: true, roughness: 0.85, metalness: 0 }, o)); }
    materials() {
      const t = TEX, bump = (tex, s) => ({ map: tex, bumpMap: tex, bumpScale: s });
      this.mat('bark', bump(t.bark(), 0.05)); this.mat('plank', Object.assign(bump(t.plank(), 0.01), { roughness: 0.7 })); this.mat('rock', bump(plainTex([128, 124, 114], 45, 16000), 0.05));
      this.mat('concrete', bump(plainTex([178, 174, 166], 22), 0.008)); this.mat('sidewalk', bump(t.paver(), 0.012)); this.mat('plaster', { map: plainTex([226, 223, 214], 6, 4000), roughness: 0.92 });
      this.mat('block', bump(t.block(), 0.01)); this.mat('cladding', Object.assign(bump(t.cladding(), 0.02), { roughness: 0.5, metalness: 0.35 })); this.mat('dock', { map: t.dock(), roughness: 0.5, metalness: 0.2 });
      this.mat('cardboard', { map: t.cardboard(), roughness: 0.9 }); this.mat('wrapped', { map: t.cardboard(), roughness: 0.22, envMapIntensity: 1.2 }); this.mat('pallet', { map: t.pallet(), roughness: 0.95 });
      this.mat('fabric', { map: t.fabric(), roughness: 1 }); this.mat('paint', { roughness: 0.42, metalness: 0.15 }); this.mat('steel', { roughness: 0.38, metalness: 0.75 });
      this.mat('screen', { roughness: 0.12, metalness: 0.1 }); this.mat('glass', { color: 0xffffff, transparent: true, opacity: 0.2, roughness: 0.03, metalness: 0.1, envMapIntensity: 1.8, side: T.DoubleSide, depthWrite: false });
      this.mat('lit', { emissive: 0xfff1d6, emissiveIntensity: 1, roughness: 0.6 }); this.mat('shop', { emissive: 0xffd9a0, emissiveIntensity: 0.25, map: plainTex([190, 170, 145], 30), roughness: 0.9 });
    }
    b(k) { return this.batches[k] || (this.batches[k] = new Batch()); }
    addBox(k, x, y, z, sx, sy, sz, yaw = 0, color = 0xffffff, m = 1.5, rx = 0, rz = 0) {
      const dims = [[sz, sy], [sz, sy], [sx, sz], [sx, sz], [sx, sy], [sx, sy]];
      this.b(k).geo(BOX, mtx(x, y, z, sx, sy, sz, yaw, rx, rz), new T.Color(color).convertSRGBToLinear(), i => { const d = dims[Math.floor(i / 4)]; return m ? [d[0] / m, d[1] / m] : [1, 1]; });
    }
    addCyl(k, x, y0, z, r, h, color = 0xffffff, m = 1.5, geo = CYL) { this.b(k).geo(geo, mtx(x, y0 + h / 2, z, r, h, r), new T.Color(color).convertSRGBToLinear(), () => m ? [6.28 * r / m, h / m] : [1, 1]); }

    lights() {
      const indoor = this.S.indoor;
      this.sun = new T.DirectionalLight(0xffffff, 3); this.sun.castShadow = true;
      const s = this.sun.shadow, e = this.S.half * (indoor ? 1.05 : 1.12); s.mapSize.set(4096, 4096); Object.assign(s.camera, { left: -e, right: e, top: e, bottom: -e, near: 10, far: 260 }); s.bias = -0.0004; s.normalBias = 0.05;
      this.hemi = new T.HemisphereLight(0xffffff, 0x887766, 0.5); this.scene.add(this.sun, this.sun.target, this.hemi);
      this.skyU = { sun: { value: new T.Vector3() }, top: { value: new T.Color() }, low: { value: new T.Color() }, glow: { value: new T.Color() }, cloud: { value: 0.5 }, fog: { value: 0 }, fogC: { value: new T.Color() }, stars: { value: 0 } };
      this.sky = new T.Mesh(new T.SphereGeometry(700, 48, 24), new T.ShaderMaterial({ side: T.BackSide, depthWrite: false, fog: false, uniforms: this.skyU,
        vertexShader: 'varying vec3 v;void main(){v=position;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);}',
        fragmentShader: `varying vec3 v;uniform vec3 sun,top,low,glow,fogC;uniform float cloud,fog,stars;
float h(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453);}
float n(vec2 p){vec2 i=floor(p),f=fract(p);f=f*f*(3.-2.*f);return mix(mix(h(i),h(i+vec2(1,0)),f.x),mix(h(i+vec2(0,1)),h(i+vec2(1,1)),f.x),f.y);}
float fbm(vec2 p){float a=.5,s=0.;for(int i=0;i<6;i++){s+=a*n(p);p=p*2.03+7.;a*=.5;}return s;}
void main(){vec3 d=normalize(v);float y=max(d.y,0.);vec3 c=mix(low,top,pow(y,.45));float s=max(dot(d,sun),0.);
c+=glow*(pow(s,8.)*.25+pow(s,90.)*.6+smoothstep(.9994,.9997,s)*12.);
if(d.y>.01){vec2 p=d.xz/(d.y+.12)*1.4;float f=smoothstep(1.-cloud,1.35-cloud,fbm(p)*1.25);float shade=fbm(p+sun.xz*.25);c=mix(c,mix(glow*.95+low*.25,low*.75,shade),f*smoothstep(.01,.18,d.y)*.9);
c+=stars*step(.9975,h(floor(d.xz/(d.y+.3)*160.)))*(1.-f);}
gl_FragColor=vec4(mix(c,fogC,max(fog,1.-smoothstep(-.02,.06,d.y))),1.);
#include <tonemapping_fragment>
#include <encodings_fragment>
}` }));
      this.scene.add(this.sky); this.scene.fog = new T.FogExp2(0xffffff, 0.001);
      this.pmrem = new T.PMREMGenerator(this.renderer); this.points = [];
      const L = indoor ? [[-21, 2.6, -7, 13, 0.7], [-21, 2.6, 6, 13, 0.6], [2, 7.5, 0, 26, 1.1], [16, 7.5, 0, 26, 1.1], [30, 7.5, 0, 24, 1], [14, 7, 10, 24, 0.8], [14, 7, -10, 24, 0.8]]
        : this.S.id === 'city' ? [[-19, 6.5, 6, 26, 2], [19, 6.5, -6, 26, 2], [6, 6.5, 19, 26, 2], [-6, 6.5, -19, 26, 2], [34, 6.5, 6, 26, 2], [-34, 6.5, -6, 26, 2]]
          : this.S.lamps.filter((_, i) => i % 2 === 0).slice(0, 5).map(l => [l.x, l.y + 3.5, l.z, 18, 1.6]);
      for (const l of L) { const p = new T.PointLight(indoor ? 0xfff4e2 : 0xffc98a, l[4], l[3], 1.6); p.position.set(l[0], l[1], l[2]); p.userData.k = l[4]; this.scene.add(p); this.points.push(p); }
    }
    setConditions(env, time) {
      const P = { day: { el: 48, az: 35, top: [0.10, 0.25, 0.58], low: [0.58, 0.69, 0.80], glow: [1, 0.95, 0.85], sun: 0xffefd6, si: 2.8, hi: 0.55, ex: 0.62, st: 0, lamp: 0 },
        dusk: { el: 9, az: 60, top: [0.10, 0.16, 0.34], low: [0.85, 0.50, 0.32], glow: [1, 0.55, 0.25], sun: 0xffa866, si: 1.9, hi: 0.4, ex: 0.95, st: 0, lamp: 0.7 },
        night: { el: 40, az: -60, top: [0.004, 0.007, 0.018], low: [0.016, 0.022, 0.04], glow: [0.10, 0.12, 0.17], sun: 0x93acd8, si: 0.12, hi: 0.05, ex: 1.15, st: 0.5, lamp: 1 } }[time];
      const wet = env.rain > 0, foggy = Math.max(0, 1 - Math.log10(Math.max(10, env.visM) / 10) / 2.3), dim = 1 - 0.85 * Math.max(wet ? 0.7 : 0, Math.min(1, foggy * 1.4));
      const el = P.el * Math.PI / 180, az = P.az * Math.PI / 180, dir = new T.Vector3(Math.cos(el) * Math.cos(az), Math.sin(el), Math.cos(el) * Math.sin(az)), u = this.skyU;
      const grey = (a, k) => { const m = (a[0] + a[1] + a[2]) / 3; return new T.Color(a[0] + (m - a[0]) * k, a[1] + (m - a[1]) * k, a[2] + (m - a[2]) * k); };
      const k = wet ? 0.8 : foggy; u.sun.value.copy(dir); u.top.value = grey(P.top, k); u.low.value = grey(P.low, k); u.glow.value.setRGB(...P.glow).multiplyScalar(wet ? 0.35 : 1); u.cloud.value = wet ? 0.95 : 0.52; u.stars.value = wet ? 0 : P.st;
      const fc = grey(P.low, Math.max(k, 0.25)).multiplyScalar(wet ? 0.7 : 0.92); u.fogC.value.copy(fc); u.fog.value = Math.min(1, foggy * 1.3);
      this.scene.fog.color.copy(fc); this.scene.fog.density = Math.max(1.98 / Math.max(10, env.visM), wet ? 0.004 : 0.0016) * 0.8;
      this.sun.color.set(P.sun); this.sun.position.copy(dir).multiplyScalar(130); this.renderer.toneMappingExposure = P.ex; this.hemi.intensity = P.hi; this.sun.intensity = P.si * dim;
      this.hemi.color.copy(u.low.value).lerp(new T.Color(1, 1, 1), 0.3); this.hemi.groundColor.setRGB(0.25, 0.22, 0.16);
      let lamp = P.lamp;
      if (this.S.indoor) { // the time buttons act as the light switch: on, half, off
        lamp = { day: 1, dusk: 0.45, night: 0.03 }[time]; this.sun.position.set(14, 120, 22); this.sun.color.set(0xfff6e8); this.sun.intensity = 1.5 * lamp; this.hemi.color.set(0xffffff); this.hemi.groundColor.set(0x9a958c); this.hemi.intensity = 0.75 * lamp + 0.02; this.renderer.toneMappingExposure = 0.74;
        this.scene.fog.color.setRGB(0.55 * lamp, 0.55 * lamp, 0.54 * lamp); this.scene.fog.density = env.visM < 300 ? 1.98 / env.visM * 0.8 : 0;
      }
      this.points.forEach(p => { p.intensity = p.userData.k * lamp; });
      this.mats.lit.emissiveIntensity = 0.05 + 1.6 * lamp; this.mats.shop.emissiveIntensity = 0.12 + 0.3 * lamp; (this.facades || []).forEach(m => { m.emissiveIntensity = lamp * 0.85; });
      if (this.rain) this.rain.visible = wet && !this.S.indoor;
      if (this.groundMat) { this.groundMat.roughness = wet ? 0.42 : this.S.indoor ? 0.75 : 0.95; this.groundMat.color.setScalar(wet && !this.S.indoor ? 0.62 : 1); }
      const envScene = new T.Scene(), sky = new T.Mesh(this.sky.geometry, this.sky.material);
      if (this.S.indoor) { const m = c => new T.MeshBasicMaterial({ color: new T.Color(c, c, c * 0.96), side: T.BackSide }); envScene.add(new T.Mesh(new T.BoxGeometry(40, 9, 30), m(0.42 * lamp + 0.004))); for (let i = -2; i < 3; i++) for (let j = -1; j < 2; j++) { const q = new T.Mesh(new T.BoxGeometry(2.4, 0.1, 1), new T.MeshBasicMaterial({ color: new T.Color(5 * lamp, 5 * lamp, 4.7 * lamp) })); q.position.set(i * 7, 4.3, j * 8); envScene.add(q); } } else envScene.add(sky);
      const te = this.renderer.toneMapping; this.renderer.toneMapping = T.NoToneMapping;
      const rt = this.pmrem.fromScene(envScene, 0.02, 0.1, 1000); this.renderer.toneMapping = te; if (this.envRt) this.envRt.dispose(); this.envRt = rt; this.scene.environment = rt.texture;
      this.sky.visible = !this.S.indoor; this.scene.background = this.S.indoor ? new T.Color(0x14171a) : null; this.shadowsDirty = true;
    }

    ground() {
      const S = this.S, H = S.half + 5, N = 4096, k = N / (2 * H), P = v => (v + H) * k, rough = S.indoor ? 0.75 : 0.95;
      const line = (g, pts, w, close = true) => { g.lineWidth = w * k; g.lineJoin = g.lineCap = 'round'; g.beginPath(); pts.forEach((p, i) => i ? g.lineTo(P(p[0]), P(p[1])) : g.moveTo(P(p[0]), P(p[1]))); if (close) g.closePath(); g.stroke(); };
      const rect = (g, x0, z0, x1, z1) => g.fillRect(P(x0), P(z0), (x1 - x0) * k, (z1 - z0) * k);
      const tex = canvasTex(N, N, (g, w, h, r) => {
        if (S.id === 'forest') {
          g.fillStyle = '#5a4a33'; g.fillRect(0, 0, w, h); blotch(g, w, h, r, 260, [58, 68, 34], 300, 0.55); blotch(g, w, h, r, 180, [92, 70, 42], 240, 0.45);
          for (let i = 0; i < 130000; i++) { const c = r.pick([[122, 88, 50], [88, 62, 36], [146, 108, 60], [72, 78, 40], [100, 52, 30], [62, 48, 34]]); g.save(); g.translate(r() * w, r() * h); g.rotate(r() * 6.28); g.fillStyle = css(...c, r.range(0.4, 0.95)); g.fillRect(-4, -1.4, r.range(3, 9), r.range(1.5, 4)); g.restore(); }
          for (const [a, wd] of [['rgba(108,88,62,.30)', 2.2], ['rgba(122,101,73,.45)', 1.6], ['rgba(136,114,84,.6)', 1.0]]) { g.strokeStyle = a; line(g, S.path, wd); }
          for (let i = 0; i < 26000; i++) { const p = r.pick(S.trail), v = r.range(-26, 26); g.fillStyle = css(128 + v, 110 + v, 84 + v, 0.7); g.fillRect(P(p[0] + r.normal() * 1.2), P(p[1] + r.normal() * 1.2), 3, 3); }
        } else if (S.id === 'park') {
          g.fillStyle = '#5f7a34'; g.fillRect(0, 0, w, h); blotch(g, w, h, r, 300, [84, 110, 44], 260, 0.4); blotch(g, w, h, r, 200, [120, 122, 62], 170, 0.28); blotch(g, w, h, r, 120, [58, 82, 34], 220, 0.4);
          for (let i = 0; i < 260000; i++) { const v = r.range(-26, 30); g.fillStyle = css(94 + v, 122 + v, 50 + v * 0.5, 0.5); g.fillRect(r() * w, r() * h, 1.6, r.range(3, 8)); }
          const o = S.pond; g.save(); g.translate(P(o.x), P(o.z)); g.scale(o.rx * k, o.rz * k); const gr = g.createRadialGradient(0, 0, 0.8, 0, 0, 1.25); gr.addColorStop(0, '#4a4330'); gr.addColorStop(0.75, '#6b5d42'); gr.addColorStop(1, 'rgba(107,93,66,0)'); g.fillStyle = gr; g.fillRect(-1.3, -1.3, 2.6, 2.6); g.restore();
          for (const [p, wd] of [[S.path, 3], [S.cross.slice(0, 6), 2.2]]) { const cl = p === S.path; g.strokeStyle = '#77715f'; line(g, p, wd + 0.24, cl); g.strokeStyle = '#a89f8b'; line(g, p, wd, cl); }
          for (let i = 0; i < 90000; i++) { const s = r.pick([S.trail, S.cross]), p = s === S.trail ? s[Math.floor(r() * 40)] : s[Math.floor(r() * 6)], q = s === S.trail ? s[(s.indexOf(p) + 1) % 40] : s[Math.min(5, s.indexOf(p) + 1)], t = r(), v = r.range(-34, 26), rr = s === S.trail ? 1.4 : 1; const ang = r() * 6.28, d = Math.sqrt(r()) * rr; g.fillStyle = css(166 + v, 156 + v, 136 + v, 0.7); g.fillRect(P(p[0] + (q[0] - p[0]) * t + d * Math.cos(ang)), P(p[1] + (q[1] - p[1]) * t + d * Math.sin(ang)), 2, 2); }
        } else if (S.id === 'city') {
          g.fillStyle = '#4b4b4c'; g.fillRect(0, 0, w, h); blotch(g, w, h, r, 300, [38, 38, 40], 170, 0.3); blotch(g, w, h, r, 160, [96, 94, 90], 150, 0.16); speckle(g, w, h, r, 300000, 38, [92, 91, 90], 2.6);
          for (const s of [-1, 1]) for (const o of [1.1, 2.8]) { g.strokeStyle = 'rgba(28,28,30,.22)'; line(g, [[-60, s * o], [60, s * o]], 0.5, false); line(g, [[s * o, -60], [s * o, 60]], 0.5, false); }
          for (let i = 0; i < 50; i++) { let x = r.range(-55, 55), z = r.range(-6, 6); if (i % 2) [x, z] = [z, x]; g.strokeStyle = 'rgba(20,20,22,.75)'; g.lineWidth = 2.4; g.beginPath(); g.moveTo(P(x), P(z)); for (let j = 0; j < 9; j++) { x += r.range(-0.5, 0.5); z += r.range(-0.5, 0.5); g.lineTo(P(x), P(z)); } g.stroke(); }
          for (let i = 0; i < 9; i++) { let x = r.range(-50, 50), z = r.range(-5, 5); if (i % 2) [x, z] = [z, x]; g.fillStyle = 'rgba(48,48,50,.8)'; rect(g, x, z, x + r.range(1, 3), z + r.range(0.8, 2)); }
          g.fillStyle = 'rgba(232,230,222,.88)';
          for (const s of [-1, 1]) for (let q = 12.5; q < 58; q += 3) { if (Math.abs(q - 40) < 3) continue; g.fillStyle = 'rgba(222,186,80,.88)'; for (const o of [-0.09, 0.09]) { rect(g, s > 0 ? q : -q - 3, o - 0.04, s > 0 ? q + 3 : -q, o + 0.04); rect(g, o - 0.04, s > 0 ? q : -q - 3, o + 0.04, s > 0 ? q + 3 : -q); } }
          g.fillStyle = 'rgba(232,230,222,.86)';
          for (const c of [8.3, -8.3, 40, -40]) for (let i = -5.5; i < 5.6; i += 1.1) { rect(g, c - 1.3, i - 0.27, c + 1.3, i + 0.27); rect(g, i - 0.27, c - 1.3, i + 0.27, c + 1.3); }
          rect(g, -10.7, 0.3, -10.3, 3.8); rect(g, 10.3, -3.8, 10.7, -0.3); rect(g, -3.8, -10.7, -0.3, -10.3); rect(g, 0.3, 10.3, 3.8, 10.7);
          for (const [x, z] of [[2, 14], [-18, -1], [25, 2.4], [-2.6, -27], [3, 33]]) { g.fillStyle = '#353537'; g.beginPath(); g.arc(P(x), P(z), 0.36 * k, 0, 7); g.fill(); g.strokeStyle = '#67676a'; g.lineWidth = 3; g.stroke(); }
        } else {
          g.fillStyle = '#17191b'; g.fillRect(0, 0, w, h); g.fillStyle = '#8f8d88'; rect(g, -8, -16, 34, 16); g.save(); g.beginPath(); g.rect(P(-8), P(-16), 42 * k, 32 * k); g.clip();
          blotch(g, w, h, r, 420, [120, 118, 112], 260, 0.3); blotch(g, w, h, r, 260, [168, 166, 160], 200, 0.24); speckle(g, w, h, r, 220000, 20, [145, 143, 138], 2);
          g.strokeStyle = 'rgba(60,60,58,.55)'; g.lineWidth = 2; for (let x = -8; x < 34; x += 6) { g.beginPath(); g.moveTo(P(x), 0); g.lineTo(P(x), h); g.stroke(); } for (let z = -16; z < 16; z += 5.33) { g.beginPath(); g.moveTo(0, P(z)); g.lineTo(w, P(z)); g.stroke(); }
          for (let i = 0; i < 60; i++) { g.strokeStyle = 'rgba(40,40,40,.16)'; g.lineWidth = 8; const x = r.range(-5, 28), z = r.range(-4, 4); g.beginPath(); g.moveTo(P(x), P(z)); g.quadraticCurveTo(P(x + 3), P(z), P(x + 5), P(z + r.range(-2, 2))); g.stroke(); }
          g.fillStyle = 'rgba(226,178,40,.88)'; for (const z of [-3.9, 3.9]) rect(g, -4, z - 0.05, 29, z + 0.05); for (const z of [-7.7, 7.7, -12.2, 12.2]) rect(g, -1, z - 0.05, 29, z + 0.05); for (let i = 0; i < 9; i++) rect(g, 28.8 + 0.0, -14 + i * 3.4, 28.9, -12.2 + i * 3.4); g.restore();
          for (let x = -34; x < -8; x += 0.5) for (let z = -14; z < 14; z += 0.5) { const v = r.range(-5, 5) + ((x * 2 + z * 2) % 2 ? 4 : -4); g.fillStyle = css(92 + v, 98 + v, 106 + v); rect(g, x, z, x + 0.5, z + 0.5); }
          g.save(); g.beginPath(); g.rect(P(-34), P(-14), 26 * k, 28 * k); g.clip(); speckle(g, w, h, r, 420000, 26, [95, 100, 108], 2.4); g.restore();
          for (let z = 1.8; z < 14; z += 0.2) { const v = r.range(-12, 12); g.fillStyle = css(164 + v, 128 + v, 88 + v); rect(g, -14, z, -8, z + 0.19); }
        }
      }, true, false);
      tex.anisotropy = 16; tex.flipY = false;
      const seg = S.flat ? 1 : 400, geo = new T.PlaneGeometry(2 * H, 2 * H, seg, seg); geo.rotateX(-Math.PI / 2); const p = geo.attributes.position, uv = geo.attributes.uv;
      for (let i = 0; i < p.count; i++) { const x = p.getX(i), z = p.getZ(i); let y = S.ground(x, z); if (S.pond) { const q = Math.hypot((x - S.pond.x) / S.pond.rx, (z - S.pond.z) / S.pond.rz); if (q < 1) y -= Math.min(0.8, (1 - q) * 2.5); } p.setY(i, y); uv.setXY(i, (x + H) / (2 * H), (z + H) / (2 * H)); }
      geo.computeVertexNormals();
      this.groundMat = new T.MeshStandardMaterial({ map: tex, roughness: rough, bumpMap: tex, bumpScale: S.indoor ? 0.004 : S.id === 'city' ? 0.012 : 0.05 }); const kind = S.id, detail = canvasTex(512, 512, (g, w, h, r) => { // fine detail for close views, tiled
        g.fillStyle = '#808080'; g.fillRect(0, 0, w, h); const n = kind === 'park' ? 26000 : 20000;
        for (let i = 0; i < n; i++) { const v = r.range(50, 205); g.fillStyle = css(v, v, v, 0.5); const x = r() * w, y = r() * h; if (kind === 'park') { g.save(); g.translate(x, y); g.rotate(r.range(-0.7, 0.7)); g.fillRect(0, 0, 2, r.range(6, 18)); g.restore(); } else if (kind === 'forest') { g.save(); g.translate(x, y); g.rotate(r() * 6.28); g.beginPath(); g.ellipse(0, 0, r.range(2, 9), r.range(1, 4), 0, 0, 7); g.fill(); g.restore(); } else g.fillRect(x, y, r.range(1, 3), r.range(1, 3)); }
      }, false);
      this.groundMat.onBeforeCompile = q => { q.uniforms.dMap = { value: detail }; q.fragmentShader = 'uniform sampler2D dMap;\n' + q.fragmentShader.replace('#include <map_fragment>', `#include <map_fragment>
vec3 dt=texture2D(dMap,vUv*${(2 * H / { forest: 1.9, park: 1.5, city: 1.3, office: 2 }[kind]).toFixed(1)}).rgb*texture2D(dMap,vUv*${(2 * H / 7.3).toFixed(1)}).rgb*4.;diffuseColor.rgb*=mix(vec3(1.),dt,${{ forest: 0.75, park: 0.6, city: 0.3, office: 0.12 }[kind]});`); };
      const m = new T.Mesh(geo, this.groundMat); m.receiveShadow = true; this.world.add(m);
      if (S.pond) {
        const nt = canvasTex(256, 256, (g, w, h) => { const im = g.createImageData(w, h); for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { let dx = 0, dy = 0; for (const [a, b, q] of [[1, 2, 0.5], [3, -1, 0.35], [-2, 5, 0.25], [6, 4, 0.16], [-7, 3, 0.12]]) { const c = Math.cos((a * x + b * y) / w * 6.2832 + a * 1.7) * q; dx += a * c; dy += b * c; } const o = (y * w + x) * 4; im.data[o] = 128 + dx * 9; im.data[o + 1] = 128 + dy * 9; im.data[o + 2] = 250; im.data[o + 3] = 255; } g.putImageData(im, 0, 0); }, false);
        nt.repeat.set(5, 4); this.waterN = nt; const wg = new T.CircleGeometry(1, 64); wg.rotateX(-Math.PI / 2); this.water = new T.Mesh(wg, new T.MeshStandardMaterial({ color: 0x20352f, roughness: 0.06, metalness: 0.15, normalMap: nt, normalScale: new T.Vector2(0.22, 0.22), transparent: true, opacity: 0.9, envMapIntensity: 1.3 })); this.water.scale.set(S.pond.rx * 1.02, 1, S.pond.rz * 1.02); this.water.position.set(S.pond.x, -0.35, S.pond.z); this.water.receiveShadow = true; this.world.add(this.water);
      }
      if (!S.indoor) { const far = new T.Mesh(new T.RingGeometry(H * 0.98, 600, 48).rotateX(-Math.PI / 2), new T.MeshStandardMaterial({ color: new T.Color({ forest: 0x3f3823, park: 0x56682f, city: 0x4a4a4b }[S.id]).convertSRGBToLinear(), roughness: 1 })); far.position.y = -1.2; this.world.add(far); }
    }

    objects() {
      const C = { white: 0xeeebe2, dark: 0x26282b, red: 0xa82a22, blue: 0x2f5f96, yellow: 0xe2b21f, rackblue: 0x1f4a86, rackorange: 0xd9661f, desk: 0xd8c3a0, paper: 0xf4f2ec, screenfab: 0x5f7486, hvac: 0xa9adb0, bin: 0x2f3a33, pole: 0x33373a, steel: 0xb9bdc0, pier: 0xcfc6b6 };
      const M = { log: 'bark', stump: 'bark', deck: 'plank', white: 'paint', dark: 'paint', red: 'paint', blue: 'paint', yellow: 'paint', rackblue: 'paint', rackorange: 'paint', desk: 'plank', paper: 'paint', screenfab: 'fabric', hvac: 'cladding', bin: 'paint', pole: 'paint', pier: 'concrete' };
      const rock = new T.IcosahedronGeometry(1, 3), rp = rock.attributes.position;
      for (let i = 0; i < rp.count; i++) { const x = rp.getX(i), y = rp.getY(i), z = rp.getZ(i), q = 1 - 0.16 * Math.abs(Math.sin(x * 3.1 + y * 2.3) * Math.cos(z * 2.7 - y * 1.9)) - 0.05 * Math.abs(Math.sin(x * 9 + z * 7)); rp.setXYZ(i, x * q, y * q, z * q); } rock.computeVertexNormals();
      this.S.objs.forEach((o, i) => {
        if (!o.look) return;
        if (o.look === 'rock') { this.b('rock').geo(rock, mtx(o.x, o.y, o.z, o.rx, o.ry, o.rz, i), new T.Color(0.8 + (i % 5) * 0.05, 0.8 + (i % 5) * 0.05, 0.78), () => [2, 2]); return; }
        const k = M[o.look] || o.look, col = o.mat === 'fabric' && C[o.look] ? C[o.look] : C[o.look] || 0xffffff, key = o.mat === 'fabric' ? 'fabric' : k;
        const m = { cardboard: 1.1, wrapped: 1.1, pallet: 1.15, sidewalk: 3, block: 1.6, plaster: 3, cladding: 1.6, dock: 1.8, concrete: 3, plank: 1.2, bark: 0.9 }[key] || 0;
        if (o.k === 'box') this.addBox(key, o.x, o.y, o.z, o.sx, o.sy, o.sz, o.yaw, col, m); else if (o.k === 'cyl') this.addCyl(key, o.x, o.y0, o.z, o.r, o.h, col, m);
      });
    }

    trees() {
      const S = this.S, kinds = ['conifer', 'broadleaf', 'bush'], cardMat = {}, V = 5; this.leafMats = [];
      for (const k of ['conifer', 'broadleaf', 'grass']) { const map = leafTexture(k); cardMat[k] = new T.MeshStandardMaterial({ map, alphaTest: 0.42, side: T.DoubleSide, roughness: 0.8, envMapIntensity: 0.5 }); cardMat[k].userData.depth = new T.MeshDepthMaterial({ depthPacking: T.RGBADepthPacking, map, alphaTest: 0.42 }); this.sway(cardMat[k], k === 'grass' ? 0.05 : 0.035); }
      cardMat.bush = cardMat.broadleaf;
      // Unit-sized prototypes: trunk height 1, canopy radius 1. Leaf normals point outward for soft shading.
      const proto = (kind, v) => {
        const r = makeRng(kind.length * 100 + v), L = new Batch(), W = new Batch(), white = new T.Color(1, 1, 1);
        const card = (x, y, z, sx, sy, yaw, rx, rz, nx, ny, nz, cv) => {
          const g = L, base = g.p.length / 3, m = mtx(x, y, z, 1, 1, 1, yaw, rx, rz), q = new T.Vector3(); const l = Math.hypot(nx, ny, nz) || 1;
          for (const [a, b] of [[-0.5, kind === 'conifer' ? 0 : -0.5], [0.5, kind === 'conifer' ? 0 : -0.5], [0.5, kind === 'conifer' ? 1 : 0.5], [-0.5, kind === 'conifer' ? 1 : 0.5]]) { q.set(a * sx, b * sy, 0).applyMatrix4(m); g.p.push(q.x, q.y, q.z); g.n.push(nx / l, ny / l, nz / l); g.u.push(a + 0.5, kind === 'conifer' ? b : b + 0.5); g.c.push(cv, cv, cv); }
          g.i.push(base, base + 1, base + 2, base, base + 2, base + 3);
        };
        if (kind === 'conifer') for (let i = 0; i < 330; i++) { // units: metres for a 16 m tree with 2.6 m radius
          const t = Math.pow(i / 330, 0.85), y = 2.6 + t * 13.1, R = (1 - t) * 2.6 + 0.25, a = i * 2.4 + r.range(-0.3, 0.3), len = R * r.range(0.8, 1.1);
          card(0.05 * Math.cos(a), y, -0.05 * Math.sin(a), len * 0.85, len * 1.05, a - Math.PI / 2, 0, 0, Math.cos(a), 0.7, -Math.sin(a), 0.6 + 0.4 * t + r.range(-0.12, 0.12));
          // lay the card outward and slightly down
          const s = L.p.length - 12, ca = Math.cos(a), sa = -Math.sin(a), droop = -0.28 + 0.5 * t; for (let j = 0; j < 4; j++) { const u = j === 1 || j === 2 ? 0.5 : -0.5, f = j > 1 ? 1 : 0; const w = u * len * 0.62, tw = 0.75 * Math.sin(i * 5.3); L.p[s + j * 3] = ca * f * len - sa * w * Math.cos(tw); L.p[s + j * 3 + 1] = y + f * len * droop - f * f * len * 0.12 + w * Math.sin(tw); L.p[s + j * 3 + 2] = sa * f * len + ca * w * Math.cos(tw); }
        } else {
          const bush = kind === 'bush', n = bush ? 42 : 210, R = bush ? 1 : 3.4, H = bush ? 0.8 : 4.5, cy = bush ? 0.72 : 9.5;
          const clumps = Array.from({ length: bush ? 5 : 13 }, () => { const a = r() * 6.28, e = Math.asin(r.range(-0.75, 1)), q = r.range(0.45, 0.74); return [Math.cos(a) * Math.cos(e) * R * q, Math.sin(e) * H * q, Math.sin(a) * Math.cos(e) * R * q]; });
          for (let i = 0; i < n; i++) {
            const c = clumps[i % clumps.length], a = r() * 6.28, e = Math.asin(r.range(-1, 1)), q = R * 0.38 * Math.cbrt(r.range(0.2, 1)), x = c[0] + q * Math.cos(a) * Math.cos(e), y = c[1] + q * Math.sin(e), z = c[2] + q * Math.sin(a) * Math.cos(e), s = bush ? r.range(0.5, 0.8) : r.range(1.15, 1.9);
            const depth = Math.min(1, Math.hypot(x / R, y / H, z / R)); card(x, y + cy, z, s, s, r() * 6.28, r.range(-1.2, 1.2), r() * 6.28, x / R + 0.01, y / H + 0.45, z / R, 0.42 + 0.58 * depth + r.range(-0.08, 0.08));
          }
          if (!bush) for (const c of clumps) W.geo(CONE, between(new T.Vector3(0, r.range(4.8, 7.4), 0), new T.Vector3(c[0], c[1] + cy, c[2]), 0.075), white, () => [1, 3]);
        }
        if (kind !== 'bush') { const h = kind === 'conifer' ? 15.2 : 9.6; W.geo(CONE, mtx(0, h * 0.25, 0, 0.2, h * 0.5, 0.2), white, () => [1.4, h / 2]); W.geo(CONE, mtx(0, h * 0.745, 0, 0.144, h * 0.5, 0.144), white, () => [1.4, h / 2]); W.geo(CONE, mtx(0, 0.2, 0, 0.29, 0.5, 0.29), white, () => [1.4, 0.4]); }
        return { L, W };
      };
      const ref = { conifer: [16, 2.6], broadleaf: [14, 3.4], bush: [1.5, 1] }, col = new T.Color(), m4 = new T.Matrix4();
      for (const kind of kinds) for (let v = 0; v < V; v++) {
        const list = S.trees.concat(S.backdrop || []).filter((t, i) => t.type === kind && t.seed % V === v); if (!list.length) continue;
        const { L, W } = proto(kind, v), lm = cardMat[kind].clone(); lm.vertexColors = true; this.sway(lm, 0.035); const lMesh = L.build(lm), inst = new T.InstancedMesh(lMesh.geometry, lm, list.length); inst.customDepthMaterial = cardMat[kind].userData.depth;
        const wood = W.p.length ? new T.InstancedMesh(W.build(this.mats.bark).geometry, this.mats.bark, list.length) : null;
        list.forEach((t, i) => {
          const sy = t.h / ref[kind][0], sr = t.R / ref[kind][1]; inst.setMatrixAt(i, m4.copy(mtx(t.x, t.y, t.z, sr, sy, sr, t.rot)));
          kind === 'conifer' ? col.setHSL(0.25 + 0.06 * t.tint, 0.16, 0.72 + 0.16 * t.tint) : col.setHSL(0.17 + 0.1 * t.tint, 0.5, 0.52 + 0.14 * t.tint); inst.setColorAt(i, col);
          if (wood) { const tr = t.r / 0.2; wood.setMatrixAt(i, m4.copy(mtx(t.x, t.y, t.z, kind === 'broadleaf' ? Math.min(sr, tr) * 0.4 + tr * 0.6 : tr, sy, kind === 'broadleaf' ? Math.min(sr, tr) * 0.4 + tr * 0.6 : tr, t.rot))); col.setScalar(0.75 + 0.25 * t.tint); wood.setColorAt(i, col); }
        });
        for (const q of [inst, wood]) if (q) { q.castShadow = q.receiveShadow = true; q.frustumCulled = false; this.world.add(q); }
      }
      if (S.tufts.length) {
        const g = new Batch(); for (let i = 0; i < 3; i++) { const a = i * Math.PI / 3, c = Math.cos(a) * 0.6, s = Math.sin(a) * 0.6, b = g.p.length / 3; g.p.push(-c, 0, -s, c, 0, s, c, 1, s, -c, 1, -s); for (let j = 0; j < 4; j++) { g.n.push(0, 1, 0); g.c.push(1, 1, 1); } g.u.push(0, 0, 1, 0, 1, 1, 0, 1); g.i.push(b, b + 1, b + 2, b, b + 2, b + 3); }
        const inst = new T.InstancedMesh(g.build(cardMat.grass).geometry, cardMat.grass, S.tufts.length); S.tufts.forEach((t, i) => { inst.setMatrixAt(i, m4.copy(mtx(t[0], S.ground(t[0], t[1]) - 0.03, t[1], t[2] * 1.1 + 0.1, t[2], t[2] * 1.1 + 0.1, i))); inst.setColorAt(i, col.setHSL(0.15 + (i % 13) * 0.008, 0.3, 0.66 + (i % 7) * 0.03)); }); inst.receiveShadow = true; inst.frustumCulled = false; this.world.add(inst);
      }
    }
    sway(mat, amp) {
      mat.onBeforeCompile = s => { s.uniforms.uT = this.uT || (this.uT = { value: 0 }); s.vertexShader = 'uniform float uT;\n' + s.vertexShader.replace('#include <begin_vertex>', `#include <begin_vertex>
#ifdef USE_INSTANCING
float ph=instanceMatrix[3].x*.7+instanceMatrix[3].z*.5+position.x*.8;transformed.xz+=vec2(sin(uT*1.3+ph),cos(uT*1.1+ph))*${amp.toFixed(3)}*min(1.,position.y*.3);
#endif`);
        s.fragmentShader = s.fragmentShader.replace('#include <normal_fragment_begin>', '#include <normal_fragment_begin>\nnormal=normalize(vNormal);'); };
    }

    carModel(color, van) {
      const g = new T.Group(), paint = new T.MeshPhysicalMaterial({ color: new T.Color(color).convertSRGBToLinear(), roughness: 0.35, metalness: 0.35, clearcoat: 1, clearcoatRoughness: 0.06 }), glass = this.carGlass || (this.carGlass = new T.MeshStandardMaterial({ color: 0x0b0f12, roughness: 0.05, metalness: 0.5, envMapIntensity: 1.4 })), dark = this.carDark || (this.carDark = new T.MeshStandardMaterial({ color: 0x0c0c0d, roughness: 0.85 }));
      const ext = (pts, w, m, bev = 0.07) => { const s = new T.Shape(); pts.forEach((p, i) => i ? s.lineTo(p[0], p[1]) : s.moveTo(p[0], p[1])); const e = new T.ExtrudeGeometry(s, { depth: w - 2 * bev, bevelEnabled: true, bevelThickness: bev, bevelSize: bev, bevelSegments: 3, curveSegments: 6 }); e.translate(0, 0, -(w - 2 * bev) / 2); const q = new T.Mesh(e, m); q.castShadow = true; q.receiveShadow = true; g.add(q); return q; };
      if (van) { ext([[-2.1, 0.38], [2.1, 0.38], [2.12, 0.85], [1.75, 1.05], [1.15, 1.82], [-2.1, 1.86]], 1.8, paint); ext([[1.62, 1.08], [1.14, 1.68], [0.5, 1.68], [0.5, 1.08]], 1.83, glass, 0.02); ext([[1.79, 1.08], [1.2, 1.76], [1.1, 1.74], [1.6, 1.06]], 1.62, glass, 0.03); }
      else { ext([[-2.12, 0.4], [2.1, 0.36], [2.14, 0.6], [1.95, 0.76], [0.95, 0.9], [-1.85, 0.93], [-2.12, 0.82]], 1.8, paint); ext([[0.95, 0.9], [0.2, 1.36], [-0.95, 1.38], [-1.7, 0.92]], 1.52, glass, 0.06); ext([[0.12, 1.38], [-0.9, 1.4], [-0.86, 1.43], [0.06, 1.42]], 1.36, paint, 0.03); for (const z of [-0.79, 0.79]) { const p = new T.Mesh(BOX, paint); p.scale.set(0.09, 0.52, 0.03); p.position.set(-0.32, 1.12, z * 0.985); g.add(p); } }
      const wg = this.wheelG || (this.wheelG = new T.CylinderGeometry(0.33, 0.33, 0.22, 24).rotateX(Math.PI / 2)), rg = this.rimG || (this.rimG = new T.CylinderGeometry(0.21, 0.21, 0.235, 10).rotateX(Math.PI / 2)), rim = this.rimM || (this.rimM = new T.MeshStandardMaterial({ color: 0x9a9da0, roughness: 0.3, metalness: 0.9 }));
      g.userData.wheels = []; for (const x of [-1.32, 1.35]) for (const z of [-0.82, 0.82]) { const w = new T.Mesh(wg, dark), r = new T.Mesh(rg, rim); w.position.set(x, 0.33, z); w.add(r); w.castShadow = true; g.add(w); g.userData.wheels.push(w); }
      const light = (x, y, z, c, e) => { const m = new T.Mesh(BOX, new T.MeshStandardMaterial({ color: c, emissive: c, emissiveIntensity: e, roughness: 0.2 })); m.scale.set(0.05, 0.13, 0.36); m.position.set(x, y, z); g.add(m); };
      for (const z of [-0.62, 0.62]) { light(van ? 2.17 : 2.1, van ? 0.78 : 0.68, z, 0xfff3d8, 0.5); light(van ? -2.17 : -2.18, van ? 1.0 : 0.74, z, 0xa01212, 0.4); }
      const pl = new T.Mesh(BOX, rim); pl.scale.set(0.03, 0.11, 0.5); pl.position.set(-2.2, 0.52, 0); g.add(pl); return g;
    }
    personModel(m) {
      const g = new T.Group(), M = c => new T.MeshStandardMaterial({ color: new T.Color(c).convertSRGBToLinear(), roughness: 0.9 }), i = this.S.movers.indexOf(m), skin = M([0xc99574, 0x8d5a3b, 0xe0b092, 0x6d452d][i % 4]), top = M(m.color), leg = M([0x2a3245, 0x3b3833, 0x1f2124][i % 3]), hair = M([0x2a1c12, 0x15110e, 0x6b4a28][i % 3]);
      const lathe = (pts, mat, sx = 1, sz = 1) => { const q = new T.Mesh(new T.LatheGeometry(pts.map(p => new T.Vector2(p[0], p[1])), 14), mat); q.scale.set(sx, 1, sz); q.castShadow = true; return q; };
      const torso = lathe([[0, 0], [0.165, 0.01], [0.16, 0.16], [0.185, 0.36], [0.2, 0.47], [0.13, 0.56], [0.06, 0.6], [0, 0.6]], top, 0.72, 1.08); torso.position.y = 0.87; g.add(torso);
      if (m.vest) for (const y of [1.08, 1.22]) { const s = lathe([[0.186, 0], [0.19, 0.045]], this.reflect || (this.reflect = new T.MeshStandardMaterial({ color: 0xe8ecee, emissive: 0x889090, roughness: 0.3, side: T.DoubleSide })), 0.75, 1.1); s.position.y = y; g.add(s); }
      const neck = lathe([[0.052, 0], [0.05, 0.1]], skin); neck.position.y = 1.44; g.add(neck); const head = new T.Mesh(new T.SphereGeometry(0.105, 20, 16), skin); head.scale.set(1, 1.22, 0.86); head.position.y = 1.6; head.castShadow = true; g.add(head);
      const hr = new T.Mesh(new T.SphereGeometry(0.113, 20, 12, 0, 6.3, 0, 1.75), m.vest ? M(0xf2c21c) : hair); hr.scale.set(1.02, 1.2, 0.92); hr.position.set(-0.012, 1.62, 0); hr.rotation.z = m.vest ? 0 : 0.35; g.add(hr);
      const limb = (z, y, l1, l2, r, a, b, foot) => { const p = new T.Group(); p.position.set(0, y, z); const u = lathe([[0, 0], [r, -0.01], [r * 0.82, -l1], [0, -l1 - 0.02]].reverse(), a); p.add(u); const k = new T.Group(); k.position.y = -l1; const lo = lathe([[0, 0.02], [r * 0.82, 0], [r * 0.55, -l2], [0, -l2]].reverse(), b); k.add(lo); const f = new T.Mesh(foot ? BOX : new T.SphereGeometry(0.042, 10, 8), foot ? hair : skin); if (foot) { f.scale.set(0.25, 0.08, 0.095); f.position.set(0.05, -l2 - 0.02, 0); } else f.position.y = -l2 - 0.03; f.castShadow = true; k.add(f); p.add(k); g.add(p); return [p, k]; };
      g.userData.limbs = [limb(-0.09, 0.9, 0.43, 0.41, 0.085, leg, leg, true), limb(0.09, 0.9, 0.43, 0.41, 0.085, leg, leg, true), limb(-0.235, 1.4, 0.29, 0.25, 0.05, top, top), limb(0.235, 1.4, 0.29, 0.25, 0.05, top, top)]; return g;
    }
    forkliftModel() {
      const g = new T.Group(), add = (x, y, z, sx, sy, sz, c, me = 0.1, rz = 0) => { const m = new T.Mesh(BOX, new T.MeshStandardMaterial({ color: new T.Color(c).convertSRGBToLinear(), roughness: 0.45, metalness: me })); m.position.set(x, y, z); m.scale.set(sx, sy, sz); m.rotation.z = rz; m.castShadow = m.receiveShadow = true; g.add(m); };
      add(-0.35, 0.55, 0, 1.6, 0.5, 1.05, 0xe0a21b); add(-0.95, 0.85, 0, 0.5, 0.65, 1.05, 0x2a2c2e); add(-0.45, 0.9, 0, 0.5, 0.15, 0.5, 0x1b1b1c); add(-0.68, 1.15, 0, 0.12, 0.5, 0.48, 0x1b1b1c); for (const z of [-0.48, 0.48]) { add(0.28, 1.4, z, 0.06, 1.5, 0.06, 0x26282a, 0.4, 0.12); add(-0.98, 1.6, z, 0.06, 0.95, 0.06, 0x26282a, 0.4); } add(-0.4, 2.12, 0, 1.3, 0.06, 1.05, 0x26282a);
      for (const z of [-0.32, 0.32]) { add(0.58, 1.15, z, 0.1, 2.1, 0.08, 0x3a3d40, 0.6); add(1.12, 0.22, z * 0.7, 1.0, 0.05, 0.12, 0x55585b, 0.8); } add(0.65, 0.5, 0, 0.06, 0.6, 0.9, 0x3a3d40, 0.6); add(1.15, 0.31, 0, 1.0, 0.12, 0.95, 0xa88962); add(1.15, 0.8, 0, 0.92, 0.86, 0.88, 0xb08a5e);
      for (const x of [-0.95, 0.35]) for (const z of [-0.45, 0.45]) { const w = new T.Mesh(new T.CylinderGeometry(0.27, 0.27, 0.2, 20).rotateX(Math.PI / 2), new T.MeshStandardMaterial({ color: 0x0e0e0f, roughness: 0.9 })); w.position.set(x, 0.27, z); w.castShadow = true; g.add(w); } return g;
    }
    moversAndRover() {
      for (const c of this.S.cars) { const m = this.carModel(c.color, c.van); m.position.set(c.x, 0, c.z); m.rotation.y = c.yaw; this.world.add(m); }
      this.moverMeshes = this.S.movers.map(m => { const q = m.kind === 'car' ? this.carModel(m.color) : m.kind === 'forklift' ? this.forkliftModel() : this.personModel(m); this.world.add(q); return q; });
      const g = this.rover = new T.Group(), M = (c, r = 0.5, me = 0.2) => new T.MeshStandardMaterial({ color: new T.Color(c).convertSRGBToLinear(), roughness: r, metalness: me }), add = (geo, m, x, y, z, sx = 1, sy = 1, sz = 1) => { const q = new T.Mesh(geo, m); q.position.set(x, y, z); q.scale.set(sx, sy, sz); q.castShadow = true; g.add(q); return q; };
      const dark = M(0x15171a), alu = M(0xb4b8bc, 0.35, 0.8), org = M(0xd2521a, 0.4); add(BOX, dark, 0, 0.27, 0, 0.72, 0.16, 0.42); add(BOX, org, 0, 0.375, 0, 0.62, 0.06, 0.4); add(CYL, alu, -0.05, 0.75, 0, 0.018, 0.75, 0.018); add(BOX, alu, 0, 1.08, 0, 0.34, 0.02, 0.4); add(CYL, dark, 0, 1.2, 0, 0.055, 0.09, 0.055); add(CYL, alu, 0, 1.135, 0, 0.06, 0.05, 0.06); add(BOX, dark, 0.17, 1.06, 0, 0.035, 0.04, 0.19); for (const z of [-0.05, 0.05]) add(new T.SphereGeometry(0.014, 12, 8), M(0x3a5a78, 0.05, 0.6), 0.19, 1.06, z);
      for (const s of [-1, 1]) { add(BOX, M(0x1d5c3a), 0, 1.0, s * 0.19, 0.12, 0.1, 0.014); add(CYL, M(0xeeeeee), -0.32 * s, 1.18, 0, 0.045, 0.04, 0.045); } add(BOX, alu, 0, 1.15, 0, 0.72, 0.012, 0.025); add(BOX, dark, 0.2, 0.92, 0, 0.02, 0.09, 0.2);
      g.userData.wheels = []; for (const x of [-0.25, 0.25]) for (const z of [-0.26, 0.26]) { const w = add(new T.CylinderGeometry(0.15, 0.15, 0.1, 20).rotateX(Math.PI / 2), M(0x0f0f10, 0.95, 0), x, 0.15, z); w.add(new T.Mesh(new T.CylinderGeometry(0.08, 0.08, 0.105, 6).rotateX(Math.PI / 2), alu)); g.userData.wheels.push(w); } this.scene.add(g);
    }

    dress() {
      const S = this.S, B = (...a) => this.addBox(...a), r = makeRng(3);
      for (const l of S.lamps) { const c = Math.sin(l.yaw), d = Math.cos(l.yaw); this.addCyl('paint', l.x, l.y, l.z, 0.06, l.h, 0x2c3033); this.addCyl('paint', l.x, l.y, l.z, 0.11, 0.5, 0x2c3033); if (S.id === 'city') { B('paint', l.x + c * 0.9, l.h, l.z + d * 0.9, 0.07, 0.07, 1.8, l.yaw, 0x2c3033, 0); B('paint', l.x + c * 1.75, l.h, l.z + d * 1.75, 0.24, 0.09, 0.7, l.yaw, 0x3b4044, 0); B('lit', l.x + c * 1.75, l.h - 0.055, l.z + d * 1.75, 0.18, 0.03, 0.55, l.yaw, 0xffffff, 0); } else { this.addCyl('lit', l.x, l.y + l.h, l.z, 0.13, 0.32); this.addCyl('paint', l.x, l.y + l.h + 0.32, l.z, 0.2, 0.06, 0x2c3033); } }
      for (const q of S.benches) { const s = Math.sin(q.yaw), c = Math.cos(q.yaw); for (let i = 0; i < 4; i++) { const o = -0.18 + i * 0.12; B('plank', q.x + s * o, q.y + 0.44, q.z + c * o, 1.7, 0.04, 0.09, q.yaw, 0xffffff, 1); } for (let i = 0; i < 3; i++) B('plank', q.x + s * (0.25 + i * 0.02), q.y + 0.58 + i * 0.13, q.z + c * (0.25 + i * 0.02), 1.7, 0.09, 0.035, q.yaw, 0xffffff, 1); for (const e of [-0.7, 0.7]) { B('paint', q.x + c * e, q.y + 0.21, q.z - s * e, 0.05, 0.44, 0.46, q.yaw, 0x222427, 0); B('paint', q.x + c * e + s * 0.27, q.y + 0.6, q.z - s * e + c * 0.27, 0.05, 0.6, 0.04, q.yaw, 0x222427, 0); } }
      if (S.gazebo) { const g = new T.ConeGeometry(4, 1.5, 8), m = new T.Mesh(g, new T.MeshStandardMaterial({ color: 0x4a2f22, roughness: 0.85, flatShading: true })); m.position.set(S.gazebo.x, S.gazebo.y + 0.9, S.gazebo.z); m.castShadow = true; this.world.add(m); }
      if (S.play) { const p = S.play; for (const x of [-1, 1]) for (const z of [-0.2, 0.2]) B('steel', p.x + x + z, p.y + 1.43, p.z, 0.015, 1.8, 0.015, 0, 0x888888, 0); const q = S.slide; B('paint', q.x, q.y + 0.75, q.z + 1.55, 0.6, 0.05, 2.5, 0, 0xe0b81f, 0, 0.54); for (const e of [-0.3, 0.3]) B('paint', q.x + e, q.y + 0.83, q.z + 1.55, 0.04, 0.2, 2.5, 0, 0xe0b81f, 0, 0.54); }
      if (S.buildings) this.city(r);
      if (S.indoor) this.interior();
      if (!S.indoor) { const n = 5000, p = new Float32Array(n * 6), q = makeRng(8); for (let i = 0; i < n; i++) { const x = q.range(-22, 22), y = q.range(0, 16), z = q.range(-22, 22); p.set([x, y, z, x + 0.02, y - 0.42, z], i * 6); } const g = new T.BufferGeometry(); g.setAttribute('position', new T.BufferAttribute(p, 3)); this.rain = new T.LineSegments(g, new T.LineBasicMaterial({ color: 0xb8c4cc, transparent: true, opacity: 0.28 })); this.rain.frustumCulled = false; this.rain.visible = false; this.scene.add(this.rain); }
    }
    city(r) {
      const S = this.S, B = (...a) => this.addBox(...a), fac = {}; this.facades = [];
      const roof = new T.MeshStandardMaterial({ color: 0x5f5e5a, roughness: 1 }), signs = ['MARLOW BOOKS', 'CAFE NORD', 'HARDWARE', 'PHARMACY', 'BAKERY', 'NOODLE BAR', 'FLORIST', 'CYCLES', 'OPTICIAN', 'GROCER', 'LAUNDRY', 'RECORDS'], cols = [0x7a2424, 0x1f4d3f, 0x23364f, 0x8a6420, 0x3a2f45];
      S.buildings.forEach((b, i) => {
        const m = fac[b.style] || (fac[b.style] = facade(b.style)); if (!this.facades.includes(m)) this.facades.push(m);
        const g = new T.BoxGeometry(b.w + 0.24, b.h - 4, b.d + 0.24), uv = g.attributes.uv, n = [b.d, b.d, 0, 0, b.w, b.w], fl = Math.round((b.h - 4.2) / 3.4) / 4; for (let k = 0; k < 24; k++) uv.setXY(k, uv.getX(k) * Math.max(0.25, Math.round(n[k >> 2] / 3.4) / 4), uv.getY(k) * fl);
        const q = new T.Mesh(g, [m, m, roof, roof, m, m]); q.position.set(b.x, 4.15 + (b.h - 4) / 2, b.z); q.castShadow = q.receiveShadow = true; this.world.add(q);
        const trim = b.style === 'glassy' ? 0x3a4146 : 0xd2c9b8, top = b.h + 0.15; for (const s of [-1, 1]) { B('concrete', b.x, top + 0.2, b.z + s * (b.d / 2 + 0.05), b.w + 0.7, 0.75, 0.4, 0, trim, 3); B('concrete', b.x + s * (b.w / 2 + 0.05), top + 0.2, b.z, 0.4, 0.75, b.d + 0.7, 0, trim, 3); B('concrete', b.x, 4.25, b.z + s * (b.d / 2 + 0.1), b.w + 0.6, 0.35, 0.4, 0, trim, 3); B('concrete', b.x + s * (b.w / 2 + 0.1), 4.25, b.z, 0.4, 0.35, b.d + 0.6, 0, trim, 3); }
        // Shopfront: lit interior behind glass, with a sign and awning on street sides
        B('shop', b.x, 2.15, b.z, b.w - 1.6, 3.9, b.d - 1.6, 0, 0xffffff, 3); B('glass', b.x, 2.0, b.z, b.w, 3.7, b.d, 0, 0xffffff, 0);
        const faces = []; if (Math.abs(b.z) - b.d / 2 < 12) faces.push([b.x, b.z - b.qz * b.d / 2, b.qz > 0 ? Math.PI : 0, b.w, 0, -b.qz]); if (Math.abs(b.x) - b.w / 2 < 12) faces.push([b.x - b.qx * b.w / 2, b.z, b.qx > 0 ? -Math.PI / 2 : Math.PI / 2, b.d, -b.qx, 0]);
        faces.forEach((f, j) => {
          const [x, z, yaw, w, nx, nz] = f, c = cols[(i + j) % 5], tx = canvasTex(1024, 96, (g, W, H) => { g.fillStyle = '#' + new T.Color(c).getHexString(); g.fillRect(0, 0, W, H); g.fillStyle = '#f0e6cf'; g.font = '600 58px Georgia, serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(signs[(i * 2 + j) % 12], W / 2, H / 2 + 3); }, true, false);
          const sg = new T.Mesh(new T.PlaneGeometry(Math.min(7.4, w * 0.6), 0.7), new T.MeshStandardMaterial({ map: tx, roughness: 0.6 })); sg.position.set(x + nx * 0.34, 3.72, z + nz * 0.34); sg.rotation.y = yaw; this.world.add(sg);
          if ((i + j) % 3) { const aw = new T.Mesh(BOX, new T.MeshStandardMaterial({ map: canvasTex(256, 32, (g, W, H) => { for (let k = 0; k < 16; k++) { g.fillStyle = k % 2 ? '#e9e2d0' : '#' + new T.Color(c).getHexString(); g.fillRect(k * 16, 0, 16, H); } }), roughness: 1 })); aw.scale.set(w * 0.62, 0.05, 1.25); aw.position.set(x + nx * 0.85, 3.02, z + nz * 0.85); aw.rotation.set(0.32, yaw, 0, 'YXZ'); aw.castShadow = true; this.world.add(aw); }
          for (let k = -Math.floor(w / 4); k <= w / 4; k += 3) { const h = r.range(0.5, 1.6); B('plank', x - nx * 0.62 + (nz ? k : 0), 0.25 + h / 2, z - nz * 0.62 + (nx ? k : 0), nz ? 1.1 : 0.25, h, nz ? 0.25 : 1.1, 0, [0xd8b48a, 0x9fb4b0, 0xc98f78][k & 1 ? 0 : (k >> 1) & 1 ? 1 : 2], 1); }
        });
      });
      let bk = 0; const names = Object.keys(fac), block = (x, z, w, d) => { const f = 4 + Math.floor(r() * 7), h = f * 3.4, g = new T.BoxGeometry(w, h, d), uv = g.attributes.uv, n = [d, d, 0, 0, w, w]; for (let k = 0; k < 24; k++) uv.setXY(k, uv.getX(k) * Math.round(n[k >> 2] / 3.4) / 4, uv.getY(k) * f / 4); const m = fac[names[bk++ % names.length]], q = new T.Mesh(g, [m, m, roof, roof, m, m]); q.position.set(x, h / 2 - 0.6, z); this.world.add(q); };
      for (const a of [-1, 1]) { for (const b of [-1, 1]) for (const q of [68, 90, 112]) { block(a * q, b * 23, 20, 24); block(b * 23, a * q, 24, 20); } block(a * 150, 0, 24, 60); block(0, a * 150, 60, 24); for (const o of [-8, 8]) { B('sidewalk', a * 88, -0.62, o, 66, 1.4, 4, 0, 0xffffff, 3); B('sidewalk', o, -0.62, a * 88, 4, 1.4, 66, 0, 0xffffff, 3); } B('paint', a * 98, -0.55, 0, 78, 1.1, 12, 0, 0x4b4b4c, 0); B('paint', 0, -0.55, a * 98, 12, 1.1, 78, 0, 0x4b4b4c, 0); }
      for (const x of [-30.5, 30.5]) for (const z of [-30.5, 30.5]) { const g = Math.sign(x), h = Math.sign(z); B('concrete', g * 6.08, 0.077, z, 0.18, 0.158, 49.1, 0, 0xb5b0a6, 2); B('concrete', x, 0.077, h * 6.08, 49.1, 0.158, 0.18, 0, 0xb5b0a6, 2); }
      this.lampsS = []; for (const s of S.signals) { const c = Math.cos(s.yaw), d = Math.sin(s.yaw), nx = s.axis === 'x' ? -Math.sign(s.x) : 0, nz = s.axis === 'z' ? -Math.sign(s.z) : 0; const hx = s.x + nx * 0.3, hz = s.z + nz * 0.3; B('paint', hx, 4.4, hz, 0.34, 1.0, 0.34, 0, 0x17191b, 0); [0xff2a1a, 0xffb020, 0x28e070].forEach((q, k) => { const m = new T.Mesh(new T.SphereGeometry(0.115, 16, 12), new T.MeshStandardMaterial({ color: new T.Color(q).multiplyScalar(0.12), emissive: q, emissiveIntensity: 0 })); m.position.set(hx + nx * 0.14, 4.72 - k * 0.31, hz + nz * 0.14); this.world.add(m); this.lampsS.push({ m, k, axis: s.axis }); }); }
    }
    interior() {
      const plane = (x, y, z, w, d, m) => { const q = new T.Mesh(new T.PlaneGeometry(w, d).rotateX(Math.PI / 2), m); q.position.set(x, y, z); this.world.add(q); };
      const ct = TEX.ceiling(); ct.repeat.set(26 / 2.4, 28 / 2.4); plane(-21, 2.99, 0, 26, 28, new T.MeshStandardMaterial({ map: ct, roughness: 1 })); const dk = TEX.cladding(); dk.repeat.set(26, 20); plane(13, 8.99, 0, 42, 32, new T.MeshStandardMaterial({ map: dk, roughness: 0.6, metalness: 0.3 }));
      const down = [], lm = this.mats.lit; for (let x = -32; x < -9; x += 4.8) for (let z = -11.4; z < 13; z += 4.8) down.push([x, 2.975, z, 1.2, 0.6]); for (let x = -4; x < 33; x += 6) for (const z of [-10, -3, 3, 10]) down.push([x, 8.2, z, 1.3, 0.4]);
      for (const d of down) { const g = new T.PlaneGeometry(d[3], d[4]).rotateX(Math.PI / 2); this.b('lit').geo(g, mtx(d[0], d[1], d[2], 1, 1, 1), new T.Color(1, 1, 1)); }
      // Roof trusses, drawn only from below so the overhead view stays open
      const tm = new T.MeshStandardMaterial({ color: 0x8b9094, roughness: 0.5, metalness: 0.5 }); for (let x = -5; x < 34; x += 6) for (const y of [8.8, 8.3]) plane(x, y, 0, 0.14, 32, tm);
      // View outside the office windows: a painted sky, trees and lawn
      this.outsideView = new T.Group(); this.world.add(this.outsideView);
      this.outside = new T.MeshBasicMaterial({ map: canvasTex(2048, 256, (g, w, h, r) => { const q = g.createLinearGradient(0, 0, 0, h * 0.6); q.addColorStop(0, '#8fb4d6'); q.addColorStop(1, '#dbe6ea'); g.fillStyle = q; g.fillRect(0, 0, w, h); for (let i = 0; i < 9000; i++) { const x = r() * w, t = 45 + 22 * Math.sin(x * 0.021) + 14 * Math.sin(x * 0.067), y = r.range(110 - t * 0.6, 165), v = r.range(-22, 22); g.fillStyle = css(70 + v, 92 + v, 52 + v * 0.5, 0.8); g.beginPath(); g.arc(x, y, r.range(2, 7), 0, 7); g.fill(); } g.fillStyle = '#7d9650'; g.fillRect(0, 160, w, h); speckle(g, w, h, r, 3000, 14, [120, 140, 84]); }) });
      for (const [x, z, yaw, w] of [[-21, -22, 0, 50], [-21, 22, Math.PI, 50], [-42, 0, Math.PI / 2, 50]]) { const m = new T.Mesh(new T.PlaneGeometry(w, 9), this.outside); m.position.set(x, 1.6, z); m.rotation.y = yaw; this.outsideView.add(m); }
      const sg = (txt, x, y, z, yaw, w, bg = '#0f7a43') => { const m = new T.Mesh(new T.PlaneGeometry(w, w * 0.36), new T.MeshStandardMaterial({ map: canvasTex(256, 92, (g, W, H) => { g.fillStyle = bg; g.fillRect(0, 0, W, H); g.fillStyle = '#fff'; g.font = '700 56px Arial'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(txt, W / 2, H / 2 + 3); }, true, false), emissive: 0x222222, side: T.DoubleSide })); m.position.set(x, y, z); m.rotation.y = yaw; this.world.add(m); };
      sg('EXIT', -8.12, 2.86, 0, -Math.PI / 2, 0.6); sg('EXIT', -7.88, 2.95, 0, Math.PI / 2, 0.7); ['1', '2', '3', '4'].forEach((t, i) => sg(t, 33.85, 4.5, -10.25 + i * 6.75, -Math.PI / 2, 1.4, '#23364f')); ['A', 'B', 'C', 'D'].forEach((t, i) => sg(t, -0.1, 6.6, [-13.3, -5.95, 5.95, 13.3][i], -Math.PI / 2, 1.5, '#1f4a86'));
    }

    update(time, pose, moved) {
      if (this.uT) this.uT.value = time; const S = this.S;
      S.movers.forEach((m, i) => {
        const q = this.moverMeshes[i]; q.position.set(m.x, m.y, m.z); q.rotation.y = -m.yaw;
        if (q.userData.limbs) { const run = m.speed > 2, a = m.walked * (run ? 3.1 : 4.3), amp = Math.min(1, m.v) * (run ? 0.75 : 0.45), L = q.userData.limbs; for (let k = 0; k < 2; k++) { const s = Math.sin(a + k * Math.PI); L[k][0].rotation.z = s * amp; L[k][1].rotation.z = -Math.max(0, Math.cos(a + k * Math.PI)) * amp * 1.7; L[k + 2][0].rotation.z = -s * amp * 0.8; L[k + 2][1].rotation.z = run ? 1.4 : 0.22; } q.position.y += Math.abs(Math.cos(a)) * 0.025; }
        if (q.userData.wheels) q.userData.wheels.forEach(w => { w.rotation.z = -m.walked / 0.33; });
      });
      if (this.lampsS) for (const l of this.lampsS) { const t = S.clock % 40, g = S.green(l.axis), amber = l.axis === 'x' ? t >= 17 && t < 20 : t >= 37; l.m.material.emissiveIntensity = (l.k === 2 && g) || (l.k === 1 && amber) || (l.k === 0 && !g && !amber) ? 2.2 : 0; }
      const p = pose, e = 0.3, f = S.standY(p.x + Math.cos(p.yaw) * e, p.z + Math.sin(p.yaw) * e), b = S.standY(p.x - Math.cos(p.yaw) * e, p.z - Math.sin(p.yaw) * e);
      this.rover.position.set(p.x, (f + b) / 2, p.z); this.rover.rotation.set(0, -p.yaw, Math.atan2(f - b, 2 * e), 'YXZ'); this.rover.userData.wheels.forEach(w => { w.rotation.z = -moved / 0.15; });
      if (this.waterN) this.waterN.offset.set(time * 0.012, time * 0.008);
      if (this.rain && this.rain.visible) this.rain.position.set(this.camera.position.x, S.standY(this.camera.position.x, this.camera.position.z) - (time * 9 % 4), this.camera.position.z);
      this.sky.position.copy(this.camera.position);
    }
    /* Survey targets: a pole with a checkered plate facing the route. */
    setControl(list) {
      if (this.targets) this.world.remove(this.targets); this.targets = new T.Group(); this.world.add(this.targets);
      const K = this.targetKit || (this.targetKit = { pole: new T.MeshStandardMaterial({ color: 0xb03018, roughness: 0.5 }), plate: new T.MeshStandardMaterial({ roughness: 0.7, side: T.DoubleSide, map: canvasTex(128, 128, (g, w, h) => { g.fillStyle = '#fff'; g.fillRect(0, 0, w, h); g.fillStyle = '#111'; g.fillRect(0, 0, 64, 64); g.fillRect(64, 64, 64, 64); }, true, false) }), g: new T.PlaneGeometry(0.3, 0.3) });
      for (const c of list) { const p = this.S.pathAt(c.s), a = new T.Mesh(CYL, K.pole), b = new T.Mesh(K.g, K.plate); a.scale.set(0.014, 0.9, 0.014); a.position.set(c.x, c.y - 0.55, c.z); b.position.set(c.x, c.y, c.z); b.rotation.y = Math.atan2(p.x - c.x, p.z - c.z); a.castShadow = b.castShadow = true; this.targets.add(a, b); }
      this.shadowsDirty = true;
    }
    resize(w, h) { this.renderer.setSize(w, h); this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); }
    draw(frame) { if (this.shadowsDirty || frame % 3 === 0) { this.renderer.shadowMap.needsUpdate = true; this.shadowsDirty = false; } this.renderer.render(this.scene, this.camera); }
  }
  root.SimView = View;
})(window);
