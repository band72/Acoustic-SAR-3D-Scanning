/* Checks that the simulator pages use the tested ISO 9613-1 sound absorption from realistic_environments/physics.js.
 * Each page keeps its own copy, so that it still works as a single file. Run: node validate_absorption.js */
'use strict';
const fs = require('fs'), path = require('path'), tested = require('./realistic_environments/physics.js').isoAbsorption;

// How to call each page's function with frequency (Hz), temperature (C) and relative humidity (%)
const PAGES = {
  '3d_acoustic_voxel_gaussian_splat_simulation_r3.html': ['isoAbsorption', (g, f, t, h) => g(f, t, h)],
  'visuo_acoustic_3dgs_simulator-v6.html': ['isoAbsorption', (g, f, t, h) => g(f, t, h)],
  'ccet_gfb_v8.1_3d_wave_physics_slam_simulation.html': ['iso9613AirAbsorptionDbPerM', (g, f, t, h) => g(f / 1000, h, t)],
  'air_voxel_attenuation_simulator_street_survey_v10 (3).html': ['computeIso9613Attenuation', (g, f, t, h) => g(f / 1000, t, h)],
  '3d_air_voxel_acoustic_attenuation_simulator_v13.html': ['computeIso9613AlphaAir', (g, f, t, h) => g(f, t, h)],
};

function source(html, name) {
  const at = html.indexOf(`function ${name}(`); if (at < 0) return null;
  let depth = 0;
  for (let i = html.indexOf('{', at); i < html.length; i++) { if (html[i] === '{') depth++; else if (html[i] === '}' && --depth === 0) return html.slice(at, i + 1); }
  return null;
}

let bad = 0;
for (const [page, [name, call]] of Object.entries(PAGES)) {
  const html = fs.readFileSync(path.join(__dirname, page), 'utf8'), code = source(html, name);
  let worst = Infinity, used = 0;
  if (code) {
    const g = new Function(`${code}; return ${name};`)(); worst = 0; used = html.split(name + '(').length - 2;
    for (const f of [1000, 10000, 21000, 45000, 80000]) for (const t of [-5, 20, 40, 78]) for (const h of [10, 50, 95]) worst = Math.max(worst, Math.abs(call(g, f, t, h) / tested(f, t, h) - 1));
  }
  const ok = worst < 1e-6 && used > 0; bad += !ok;
  console.log(`${ok ? 'PASS' : 'FAIL'}  ${page}: ${code ? `largest difference ${(worst * 100).toFixed(4)} %, used ${used} times` : `no function ${name}`}`);
}
if (Math.abs(tested(21000, 20, 50) - 0.5654) > 1e-4) { bad++; console.log('FAIL  the reference itself is not 0.5654 dB/m at 21 kHz, 20 C, 50 %'); }
console.log(bad ? `${bad} failed` : 'All checks passed'); process.exit(bad ? 1 : 0);
