/* How strongly surfaces reflect a 79 GHz radar. Runs in the browser and in Node.
 *
 * Rough surfaces: F. T. Ulaby et al., "95-GHz scattering by terrain at near-grazing incidence", IEEE Trans.
 * Antennas Propag. 46(1), 1998, eq. 8, 9, 12 and 14, fitted to measurements at 35 and 95 GHz.
 * Grass and trees: middle of the ranges measured in the same paper (Fig. 5 and 6).
 * Building materials: ITU-R P.2040-4 (2025), table 3. Some of its fits stop at 40 GHz and are extended here.
 * Roughness depends on the actual surface and is assumed. Measure your own surfaces with the Radar SAR Suite. */
(function (root) {
  'use strict';
  const F_GHZ = 79, K = 2 * Math.PI * F_GHZ * 1e9 / 299792458; // wavenumber, 1/m
  const SLOPE2 = 0.02; // twice the mean square slope of nominally flat surfaces: 0.1 rms, assumed

  /* Power reflected straight back by a smooth surface, from permittivity a and conductivity c*f^d. */
  function nadir(a, c = 0, d = 0) {
    const im = -17.98 * c * Math.pow(F_GHZ, d) / F_GHZ, m = Math.hypot(a, im), re = Math.sqrt((m + a) / 2), q = -Math.sqrt((m - a) / 2);
    return ((re - 1) ** 2 + q * q) / ((re + 1) ** 2 + q * q);
  }
  const ITU = 'ITU-R P.2040-4', ULABY = 'Ulaby 1998';
  /* g0: reflectivity at normal incidence. s: rms roughness in mm, assumed.
   * gamma: for grass, leaves and people, dB per unit of area seen by the radar. */
  const SURFACES = {
    soil:      { g0: 0.13, s: 5, source: ULABY },
    asphalt:   { g0: nadir(4.83, 0.0108, 1.3969), s: 0.8, source: ITU },
    paving:    { g0: nadir(5.24, 0.0462, 0.7822), s: 0.6, source: ITU + ' concrete' },
    concrete:  { g0: nadir(5.24, 0.0462, 0.7822), s: 0.4, source: ITU },
    brick:     { g0: nadir(3.91, 0.0238, 0.16), s: 1, source: ITU },
    rock:      { g0: nadir(7.074, 0.0055, 0.9262), s: 5, source: ITU + ' marble' },
    drywall:   { g0: nadir(2.73, 0.0085, 0.9395), s: 0.1, source: ITU + ' plasterboard' },
    ceiling:   { g0: nadir(1.48, 0.0011, 1.075), s: 0.5, source: ITU },
    glass:     { g0: nadir(6.31, 0.0036, 1.3394), s: 0.01, source: ITU },
    wood:      { g0: nadir(1.99, 0.0047, 1.0718), s: 0.2, source: ITU },
    cardboard: { g0: nadir(2.58, 0.0217, 0.78), s: 0.2, source: ITU + ' chipboard' },
    carpet:    { g0: nadir(2.08, 0.0009, 0.82), s: 2, source: ITU },
    fabric:    { g0: nadir(2.08, 0.0009, 0.82), s: 1, source: 'assumed, as carpet' },
    metal:     { g0: 1, s: 0.05, source: ITU },
    water:     { g0: 0.41, s: 0.05, source: 'assumed, calm' },
    bark:      { g0: 0.08, s: 5, source: 'assumed, living wood' },
    grass:     { gamma: -6, source: ULABY },
    leaf:      { gamma: -5, source: ULABY },
    person:    { gamma: -8, source: 'assumed' }
  };

  /* Backscatter per unit of surface (sigma zero), linear, co-polarized. cosT: cosine of the angle from the normal. */
  function rough(g0, ks, cosT) {
    const t = Math.acos(Math.min(1, cosT)), sin2 = 1 - cosT * cosT;
    const p = (1 - Math.pow(2 * t / Math.PI, 1 / (3 * g0)) * Math.exp(-0.4 * ks)) ** 2;
    return g0 / Math.sqrt(Math.max(1e-6, p)) * (4.4 * (1 - Math.exp(-0.15 * ks * cosT)) * cosT * cosT + 0.1 * (1 - Math.exp(-0.00067 * ks ** 4)) * sin2);
  }
  /* Mirror-like part of nearly flat surfaces. Roughness removes it. Adds up to a perfect mirror's echo over a large plate. */
  const mirror = (g0, ks, cosT) => g0 / SLOPE2 * Math.exp(-(1 - cosT * cosT) / (cosT * cosT * SLOPE2)) / cosT ** 4 * Math.exp(-4 * (ks * cosT) ** 2);
  const adjust = {}; // dB added to a material after measuring it with a real radar
  function sigma0(material, cosT) { return model(material, cosT) * Math.pow(10, (adjust[material] || 0) / 10); }
  function model(material, cosT) {
    const m = SURFACES[material];
    if (!m) throw new Error('no radar data for ' + material);
    cosT = Math.min(1, Math.max(0.02, cosT));
    if (m.gamma !== undefined) return Math.pow(10, m.gamma / 10) * cosT;
    const ks = K * m.s / 1000;
    return rough(m.g0, ks, cosT) + mirror(m.g0, ks, cosT);
  }
  /* Largest radar cross-section (m²) of a corner reflector made of three right-angled triangles, from its inner edge length. */
  const cornerReflector = edge => 4 * Math.PI * edge ** 4 / 3 * (K / (2 * Math.PI)) ** 2;

  const api = { SURFACES, adjust, sigma0, rough, nadir, cornerReflector };
  if (typeof module !== 'undefined' && module.exports) module.exports = api; else root.SimRadar = api;
})(typeof window !== 'undefined' ? window : globalThis);
