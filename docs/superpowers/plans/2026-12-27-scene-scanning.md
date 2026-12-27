# Scene scanning: design and plan

**Goal:** choose a realistic environment, place the slider in it, scan it, and analyze the recording with the same processing real recordings get.

**Approach (approved 2026-12-27):** the scene pages trace the radar's view and send a list of reflecting points to the Radar SAR Suite. The suite turns it into a recording in the radar's file format. Rejected: processing in the web pages (two versions of the radar math) and copying the scenes into Python (two versions of the scenes).

**Constraints**
- No new dependencies: numpy and scipy, plain JavaScript, Node only for tests.
- The public pages keep working without the suite. The suite answers only on localhost.
- Every recording and export made from a scene is marked as simulated.
- Nothing hidden from a real radar reaches the processing: wobble, delay and true positions are used only for scoring.

**Coordinates:** slider frame, meters. x along the slider to the right, y forward, z up, 0 at the slider's center in its lowest pass.

## Tasks

- [ ] **1. Surface reflectivity** `simulations/realistic_environments/radar.js`: `sigma0(material, cosIncidence)`, linear, per unit of surface. Rough surfaces use the 95 GHz model of Ulaby et al. 1998, eq. 8, 9, 12 and 14. Reflectivity of building materials comes from ITU-R P.2040-4 table 3. Each material names its source or says "assumed". Checks: the paper's Fig. 13 curves; a flat plate returns the same power as a mirror.
- [ ] **2. Scan geometry** `simulations/realistic_environments/scan.js`: `capture(scene, place, options)` returns `points [x,y,z,amplitude]`, `outline [x,y,z]`, `targets` and, for each pass, `movers`. Amplitude is the square root of the radar cross-section in m². Checks: positions match the scene, hidden objects return nothing, movers keep their speed, the scene is left unchanged.
- [ ] **3. Signal** `radar_sar_suite/simulate.py`: `record(path, profile, points, targets, ...)` with fast tone summation and moving points. Checks: equals the direct sum; the old scenes still pass their tests; the echo of 1 m² agrees with the radar equation.
- [ ] **4. Server** `radar_sar_suite/server.py`: serves the scene pages, `scan_scene` (one or more heights), `cloud` (3D points) and `reflectivity` (measures a surface against a reflector of known size, so assumed values can be replaced).
- [ ] **5. Screens:** Scene and 3D tabs in the suite; slider placement and results in the scene pages.
- [ ] **6. One source of truth:** `physics.js` uses `radar.js`; update `simulated_results.csv` and every text that quotes it.
- [ ] **7. Review findings, documentation, full test run.**

**Likely to bite a user:** slider placed inside a wall or facing one closer than 1 m; nothing in view; the suite not running when the public button is used; a second scan started while one is running; a very long scan with many moving objects.
