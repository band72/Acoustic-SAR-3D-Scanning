# Seeing Into Rooms in CCET-GFB v4: Physics Analysis, Architectural Improvements & Exportable Paper

**Authors:** CCET-GFB Simulation Research & Engineering Notes  
**Target System:** `ccet_gfb_3d_simulator-v4.html` (Unified 3D Visuo-Acoustic Surveying, Collision Hull, Path Planning & Gaussian Splatting)

---

## Abstract

Surveying indoor spaces with an autonomous rover combining Linear Frequency Modulated (LFM) acoustic sensing, CCET thermal tomography, GFB-Vector contours, and Gaussian splatting requires more than line-of-sight geometry. Real rooms contain partitions, glass panes, HVAC thermal plumes, acoustic shadow zones, and moving occupants that obscure direct paths. This paper analyzes the current "seeing into rooms" mechanics in `ccet_gfb_3d_simulator-v4.html`, identifies where visual indicators can be strengthened into coupled wave-physics models, and specifies five concrete improvements covering bistatic relay paths, sub-2 kHz through-wall transmission, multipath time-reversal focusing, true ray-shadow occlusion tracking, and viewport HUD ergonomics.

---

## 1. Critical Evaluation of Current "Seeing Into" Mechanics

The v4 simulation brings together a wide set of spatial and acoustic capabilities: horizontal elevation cutaways, wall X-ray opacity, sub-2 kHz penetration rings, a bistatic relay node, a time-reversal focal torch, shadow/dead-zone voxels, convection streamlines, an SPL heatmap, 2-second object-detection labels, PLY point-cloud export, and a 5-second incident-energy color-to-white fade.

Reviewing these modules from a wave-physics and human-factors perspective highlights five areas where coupling can be made stronger:

1. **Bistatic Relay Node (`RELAY_NODE`):** Currently, the relay deposits a local voxel sample at `(12.2, 1.2, -6.0)` when within `maxRange`, rather than computing a true two-leg bistatic path (`Rover Tx -> Partition/Target -> Relay Rx`) and bistatic time-of-flight:
   > ToF<sub>bi</sub> = (‖**p**<sub>Tx</sub> − **p**<sub>hit</sub>‖ + ‖**p**<sub>hit</sub> − **p**<sub>Rx</sub>‖) / c<sub>0</sub>
2. **Sub-2 kHz Through-Wall Penetration:** Low-frequency penetration currently displays static rings near interior partitions instead of modeling material-dependent low-frequency transmission loss (TL<sub>LF</sub>) across `curtain`, `drywall`, `glass`, and `concrete`, or propagating attenuated rays to detect occupants behind lightweight partitions.
3. **Time-Reversal / Phase-Conjugate Focusing:** Enabling time reversal currently steers rays toward `(focalX, focalZ)` and spawns a dynamic splat, without explicitly modeling multipath constructive gain at the focal target or reporting a focal gain metric on the telemetry HUD.
4. **Acoustic Shadow / Dead-Zone Voxels:** Unreached/low-energy voxels currently use a parity check (`(vx + vz) % 2 === 0`) when `showShadowVoxels` is enabled rather than recording true ray-occlusion history from blocked rays.
5. **HUD & Panel Ergonomics:** Stacking the top-left telemetry, A-Scope, and SPL heatmap alongside the right control drawer (`320px`) and lower-right PLY export card (`320px`) can crowd lower-right controls on compact displays or when the manual D-pad is visible.

---

## 2. Five Concrete System Improvements

### 2.1 True Bistatic Ray & Time-of-Flight Coupling
Trace candidate bistatic paths from the rover transmitter (**p**<sub>Tx</sub>) to hit points (**p**<sub>hit</sub>) and onward to the relay receiver (**p**<sub>Rx</sub>). Compute the bistatic path length L<sub>bi</sub> = d<sub>Tx → hit</sub> + d<sub>hit → Rx</sub>, plot a distinct **teal bistatic echo peak** on `ascope-canvas`, and render a subtle 3D bistatic path indicator when `bistaticRelay` is active.

### 2.2 Frequency-Dependent Through-Wall Transmission (125 Hz − 1.5 kHz)
Assign each boundary material a low-frequency transmission coefficient τ<sub>LF</sub>:
* **Curtain:** τ<sub>LF</sub> ≈ 0.78
* **Drywall:** τ<sub>LF</sub> ≈ 0.52
* **Glass:** τ<sub>LF</sub> ≈ 0.35
* **Concrete:** τ<sub>LF</sub> ≈ 0.08

When `thruWallLowFreq` is enabled, allow rays crossing lightweight partitions to retain τ<sub>LF</sub> energy and emit a `behind-wall-XX%` detection label if a human proxy is near the far side.

### 2.3 Multipath Time-Reversal Gain & Focal Contrast
Compute an aperture-weighted time-reversal focusing gain at `(focalX, focalZ)`:
> G<sub>TR</sub> = 1 + κ √N<sub>rays</sub>
Display the live focal gain in dB, highlight targets within `1.35 m` of the focal point with a `person-XX% (FOCAL)` label, and boost their A-Scope return amplitude.

### 2.4 True Ray-Shadow Occlusion Mask & Coverage Bias
Track a per-voxel occlusion state (`vOccluded`) set only when a ray is blocked by a wall or obstacle *before* reaching that voxel. Render true occluded shadow voxels in indigo when `showShadowVoxels` is enabled, and optionally give unvisited/occluded cells a small tie-breaker weight during A* waypoint selection.

### 2.5 Coupled Plume Advection & Lower-Right HUD Layout Guard
Advect plume/smoke particles along a helical updraft inside `PLUME.radius` scaled by `plumeDeltaT`, and automatically hide or shift the lower-right PLY card when the manual D-pad is active so controls never overlap.

---

## 3. Verification Matrix

| Module | Target Behavior | Verification Check |
| :--- | :--- | :--- |
| **Bistatic Relay** | Two-leg `Tx -> Hit -> Rx` arrival on A-Scope | Toggle **Bistatic Relay Node** and check for teal arrival peaks |
| **Sub-2 kHz Through-Wall** | Higher transmission through `curtain`/`drywall` than `concrete` | Move a walking human behind `CURTAIN_W` with **Sub-2 kHz Through-Wall X-Ray** active |
| **Time-Reversal Torch** | Localized gain & focus at `(Focal X, Z)` | Enable **Time-Reversal Focal Torch** and move `(Focal X, Z)` onto a human path |
| **Shadow Voxels** | True occlusion behind walls/pillars rather than checkerboard grid | Enable **Acoustic Shadow / Dead Voxels** behind `PILLAR_C` and `NLOS_V` |
| **HUD Ergonomics** | Zero overlap between PLY panel, right drawer, and D-pad | Toggle **Manual (WASD/QE)** and resize the browser window |