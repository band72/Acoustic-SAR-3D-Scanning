# Paper Analysis & Engineering Recommendations

**Repository Audit Across `paper/` and `simulations/`**

---

## 1. Cross-Paper Synthesis

The `paper/` directory forms a cohesive four-pillar architecture:

1. **Sub-Millisecond Sync ([`acoustic_visual_sync_paper.pdf`](../papers/acoustic_visual_sync_paper.pdf)):** 18–24 kHz code-division LFM chirps + 1PPS clock disciplining + cubic-spline T<sub>tx</sub>/T<sub>rx</sub> interpolation to eliminate the `13.32 cm` midpoint wall bias at `1.5 m/s` over `177.6 ms` round-trip ToF.
2. **100 ft Visuo-Acoustic 3DGS-SLAM ([`unified_100ft_acoustic_visual_3dgs_slam_v2.pdf`](../papers/unified_100ft_acoustic_visual_3dgs_slam_v2.pdf)):** Extended 3D Gaussian primitives with reflectivity ρ<sub>i</sub>(ω), material embedding m<sub>i</sub>, 4D velocity v<sub>i</sub>, and sound-speed residual δc<sub>i</sub>, powering NLOS 2nd-bounce mapping, Acoustic Flash blackout survival, Doppler separation, and thermal tomography.
3. **Wave-Space Direct-to-Contour ([`Wave_Space_Acoustic_Civil_Surveying_Complete_Monograph.pdf`](../papers/Wave_Space_Acoustic_Civil_Surveying_Complete_Monograph.pdf)):** Westervelt parametric beams, InSAS interferometric elevation unwrapping, and Mumford-Shah Level-Set inversion to output `.DXF` breaklines directly without dense point clouds.
4. **77–81 GHz mmWave SAR & Edge-Locked Neural SDF ([`DIY_mmWave_SAR_LevelSet_Mapping_Package.pdf`](../hardware/DIY_mmWave_SAR_LevelSet_Mapping_Package.pdf), [`Complete_3D_Vector_Surveying_Compendium_and_Chat_Archive.pdf`](../archive/Complete_3D_Vector_Surveying_Compendium_and_Chat_Archive.pdf)):** All-weather `3.75 cm` range / `1.45 cm` cross-range SAR (`L_sa = 4 m`) + Adaptive Quadtree QEF Dual Contouring.

---

## 2. Key Gaps Identified & Recommendations

| # | Gap in Earlier Simulators | Paper Basis | Recommended Upgrade (Implemented in `r3` & `code/python/`) |
|---|---|---|---|
| 1 | **No Free-Space Cone Carving** | `unified_100ft_v2` Alg. 2 Step 1 | Actively carve/prune stale NLOS ghost splats along clear line-of-sight rays (`< 0.95 R_m`) once the rover rounds the corner and directly observes the wall. |
| 2 | **No Coarse-to-Fine Disk Splitting** | `unified_100ft_v2` Prob. 5 | Spawn coarse acoustic disks on initial contact, then visually split them into fine child Gaussians when RGB is active (`w_rgb > 0`). |
| 3 | **Disconnected QEF Dashes** | `Monograph` Sec. 3.2 & `realtime_vector_engine.py` | Snap and chain adjacent QEF breakline nodes into continuous wall-aligned CAD polylines for clean `.DXF` export. |
| 4 | **No SAR Synthetic Aperture Metric** | `DIY_mmWave_SAR` & `Compendium` | Track live traveled synthetic aperture L<sub>sa</sub> and display real-time SAR cross-range resolution ΔX = λ R / (2L<sub>sa</sub>). |
| 5 | **Code Organization** | Project maintainability | Separate reusable Python physics/CLI modules into [`code/python/`](../../code/python/) and flagship HTML simulators into [`code/html/`](../../simulations/). |
