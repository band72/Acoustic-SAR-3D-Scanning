# Acoustic-SAR-3D-Scanning

**3D Civil Surveying via Acoustic SAR, mmWave Radar, and Neural Signed Distance Fields**

A complete open-source toolkit for sub-inch civil-engineering terrain surveying that replaces traditional LiDAR point clouds with continuous Neural Signed Distance Fields (SDF), fusing airborne acoustic sensing, 79 GHz mmWave SAR (TI AWR2243), and camera-guided edge locking — all running in real time on NVIDIA Jetson Orin Nano. For full governing equations, wave-physics modules, and 12 step-by-step worked numerical solutions, read the **[Master Technical Paper & Worked Problem-Solving Guide](paper/MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md)**.

<a href="https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/forest.html"><img src="docs/realistic-environments.webp" alt="Simulated survey rover scanning a forest, park, city street and office with points appearing on each surface" width="98%"></a>

**Run the live simulation:** [Forest](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/forest.html) · [Park](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/park.html) · [City](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/city.html) · [Office and warehouse](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/office_warehouse.html). Each one starts scanning as soon as it opens.

<img src="docs/acoustic-voxel-sim.gif" alt="3D Acoustic Simulation" width="98%">
<img src="docs/Screenshot from 2026-12-05 10-44-24.png" alt="3D Acoustic Simulation" width="98%">
<img src="docs/Screenshot from 2026-12-05 11-50-44.png" alt="3D Acoustic Simulation" width="98%">

<img src="docs/ccet-gfb-3d-sim.gif" alt="CCET GFB 3D Simulation" width="98%">

<a href="https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/"><img src="docs/realistic-environments-main-page.jpg" alt="Main page of the realistic scanning simulations, with forest, park, city, and office and warehouse scenes to choose from" width="98%"></a>

## Project Status & Roadmap

**Current stage: simulation and theory.** This repository contains no real sensor measurements yet, so every accuracy figure in this repository is a design target or a simulation result.

| Milestone | What it delivers | Tasks done | Status |
|---|---|:---:|---|
| **Realistic simulations** | Forest, park, city, and office and warehouse scenes, with a results table ready for real test data | – | ✅ Done |
| **M0** Software runs cleanly | Every command-line mode runs from a fresh install, checked automatically | 2 of 6 | 🟡 In progress |
| **M1** Theory corrected | Signal-strength calculations and worked problems pass tests | 0 of 6 | ⚪ Not started |
| **M2** Fair simulation benchmark | The model reconstructs terrain it has not seen before | 0 of 4 | ⚪ Not started |
| **M3** Bench tests | First real radar range errors, at three or more distances | 2 of 6 | 🟡 In progress |
| **M4** Moving radar scan | Image sharpness measured and compared with theory | 0 of 3 | ⚪ Not started |
| **M5** Field survey | Real error against points surveyed with a total station | 0 of 3 | ⚪ Not started |
| **M6** Data and results published | Every reported number traces to a data file and a script | 0 of 5 | ⚪ Not started |

Last updated: December 27, 2026. See the **[roadmap](ROADMAP.md)** for the full to-do list.

## Interactive Simulations (`simulations/`)

| Simulation | File | View |
|------------|------|------|
| **Realistic environments: forest, park, city, office and warehouse** | [`realistic_environments/`](simulations/realistic_environments/) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/) |
| **100 ft Visuo-Acoustic 3DGS-SLAM, mmWave SAR &amp; Neural SDF Studio (r3 STUDIO)** | [`3d_acoustic_voxel_gaussian_splat_simulation_r3.html`](simulations/3d_acoustic_voxel_gaussian_splat_simulation_r3.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_acoustic_voxel_gaussian_splat_simulation_r3.html) |
| **100 ft Visuo-Acoustic 3DGS-SLAM, mmWave SAR &amp; Neural SDF Studio (r2 PRO)** | [`3d_acoustic_voxel_gaussian_splat_simulation_r2.html`](simulations/3d_acoustic_voxel_gaussian_splat_simulation_r2.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_acoustic_voxel_gaussian_splat_simulation_r2.html) |
| **100 ft Unified Visuo-Acoustic 3DGS-SLAM & Wave-Physics Simulator (r1)** | [`3d_acoustic_voxel_gaussian_splat_simulation_r1.html`](simulations/3d_acoustic_voxel_gaussian_splat_simulation_r1.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_acoustic_voxel_gaussian_splat_simulation_r1.html) |
| 3D Acoustic Voxel & Gaussian Splatting Simulation (r0) | [`3d_acoustic_voxel_gaussian_splat_simulation_r0.html`](simulations/3d_acoustic_voxel_gaussian_splat_simulation_r0.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_acoustic_voxel_gaussian_splat_simulation_r0.html) |
| Acoustic-SAR Through-Wall 3DGS Voxel Simulator | [`gemini-code-1796262347775.html`](simulations/gemini-code-1796262347775.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/gemini-code-1796262347775.html) |
| 3D Air Voxel Acoustic Attenuation Simulator v13 (ISO 9613-1 • Sound Room Gaussian Splatting & Multi-Property Telemetry) | [`3d_air_voxel_acoustic_attenuation_simulator_v13.html`](simulations/3d_air_voxel_acoustic_attenuation_simulator_v13.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_air_voxel_acoustic_attenuation_simulator_v13.html) |
| 3D Air Voxel Acoustic Attenuation Simulator v12 (ISO 9613-1 • Sound Room & Forest Gaussian Splatting) | [`3d_air_voxel_acoustic_attenuation_simulator_v12.html`](simulations/3d_air_voxel_acoustic_attenuation_simulator_v12.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_air_voxel_acoustic_attenuation_simulator_v12.html) |
| 3D Air Voxel Acoustic Attenuation Simulator v10 (ISO 9613-1 • Max Range Optimizer) | [`air_voxel_attenuation_simulator-v10.html`](simulations/air_voxel_attenuation_simulator-v10.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v10.html) |
| 3D Air Voxel Acoustic Attenuation Simulator v7 (ISO 9613-1 • Round-Trip 10–100 ft) | [`air_voxel_attenuation_simulator-v7.html`](simulations/air_voxel_attenuation_simulator-v7.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v7.html) |
| 3D Air Voxel Acoustic Attenuation Simulator (Round-Trip 10–100 ft) | [`air_voxel_attenuation_simulator-v6.html`](simulations/air_voxel_attenuation_simulator-v6.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v6.html) |
| 200 ft Round-Trip Air Voxel Attenuation Simulator | [`air_voxel_attenuation_simulator-v5.html`](simulations/air_voxel_attenuation_simulator-v5.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v5.html) |
| 3D Round-Trip Air Voxel Attenuation Simulator (100 ft Target / 200 ft Path) | [`air_voxel_attenuation_simulator-v4.html`](simulations/air_voxel_attenuation_simulator-v4.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v4.html) |
| 3D Air Voxel Acoustic Attenuation & Vibration Simulator (v3, copy) | [`air_voxel_attenuation_simulator-v3 (1).html`](simulations/air_voxel_attenuation_simulator-v3%20%281%29.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v3%20%281%29.html) |
| 3D Air Voxel Acoustic Attenuation & Vibration Simulator (v3) | [`air_voxel_attenuation_simulator-v3.html`](simulations/air_voxel_attenuation_simulator-v3.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v3.html) |
| 3D Air Voxel Acoustic Attenuation & Transient Thermal Absorption Simulator | [`air_voxel_attenuation_simulator-v2.html`](simulations/air_voxel_attenuation_simulator-v2.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator-v2.html) |
| 3D Acoustic Voxel Attenuation & Vibration Simulator (100 ft) | [`air_voxel_attenuation_simulator.html`](simulations/air_voxel_attenuation_simulator.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator.html) |
| Air Voxel Attenuation Simulator — Street Survey v10 (4K Optical Fusion) | [`air_voxel_attenuation_simulator_street_survey_v10 (3).html`](simulations/air_voxel_attenuation_simulator_street_survey_v10%20%283%29.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator_street_survey_v10%20%283%29.html) |
| Air Voxel Attenuation Simulator — Street Survey v9 (Anisotropic & Tolerance) | [`street-survey-simulator-v9.html`](simulations/street-survey-simulator-v9.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/street-survey-simulator-v9.html) |
| 100 ft Visuo-Acoustic 3DGS-SLAM Simulator v6 | [`visuo_acoustic_3dgs_simulator-v6.html`](simulations/visuo_acoustic_3dgs_simulator-v6.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/visuo_acoustic_3dgs_simulator-v6.html) |
| 100 ft Visuo-Acoustic 3DGS-SLAM Interactive Simulator (v5) | [`visuo_acoustic_3dgs_simulator-v5.html`](simulations/visuo_acoustic_3dgs_simulator-v5.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/visuo_acoustic_3dgs_simulator-v5.html) |
| 100 ft Visuo-Acoustic 3DGS-SLAM Interactive Simulator (v3) | [`visuo_acoustic_3dgs_simulator-v3.html`](simulations/visuo_acoustic_3dgs_simulator-v3.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/visuo_acoustic_3dgs_simulator-v3.html) |
| 100 ft Visuo-Acoustic 3DGS-SLAM Simulator (v2 - Horizontal & Vertical Resolution) | [`visuo_acoustic_3dgs_simulator-v2.html`](simulations/visuo_acoustic_3dgs_simulator-v2.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/visuo_acoustic_3dgs_simulator-v2.html) |
| 100ft Visuo-Acoustic 3DGS-SLAM Interactive Simulator | [`visuo_acoustic_3dgs_simulator.html`](simulations/visuo_acoustic_3dgs_simulator.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/visuo_acoustic_3dgs_simulator.html) |

## Key Components

### `simulations/` — Code, Simulators & Hardware Config
| File | Description |
|------|-------------|
| `visuo_acoustic_3dgs_simulator-v*.html` | Interactive browser-based 100 ft Visuo-Acoustic 3D Gaussian Splatting SLAM simulator (multiple iterations) |
| `air_voxel_attenuation_simulator*.html` | 3D air-voxel acoustic attenuation modelling & visualization |
| `3d_air_voxel_acoustic_attenuation_simulator_v12.html` | Latest consolidated 3D attenuation simulator |
| `unified_civil_surveying_cli.py` | **Main CLI** — unified entry point merging all four engine modes: wave-bench, cam-fusion, realtime vector engine, and Jetson TensorRT export |
| `jetson_field_surveying_hud.py` | ROS 2 / MAVLink RTK field application with live Three.js 3D operator HUD, ArduSimple simpleRTK3B GNSS/IMU ingestion, and rolling DXF stream writer |
| `realtime_vector_engine.py` | GPU adaptive quadtree + dual contouring QEF vector surface engine with incremental spatial tile caching and async DXF streaming |
| `awr2243_79ghz_4ghz_bw.lua` | TI mmWave Studio Lua config for AWR2243BOOST + DCA1000EVM — 77–81 GHz full 4.0 GHz bandwidth with external 1PPS/GPS hardware triggering |
| `awr2243_100ft_bench.lua` | TI mmWave Studio Lua config for the 100 ft bench test: 3.5 GHz sampled, 140 ft maximum range. Not yet run on hardware |

### `paper/` — Research & Documentation
| File | Description |
|------|-------------|
| [`MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md`](paper/MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md) | **Master Technical Paper** — unified governing equations, 6 wave-physics modules & 12 worked numerical solutions |
| [`PAPER_ANALYSIS_AND_RECOMMENDATIONS.md`](paper/PAPER_ANALYSIS_AND_RECOMMENDATIONS.md) | **Paper Audit & Recommendations** — cross-paper synthesis, gap analysis & `r3` / `code/python/` upgrades |
| [`MASTER_WORKED_SOLUTIONS.xlsx`](paper/MASTER_WORKED_SOLUTIONS.xlsx) | **Worked Solutions Workbook** — formula-driven Excel spreadsheet for all 12 problems + 100 ft link-budget sweep |
| [`MASTER_WORKED_SOLUTIONS.ipynb`](paper/MASTER_WORKED_SOLUTIONS.ipynb) | **Worked Solutions Notebook** — executable Jupyter notebook verifying Problems 1–12 with SNR & thermal tomography plots |
| [`SEMINAR_SIMPLE_CONCEPTS.md`](paper/SEMINAR_SIMPLE_CONCEPTS.md) | **Seminar Teaching Guide** — plain-English core concepts, intuition & 10-minute live simulator demo script |
| `airborne_acoustic_visual_3dgs_slam.pdf` | Research paper: Airborne Acoustic-Visual 3DGS-SLAM |
| `acoustic_visual_sync_paper.pdf` | Acoustic-visual synchronization methodology paper |
| `unified_100ft_acoustic_visual_3dgs_slam_v2.pdf` | Unified 100 ft benchmark paper |
| `Wave_Space_Acoustic_Civil_Surveying_Complete_Monograph.pdf` | Complete monograph on wave-space acoustic civil surveying |
| `Field_Calibration_and_Commissioning_Checklist.pdf` | Field calibration & commissioning checklist |
| `DIY_mmWave_SAR_LevelSet_Mapping_Package.pdf` | DIY mmWave SAR level-set mapping guide |
| `DIY_mmWave_SAR_Code_and_BOM.xlsx` | Bill of materials and code reference for the ~\$680 DIY mmWave SAR rig |
| `Complete_3D_Vector_Surveying_Compendium_and_Chat_Archive.pdf` | Full project compendium and development archive |

---

## Engine Modes (via `unified_civil_surveying_cli.py`)

```bash
# Run all benchmarks end-to-end
python simulations/unified_civil_surveying_cli.py --mode all

# Real-time GPU adaptive quadtree + dual contouring vector engine
python simulations/unified_civil_surveying_cli.py --mode realtime --interval 0.25 --depth 5

# Camera-guided edge-locked acoustic neural SDF (~$680 BOM)
python simulations/unified_civil_surveying_cli.py --mode cam-fusion --smoke 0.15

# NVIDIA Jetson Orin Nano FP16 / TensorRT export & benchmark
python simulations/unified_civil_surveying_cli.py --mode jetson-trt
```

## Field Deployment (Jetson HUD)

```bash
# Bench test with simulated RTK rover + live 3D browser HUD
python simulations/jetson_field_surveying_hud.py --sim-rtk --port 8080

# Live field: ArduSimple simpleRTK3B over UART
python simulations/jetson_field_surveying_hud.py --serial-port /dev/ttyTHS1 --baud 921600 --port 8080

# Live field: MAVLink UDP from flight/rover controller
python simulations/jetson_field_surveying_hud.py --mavlink udp:0.0.0.0:14550 --port 8080
```

## Radar Bench Test

Measures the range to a corner reflector. The script is tested on simulated captures only, not yet on a real radar.

1. Tape or survey the distance from the radar to the reflector.
2. Edit the settings at the top of `simulations/awr2243_100ft_bench.lua` and run it in mmWave Studio. Use a new file name for each distance.
3. Read each capture:

```bash
python code/python/radar_range.py bench_50ft.bin --distance-ft 50 --plot bench_50ft.png
```

4. The radar adds a small constant delay. Measure it at one distance, then subtract it at the others with `--offset-mm`.
5. To compare with the simulator, add `--scene park --checkpoints simulations/realistic_environments/measured_checkpoints.csv`.

Run the tests with `python -m pytest code/python/test_radar_range.py`.

## Dependencies

```bash
pip install -r requirements.txt
# Optional: pymavlink, rclpy (ROS 2)
```

## Hardware

- **Radar:** TI AWR2243BOOST + DCA1000EVM (77–81 GHz, 4 GHz BW, 37.5 mm range resolution)
- **Compute:** NVIDIA Jetson Orin Nano (FP16 / TensorRT)
- **GNSS/IMU:** ArduSimple simpleRTK3B (RTK-fixed)
- **Approximate BOM:** ~\$680

## License

All code, simulators, and configuration scripts in this repository are licensed under the **MIT License** — see [`LICENSE`](LICENSE) for full terms.

Research papers, figures, workbooks, and course/seminar documentation in `paper/` are licensed under CC BY-NC-ND 4.0 (non-commercial sharing with attribution, no derivatives).
