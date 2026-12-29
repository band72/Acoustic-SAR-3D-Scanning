# Acoustic-SAR-3D-Scanning

**3D Civil Surveying via Acoustic SAR, mmWave Radar, and Neural Signed Distance Fields**

A complete source-available toolkit for sub-inch civil-engineering terrain surveying that replaces traditional LiDAR point clouds with continuous Neural Signed Distance Fields (SDF), fusing airborne acoustic sensing, 79 GHz mmWave SAR (TI AWR2243), and camera-guided edge locking — all running in real time on NVIDIA Jetson Orin Nano. For full governing equations, wave-physics modules, and 12 step-by-step worked numerical solutions, read the **[Master Technical Paper & Worked Problem-Solving Guide](paper/MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md)**.

<a href="https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/forest.html"><img src="docs/realistic-environments.webp" alt="Simulated survey rover scanning a forest, park, city street and office with points appearing on each surface" width="98%"></a>

**Run the live simulation:** [Forest](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/forest.html) · [Park](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/park.html) · [City](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/city.html) · [Office and warehouse](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/office_warehouse.html). Each one starts scanning as soon as it opens.

<img src="docs/acoustic-voxel-sim.gif" alt="3D Acoustic Simulation" width="98%">
<img src="docs/ccet-gfb-v4-overview.png" alt="3D Acoustic Simulation" width="98%">
<img src="docs/ccet-gfb-v4-object-labels.png" alt="3D Acoustic Simulation" width="98%">

<img src="docs/ccet-gfb-3d-sim.gif" alt="CCET GFB 3D Simulation" width="98%">

<a href="https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/"><img src="docs/realistic-environments-main-page.jpg" alt="Main page of the realistic scanning simulations, with forest, park, city, and office and warehouse scenes to choose from" width="98%"></a>

<a href="https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/radar_odometry/"><img src="docs/radar-odometry.webp" alt="Radar odometry simulator: a car drives around a city block while its estimated path is drawn beside the true path, next to a chart of Doppler speed against direction" width="98%"></a>

**[Run the radar odometry simulator](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/radar_odometry/):** a car tracks its own path using radar, a camera, an IMU and RTK. Compare thirteen methods on simulated scans, in clear weather, fog and darkness. With all four sensors and the whole drive solved together, the finished path is about 1 cm off on average in simulation. To run the same method on Linux, use [Rig fusion](rig_fusion/README.md). Learn the math from the [tutorial](https://band72.github.io/Acoustic-SAR-3D-Scanning/paper/worked_solutions/four_sensor_math_tutorial.html) or the [paper with worked solutions](https://band72.github.io/Acoustic-SAR-3D-Scanning/paper/papers/radar_motion_tracking_worked_solutions.html).

## Project Status & Roadmap

**Current stage: simulation and theory.** This repository contains no real sensor measurements yet, so every accuracy figure in this repository is a design target or a simulation result.

| Milestone | What it delivers | Tasks done | Status |
|---|---|:---:|---|
| **Realistic simulations** | Forest, park, city, and office and warehouse scenes, with a results table ready for real test data | – | ✅ Done |
| **M0** Software runs cleanly | Every command-line mode runs from a fresh install, checked automatically | 6 of 6 | 🟡 Waiting for the first CI run |
| **M1** Theory corrected | Signal-strength calculations and worked problems pass tests | 1 of 6 | 🟡 In progress |
| **M2** Fair simulation benchmark | The model reconstructs terrain it has not seen before | 0 of 4 | ⚪ Not started |
| **M3** Bench tests | First real radar range errors, at three or more distances | 3 of 6 | 🟡 In progress |
| **M4** Moving radar scan | Image sharpness measured and compared with theory | 0 of 3 | ⚪ Not started |
| **M5** Field survey | Real error against points surveyed with a total station | 0 of 3 | ⚪ Not started |
| **M6** Data and results published | Every reported number traces to a data file and a script | 0 of 5 | ⚪ Not started |

Last updated: December 27, 2026. See the **[roadmap](ROADMAP.md)** for the full to-do list.

## Interactive Simulations (`simulations/`)

Current versions, all on the **[project website](https://band72.github.io/Acoustic-SAR-3D-Scanning/)**. Earlier versions are in the **[archive](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/archive/)**.

| Simulation | File | View |
|---|---|---|
| **Realistic environments: forest, park, city, office and warehouse** | [`realistic_environments/`](simulations/realistic_environments/) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/realistic_environments/) |
| Radar odometry: a car tracks its own path | [`radar_odometry/`](simulations/radar_odometry/) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/radar_odometry/) |
| Indoor mapping with sound, radar and camera (r3) | [`3d_acoustic_voxel_gaussian_splat_simulation_r3.html`](simulations/3d_acoustic_voxel_gaussian_splat_simulation_r3.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_acoustic_voxel_gaussian_splat_simulation_r3.html) |
| Indoor wave physics and path planning (CCET-GFB v8.1) | [`ccet_gfb_v8.1_3d_wave_physics_slam_simulation.html`](simulations/ccet_gfb_v8.1_3d_wave_physics_slam_simulation.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/ccet_gfb_v8.1_3d_wave_physics_slam_simulation.html) |
| Sound loss in air (v13) | [`3d_air_voxel_acoustic_attenuation_simulator_v13.html`](simulations/3d_air_voxel_acoustic_attenuation_simulator_v13.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/3d_air_voxel_acoustic_attenuation_simulator_v13.html) |
| Street survey (v10) | [`air_voxel_attenuation_simulator_street_survey_v10 (3).html`](simulations/air_voxel_attenuation_simulator_street_survey_v10%20%283%29.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/air_voxel_attenuation_simulator_street_survey_v10%20%283%29.html) |
| Building and parking lot, plan view (v6) | [`visuo_acoustic_3dgs_simulator-v6.html`](simulations/visuo_acoustic_3dgs_simulator-v6.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/visuo_acoustic_3dgs_simulator-v6.html) |
| Sensing through a wall | [`gemini-code-1796262347775.html`](simulations/gemini-code-1796262347775.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/gemini-code-1796262347775.html) |
| SAR survey and radio wave lab | [`phase_1_coherent_phasor_fresnel_core.html`](simulations/phase_1_coherent_phasor_fresnel_core.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/phase_1_coherent_phasor_fresnel_core.html) |
| SAR voxel chamber | [`sar_volumetric_voxel_2d_3d_gaussian_splatting_simulation.html`](simulations/sar_volumetric_voxel_2d_3d_gaussian_splatting_simulation.html) | [Launch](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/sar_volumetric_voxel_2d_3d_gaussian_splatting_simulation.html) |

## Key Components

| Folder | Contents |
|---|---|
| [`radar_sar_suite/`](radar_sar_suite/) | **Radar SAR Suite**: turns a slider scan from an AWR2243 radar into a focused image and compares it with surveyed points. Runs on your computer and opens in your browser: `python -m radar_sar_suite`. Tested on simulated recordings only |
| [`rig_fusion/`](rig_fusion/README.md) | **Rig fusion**: a Linux program that works out a car's path from radar, camera, IMU and RTK data. Use it from the command line or from a browser on a phone, tablet or desktop. It includes the [sensor programs](rig_fusion/SENSORS.md) that read the four sensors. Tested on simulated drives only |
| [`code/python/`](code/python/) | Command-line tools, field display and radar capture reader |
| [`simulations/`](simulations/) | Browser simulators and radar setup scripts |
| [`paper/`](paper/README.md) | Papers, worked solutions and hardware guides |

### `code/python/` — Python Tools
| File | Description |
|------|-------------|
| `unified_civil_surveying_cli.py` | **Main CLI** — unified entry point merging all four engine modes: wave-bench, cam-fusion, realtime vector engine, and Jetson TensorRT export |
| `jetson_field_surveying_hud.py` | ROS 2 / MAVLink RTK field application with live Three.js 3D operator HUD, ArduSimple simpleRTK3B GNSS/IMU ingestion, and rolling DXF stream writer |
| `realtime_vector_engine.py` | GPU adaptive quadtree + dual contouring QEF vector surface engine with incremental spatial tile caching and async DXF streaming |
| `visuo_acoustic_3dgs_physics.py` | Sound absorption (full ISO 9613-1) and 100 ft signal calculations |
| `radar_range.py` | Reads a radar capture and reports the range to a reflector |

### `simulations/` — Radar Setup Scripts
| File | Description |
|------|-------------|
| `awr2243_79ghz_4ghz_bw.lua` | TI mmWave Studio script for the moving SAR scan with AWR2243BOOST + DCA1000EVM: 3.17 GHz sampled, 4.7 cm range resolution, 79 ft maximum range, each frame started by a GPS pulse. The file name says 4 GHz, but that much cannot be sampled within the chip's limits. Not yet run on hardware |
| `awr2243_100ft_bench.lua` | TI mmWave Studio Lua config for the 100 ft bench test: 3.15 GHz sampled, 140 ft maximum range. Not yet run on hardware |
| `awr2243_path_tracking.lua` | TI mmWave Studio script for [Rig fusion](rig_fusion/SENSORS.md): 10 scans a second, 60 m maximum range, speeds up to 43 km/h, each scan started by the timing board. Not yet run on hardware |

### `paper/` — Research & Documentation

See the [paper folder index](paper/README.md) for everything.

| File | Description |
|------|-------------|
| [`MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md`](paper/MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md) | **Master Technical Paper** — unified governing equations, 6 wave-physics modules & 12 worked numerical solutions |
| [`notes/PAPER_ANALYSIS_AND_RECOMMENDATIONS.md`](paper/notes/PAPER_ANALYSIS_AND_RECOMMENDATIONS.md) | **Paper Audit & Recommendations** — cross-paper synthesis, gap analysis & `r3` / `code/python/` upgrades |
| [`worked_solutions/MASTER_WORKED_SOLUTIONS.xlsx`](paper/worked_solutions/MASTER_WORKED_SOLUTIONS.xlsx) | **Worked Solutions Workbook** — formula-driven Excel spreadsheet for all 12 problems + 100 ft link-budget sweep |
| [`worked_solutions/MASTER_WORKED_SOLUTIONS.ipynb`](paper/worked_solutions/MASTER_WORKED_SOLUTIONS.ipynb) | **Worked Solutions Notebook** — executable Jupyter notebook verifying Problems 1–12 with SNR & thermal tomography plots |
| [`notes/SEMINAR_SIMPLE_CONCEPTS.md`](paper/notes/SEMINAR_SIMPLE_CONCEPTS.md) | **Seminar Teaching Guide** — plain-English core concepts, intuition & 10-minute live simulator demo script |
| [`papers/radar_motion_tracking_worked_solutions.pdf`](paper/papers/radar_motion_tracking_worked_solutions.pdf) | How a car can track its own motion with radar, with 27 worked examples and practice problems ([web version](https://band72.github.io/Acoustic-SAR-3D-Scanning/paper/papers/radar_motion_tracking_worked_solutions.html)) |
| [`worked_solutions/four_sensor_math_tutorial.pdf`](paper/worked_solutions/four_sensor_math_tutorial.pdf) | The math of a four-sensor car: ten ideas, each taught once with matrices and once with simple arithmetic, with 50 problems and full solutions ([web version](https://band72.github.io/Acoustic-SAR-3D-Scanning/paper/worked_solutions/four_sensor_math_tutorial.html)) |
| [`papers/airborne_acoustic_visual_3dgs_slam.pdf`](paper/papers/airborne_acoustic_visual_3dgs_slam.pdf) | Research paper: Airborne Acoustic-Visual 3DGS-SLAM |
| [`papers/acoustic_visual_sync_paper.pdf`](paper/papers/acoustic_visual_sync_paper.pdf) | Acoustic-visual synchronization methodology paper |
| [`papers/unified_100ft_acoustic_visual_3dgs_slam_v2.pdf`](paper/papers/unified_100ft_acoustic_visual_3dgs_slam_v2.pdf) | Unified 100 ft benchmark paper |
| [`papers/Wave_Space_Acoustic_Civil_Surveying_Complete_Monograph.pdf`](paper/papers/Wave_Space_Acoustic_Civil_Surveying_Complete_Monograph.pdf) | Complete monograph on wave-space acoustic civil surveying |
| [`hardware/four_sensor_rig_schematic.pdf`](paper/hardware/four_sensor_rig_schematic.pdf) | Schematic, wire list and build order for a radar, camera, IMU and RTK rig (design only, not built yet) |
| [`hardware/Field_Calibration_and_Commissioning_Checklist.pdf`](paper/hardware/Field_Calibration_and_Commissioning_Checklist.pdf) | Field calibration & commissioning checklist |
| [`hardware/DIY_mmWave_SAR_LevelSet_Mapping_Package.pdf`](paper/hardware/DIY_mmWave_SAR_LevelSet_Mapping_Package.pdf) | DIY mmWave SAR level-set mapping guide |
| [`hardware/DIY_mmWave_SAR_Code_and_BOM.xlsx`](paper/hardware/DIY_mmWave_SAR_Code_and_BOM.xlsx) | Bill of materials and code reference for the ~$2,140 DIY mmWave SAR rig |
| [`archive/Complete_3D_Vector_Surveying_Compendium_and_Chat_Archive.pdf`](paper/archive/Complete_3D_Vector_Surveying_Compendium_and_Chat_Archive.pdf) | Full project compendium and development archive |

---

## Engine Modes (via `unified_civil_surveying_cli.py`)

```bash
# Run all benchmarks end-to-end
python code/python/unified_civil_surveying_cli.py --mode all

# Real-time GPU adaptive quadtree + dual contouring vector engine
python code/python/unified_civil_surveying_cli.py --mode realtime --interval 0.25 --depth 5

# Camera-guided edge-locked acoustic neural SDF (~$680 BOM)
python code/python/unified_civil_surveying_cli.py --mode cam-fusion --smoke 0.15

# NVIDIA Jetson Orin Nano FP16 / TensorRT export & benchmark
python code/python/unified_civil_surveying_cli.py --mode jetson-trt
```

## Field Deployment (Jetson HUD)

```bash
# Bench test with simulated RTK rover + live 3D browser HUD
python code/python/jetson_field_surveying_hud.py --sim-rtk --port 8080

# Live field: ArduSimple simpleRTK3B over UART
python code/python/jetson_field_surveying_hud.py --serial-port /dev/ttyTHS1 --baud 921600 --port 8080

# Live field: MAVLink UDP from flight/rover controller
python code/python/jetson_field_surveying_hud.py --mavlink udp:0.0.0.0:14550 --port 8080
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

Run the tests with `python -m pytest code/python` and `python -m pytest radar_sar_suite/tests`. The [Rig fusion guide](rig_fusion/README.md) covers its own tests.

## Dependencies

```bash
pip install -r requirements.txt
# Optional: pymavlink, rclpy (ROS 2)
```

## Hardware

- **Radar:** TI AWR2243BOOST + DCA1000EVM (77–80.5 GHz sweep, 3.17 GHz sampled, 4.7 cm range resolution)
- **Compute:** NVIDIA Jetson Orin Nano (FP16 / TensorRT)
- **GNSS/IMU:** ArduSimple simpleRTK3B (RTK-fixed)
- **Approximate BOM:** ~$2,140 for the radar rig, from the [parts list](paper/hardware/DIY_mmWave_SAR_Code_and_BOM.xlsx). A camera, IMU and timing board are not included

## License

- **Code and simulators:** [MIT License with the Commons Clause](LICENSE). You may use, change and share them for free, including inside a company. You may not sell them, or sell a product or service whose value comes mainly from them.
- **Papers, workbooks and notes in `paper/`:** [CC BY-NC-ND 4.0](paper/LICENSE.md). You may share them with credit, for non-commercial purposes, without changes.

Material by others, such as the Texas Instruments guides, keeps its owner's terms. Earlier versions stay under the terms they were released with.
