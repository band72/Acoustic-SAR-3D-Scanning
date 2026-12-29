# Project Roadmap: Recommendations, To-Do Chart & Milestones

**Status, 2026-12-27:** simulation and theory stage. The repository contains no measured sensor data yet, so accuracy figures elsewhere in it are design targets or simulation outputs.

**Main recommendation:** stop adding simulators for now. Repair the benchmark, correct the link budget, then measure one corner reflector with the radar. That gives the paper its first real result.

## Milestones

```mermaid
flowchart LR
  M0["M0<br/>Repo runs cleanly"] --> M1["M1<br/>Theory corrected"]
  M0 --> M2["M2<br/>Honest simulation benchmark"]
  M1 --> M3["M3<br/>Static bench data"]
  M2 --> M3
  M3 --> M4["M4<br/>Moving SAR pass"]
  M4 --> M5["M5<br/>Field survey vs. ground truth"]
  M2 --> M6["M6<br/>Data & Results in paper"]
  M3 --> M6
  M5 --> M6
```

| Milestone | Done when | Target date | Status |
|---|---|---|---|
| **M0** Repo runs cleanly | Every CLI mode runs from a fresh install, checked by CI | _set_ | ◐ Waiting for the first CI run |
| **M1** Theory corrected | Link budget and worked problems pass unit tests | _set_ | ◐ In progress |
| **M2** Honest simulation benchmark | The model reconstructs terrain it has no prior knowledge of | _set_ | ☐ Not started |
| **M3** Static bench data | Reflector range error reported at 3 or more distances, raw data archived | _set_ | ◐ In progress |
| **M4** Moving SAR pass | Focused reflector width measured and compared with theory | _set_ | ☐ Not started |
| **M5** Field survey | Error against total-station checkpoints reported | _set_ | ☐ Not started |
| **M6** Data & Results published | Every reported number traces to a file and a script | _set_ | ☐ Not started |

M6 can start as soon as M2 is done: publish simulation results first, labeled as simulation, then add M3–M5.

## To-Do Chart

Priority: **P1** blocks a milestone, **P2** is important, **P3** is cleanup.

| Done | ID | Task | Milestone | Priority | Needs |
|:---:|---|---|---|:---:|---|
| ☑ | 0.1 | Fix the broken string literals in `unified_civil_surveying_cli.py` (first at line 128; both copies) | M0 | P1 | – |
| ☑ | 0.2 | Add `requirements.txt`, including the missing `onnx` dependency | M0 | P1 | – |
| ☑ | 0.3 | Add a CI job that runs each CLI mode (`.github/workflows/ci.yml`, not yet run on GitHub) | M0 | P1 | 0.1, 0.2 |
| ☑ | 0.4 | Keep one copy of each script, in `code/python/` | M0 | P2 | 0.1 |
| ☑ | 0.5 | Fix the simulator link in the master paper, which returns 404 because of the repo name's capitalization | M0 | P2 | – |
| ☑ | 0.6 | Move superseded simulator versions to `simulations/archive/`; list only current versions in the README | M0 | P3 | – |
| ☑ | 1.1 | Replace the absorption approximation with the full ISO 9613-1 formula (Python code only; the older browser simulators still use the approximation) | M1 | P1 | – |
| ☐ | 1.2 | Redo the 100 ft link budget; choose a new frequency, source level or maximum range | M1 | P1 | 1.1 |
| ☐ | 1.3 | Rework Problem 10 and the 25 Hz Doppler threshold | M1 | P1 | – |
| ☑ | 1.4 | Reconcile the ~$680 cost with the $2,140 parts list | M1 | P1 | – |
| ☐ | 1.5 | State separate targets for resolution, relative accuracy and absolute accuracy | M1 | P1 | – |
| ☐ | 1.6 | Turn the 12 worked problems into unit tests | M1 | P2 | 1.1, 1.3 |
| ☐ | 2.1 | Remove the hard-coded terrain from `EdgeLockedTerrainSDF` (CLI, vector engine and HUD) | M2 | P1 | 0.1 |
| ☐ | 2.2 | Train on simulated echoes, not on the true elevations | M2 | P1 | 2.1 |
| ☐ | 2.3 | Test on terrain the model has not seen, over several random seeds | M2 | P1 | 2.2 |
| ☐ | 2.4 | Compare against a simple baseline and against each sensor alone | M2 | P1 | 2.3 |
| ☑ | 3.1 | Add a DCA1000 capture reader and range-FFT script to `code/python/` | M3 | P1 | 0.4 |
| ☑ | 3.2 | Add a radar profile that reaches 100 ft (`awr2243_100ft_bench.lua`, not yet run on hardware) | M3 | P1 | – |
| ☐ | 3.3 | Complete Steps 1–3 of the calibration checklist | M3 | P1 | – |
| ☐ | 3.4 | Measure a corner reflector at 25, 50 and 100 ft, with 30 or more captures each | M3 | P1 | 3.1–3.3 |
| ☐ | 3.5 | Measure acoustic SNR against range, logging temperature and humidity | M3 | P2 | 1.2 |
| ☑ | 3.6 | Fix `awr2243_79ghz_4ghz_bw.lua`: `ProfileConfig` has 16 values instead of 18, the ramp ends at 81.32 GHz (limit 80.5, from TI's errata), and the data settings are for a two-lane chip (fixed, not yet run on hardware) | M3 | P1 | – |
| ☐ | 4.1 | Do a rail or slider SAR pass before any vehicle pass | M4 | P1 | 3.4 |
| ☐ | 4.2 | Implement backprojection and autofocus; report focused width | M4 | P1 | 4.1 |
| ☐ | 4.3 | Repeat on a moving rover and quantify the position-error penalty | M4 | P2 | 4.2 |
| ☐ | 5.1 | Survey a test site with a total station, using 20 or more checkpoints | M5 | P1 | – |
| ☐ | 5.2 | Scan the site with the rig and with a LiDAR or photogrammetry reference | M5 | P1 | 4.3, 5.1 |
| ☐ | 5.3 | Repeat in degraded conditions (dark, fog, glass) | M5 | P2 | 5.2 |
| ☐ | 6.1 | Create `data/` with a README describing format, units, site, date and hardware | M6 | P1 | – |
| ☐ | 6.2 | Write Data & Results from M2 output, labeled as simulation | M6 | P1 | 2.4, 6.1 |
| ☐ | 6.3 | Add bench and field results | M6 | P1 | 3.4, 5.2 |
| ☐ | 6.4 | Add Related Work, Limitations and Conclusion | M6 | P2 | 6.2 |
| ☐ | 6.5 | Replace "Solved" in the failure-mode matrix with measured outcomes | M6 | P2 | 6.3 |

## Findings Behind the Recommendations

### 1. The main CLI did not start (fixed)

`unified_civil_surveying_cli.py` raised a `SyntaxError` at line 128. The string literals are now repaired and the first three modes run. The fourth, `jetson-trt`, needed the unlisted `onnx` package, now in `requirements.txt`. Torch is capped below 2.16 because that release removed `torch.jit.trace`, which this mode uses.

### 2. The simulated accuracy is circular

`EdgeLockedTerrainSDF` contains the road, ditch, culvert and creek as formulas and is then trained on the true elevations. Tested with the repaired copy:

| Case | RMSE |
|---|---:|
| Untrained network, 5 seeds | 60.5–61.2 mm |
| Trained, smoke 0.10, 3 seeds | 53.6–54.0 mm |
| Trained, smoke 0.74 (camera confidence about 0%) | 53.9 mm |

Training barely matters, and removing the camera changes nothing. The figure therefore says nothing about sensor fusion. The `wave-bench` mode has a similar problem: it blurs the true surface and adds chosen noise, so its RMSE reflects those choices.

The field HUD uses the same built-in terrain and has no radar or acoustic input. **Its DXF output must not be used as survey data.**

### 3. The 100 ft acoustic link budget does not close

The code used 0.336 dB/m absorption at 21 kHz. The Python code now uses the full formula; the older browser simulators do not yet. The full ISO 9613-1 formula at 20 °C, 50% humidity and 1 atm gives about 0.565 dB/m.

| | Old value | ISO 9613-1 |
|---|---:|---:|
| Absorption over 60.96 m | 20.5 dB | 34.5 dB |
| Output SNR, point target | +11.7 dB | −2.2 dB |

Options are a lower frequency, a louder source, a longer chirp or a shorter claimed range. A large flat wall has less spreading loss than a point target, so report the two cases separately.

### 4. Other numbers to correct

- **Problem 10:** at 6.10 m the echo returns after 35.5 ms, but the chirp lasts 20 ms. The stated beat frequencies also exceed the 6 kHz sweep.
- **Doppler threshold:** a 15 ms pulse resolves about 67 Hz, so it cannot support a 25 Hz threshold. The rover's own 1.5 m/s motion can add up to 184 Hz, which must be removed first.
- **Accuracy target:** the checklist accepts RTK errors of 1.4 cm horizontal and 2.0 cm vertical, so 5–15 mm absolute accuracy is not supported. A relative target may be.
- **SAR focusing:** at 79 GHz, a quarter wavelength is 0.95 mm. RTK alone cannot track motion that finely, so autofocus or a precision rail is essential.
- **Aperture sampling:** the moving radar profile runs at 20 frames per second. At 1.5 m/s the rover moves 75 mm between frames, which leaves large gaps in the synthetic aperture.
- **Cost:** the parts list totals $2,140 (450 + 720 + 600 + 250 + 120), and the README now says so. The ~$680 figure belongs to the camera and sound rig, which has no radar; no parts list for it is in the project.

## Proposed Data & Results Section

1. **Setup:** hardware, settings, site, weather and reference instrument.
2. **Datasets:** one table row per run, with file name, date, conditions and sample count.
3. **Metrics:** bias, RMSE and 95% error for elevation; focused width for SAR; SNR against range for acoustics.
4. **Simulation results (M2):** clearly labeled, with baselines.
5. **Bench results (M3, M4):** measured against predicted.
6. **Field results (M5):** checkpoint errors, plus a comparison with LiDAR or photogrammetry.
7. **Ablation:** radar only, acoustic only, camera only and fused.
8. **Limitations and failed cases.**

Start with this table, and leave a cell blank until a measurement exists:

| Test | Reference | Samples | Predicted | Measured bias | Measured RMSE | Data file |
|---|---|---:|---:|---:|---:|---|
| Radar range, 25 ft | Total station | | | | | |
| Radar range, 50 ft | Total station | | | | | |
| Radar range, 100 ft | Total station | | | | | |
| SAR focused width, 100 ft | Theory | | 14.5 mm (4 m aperture) | | | |
| Acoustic range, 25 ft | Total station | | | | | |
| Field elevation | Total station | | | | | |
