# Paper folder

Start with the **[master technical paper](MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md)**. No figure in this folder comes from a real sensor measurement yet: accuracy numbers are design targets, calculations or simulations.

| Folder | Contents |
|---|---|
| [papers/](papers/) | Research papers: acoustic-visual synchronization, airborne SLAM, unified 100 ft v2, wave-space monograph, indoor SAR, [radar motion tracking with worked solutions](papers/radar_motion_tracking_worked_solutions.pdf) |
| [worked_solutions/](worked_solutions/) | Notebooks, spreadsheets and study guides with worked problems, including [the math of a four-sensor car](worked_solutions/four_sensor_math_tutorial.pdf), taught with matrices and with simple arithmetic |
| [hardware/](hardware/) | DIY SAR build package and parts list, calibration checklist, TI's AWR2243 board guide |
| [notes/](notes/) | Seminar guide, analysis of the papers, plan for improving the SAR model |
| [references/](references/) | Articles and saved chats by others, kept for background |
| [archive/](archive/) | Older project archives and compendiums |

Your use of these files is covered by [CC BY-NC-ND 4.0](LICENSE.md), except material by others.

## Known to be out of date

- These PDFs still use an old, too-low value for sound absorption in air: both boundary-condition study guides in `worked_solutions/` and the unified 100 ft paper in `papers/`. With the full ISO 9613-1 formula, the acoustic signal margin at 100 ft is −2.2 dB, not about +11.8 dB.
- Several PDFs and Word files give the radar 4 GHz of bandwidth. The project's radar profiles use about 3.2 GHz, which gives 4.7–4.8 cm range resolution.
