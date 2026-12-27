# Radar SAR Suite

Turns a slider scan from an AWR2243 radar into a focused image, and compares it with surveyed points. It runs on your computer and opens in your browser.

**Tested on simulated recordings only.** They use the radar's own file format, but no real recording has been processed yet.

## Start

```bash
pip install numpy scipy      # and ezdxf, to save DXF files
python -m radar_sar_suite      # from the project folder
```

To try it without a radar: **Capture**, then **Simulate and load**; **Range**, then **Calibrate**; **Image**, then **Form image**; **Compare**, then **Compare**.

Or start from a 3D scene: open **Scene**, place the slider, choose the number of passes and press **Scan**. With two or more passes at different heights, **3D** then turns them into points.

## Screens

| Screen | What it does |
|---|---|
| **Scene** | Scans a simulated forest, park, city or office with the slider |
| **Plan** | Shows the resolution, scan time and file size, warns about problems, and writes the radar's script |
| **Capture** | Loads a recording or simulates one |
| **Range** | Shows echo strength against distance, and calibrates the radar's constant delay |
| **Image** | Forms the image, corrects slider wobble with autofocus, lists the targets, saves PNG and CSV |
| **Compare** | Scores the targets against surveyed points |
| **3D** | Finds points with heights from two or more passes, and saves them as CSV, PLY or DXF |
| **Walk** | Simulates carrying the radar past a scene, and shows how good the tracking has to be |
| **Log** | Shows every step, result and warning as it happens, and saves them as text |

## How it works

- **Image:** exact backprojection. Every pixel uses the true path from transmitter to pixel to each of the four receivers. Differences between receivers are measured from the image and removed.
- **Autofocus:** finds one correction per frame that makes the brightest parts of the image sharpest.
- **Targets:** each one is located by imaging a small patch around it more finely.
- **Heights:** a target's distance changes with the slider's height, and that change gives its height. Every point comes with its expected error. A reflector at a measured position removes most of the error from placing the slider.

## Walking with the radar

**Walk** is a simulation only; real walks cannot be loaded yet. Someone carries the radar past reflectors on flat ground, bobbing 20 mm up and down. A simulated tracker, such as a laser scanner with a motion sensor, reports the path with two kinds of error:

- **Slow drift** lasts for seconds and puts points in the wrong place.
- **Quick errors** last about 0.1 s and blur the image. Autofocus removes part of them.

The walk is imaged in overlapping 60 cm pieces, which are then joined. A point must show up in at least two of them.

Typical position errors (RMSE) from three simulated 5 m walks with 6 reflectors each:

| Slow drift | Quick errors | Without autofocus | With autofocus |
|---|---|---|---|
| none | 0.25 mm | 2.2 mm | 2.2 mm |
| none | 0.5 mm | 13 mm | 5.7 mm |
| none | 1 mm | 20 mm, 5 false points | 4.7 mm |
| none | 2 mm | 35 mm, 32 false points | 10 mm, 1 false point |
| 10 mm | 0.5 mm | 17 mm | 16 mm |
| 20 mm | 0.5 mm | 32 mm | 32 mm |

All 18 reflectors were found in every row. Drift limits the accuracy, and autofocus cannot remove it. Surveyed reflectors can. Errors are RMS sizes in each direction. These walks have no turning of the radar in the hand; see below for that. Uneven ground, timing errors between tracker and radar, and echoes that bounce more than once are left out, so real walks will be worse.

### Surveyed reflectors

Reflectors with a known position along the route take most of the drift out. All pieces and points are solved together: a point seen in several pieces must land in one place, and the surveyed ones where the survey put them. Accuracy is then checked only on the reflectors that were not surveyed.

Typical errors (RMSE) with autofocus, 0.5 mm quick errors at 20 mm drift, 1 mm at 50 mm drift, and a 2 mm survey error:

| Walk | Slow drift | No survey | 2 surveyed | 3 surveyed | 4 surveyed | 6 surveyed |
|---|---|---|---|---|---|---|
| 5 m (3 walks) | 20 mm | 30 mm | 6.5 mm | 4.4 mm | 2.9 mm | |
| 5 m (3 walks) | 50 mm | 75 mm | 17 mm | 14 mm | 5.4 mm | |
| 10 m (2 walks) | 20 mm | 36 mm | 6.0 mm | 5.0 mm | 5.5 mm | 2.7 mm |
| 10 m (2 walks) | 50 mm | 91 mm | 13 mm | 9.4 mm | 11 mm | 4.1 mm |

- The correction assumes that drift changes over about 2 s. With drift twice as fast or twice as slow, 3 surveyed reflectors still gave 2 to 7 mm.
- With three or more, a wrongly surveyed reflector is reported. With only two it cannot be noticed.
- Each point shows its expected error. At 20 mm drift it is about right. At 50 mm the typical real error was up to 1.6 times larger than stated.

### Turning in the hand

The radar also turns while it is carried. This moves it around the tracker and tilts its row of receivers, so the tracker's angles are used to work out where the radar really was. Two things can go wrong: the angles are slightly off, or the distance from tracker to radar was measured badly.

Typical errors (RMSE) from three simulated 5 m walks with 3° turning, 20 mm drift, 0.5 mm quick errors, a 2 mm error in the measured tracker-to-radar distance, autofocus on:

| Angle error | Tracker to radar | No survey | 3 surveyed |
|---|---|---|---|
| none | 100 mm | 31 mm | 4.3 mm |
| 0.1° | 100 mm | 31 mm | 4.3 mm |
| 0.3° | 100 mm | 32 mm | 4.1 mm |
| 1° | 100 mm | 32 mm | 4.7 mm |
| 1° | 30 mm | 32 mm | 4.1 mm |
| angles not used | 100 mm | 37 mm, 2 false points | 8.1 mm |

All reflectors were found in every row. Differences under about 1 mm mean little with only three walks. Angles good to 1° are enough here because autofocus removes most of what they leave. Without autofocus, not using the angles gave 50 mm errors and false points on a 3 m walk even with perfect tracking. Mount the radar close to the tracker: the same angle error then moves it less.

## Limits

- The slider must be straight. A straight scan cannot tell height from distance, so targets are placed by their distance from the slider's line. Heights need passes at different heights.
- Autofocus cannot see a wobble that grows steadily along the slider. That shifts the image sideways by a few millimeters.
- Autofocus uses one correction for the whole image, so it works best with a view of about 30° or less to each side.
- A wrong slider speed stretches the image along the slider. Measured positions avoid this.
- RTK positions (about 14 mm) are too coarse for this radar. A slider scan needs about 0.24 mm, or autofocus.
- The simulator treats targets as points and leaves out multiple bounces, so real images will look rougher.

## Tests

```bash
python -m pytest radar_sar_suite/tests
```

`core.py` holds the processing, `height.py` the 3D points, `walk.py` the simulated walk, `log.py` the log, `simulate.py` the test recordings, `server.py` the local server and `web/` the screens. Recordings go in `data/`, which is not uploaded to GitHub. The capture reader is shared with `code/python/radar_range.py`.
