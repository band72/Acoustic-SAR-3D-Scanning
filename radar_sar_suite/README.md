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

## How it works

- **Image:** exact backprojection. Every pixel uses the true path from transmitter to pixel to each of the four receivers. Differences between receivers are measured from the image and removed.
- **Autofocus:** finds one correction per frame that makes the brightest parts of the image sharpest.
- **Targets:** each one is located by imaging a small patch around it more finely.
- **Heights:** a target's distance changes with the slider's height, and that change gives its height. Every point comes with its expected error. A reflector at a measured position removes most of the error from placing the slider.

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

`core.py` holds the processing, `height.py` the 3D points, `simulate.py` the test recordings, `server.py` the local server and `web/` the screens. Recordings go in `data/`, which is not uploaded to GitHub. The capture reader is shared with `code/python/radar_range.py`.
