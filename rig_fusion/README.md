# Rig fusion

Finds a vehicle's path from radar, camera, IMU and RTK readings. It runs on Linux. You use it in a browser on that computer, a tablet or a phone, or from the command line.

**Tested on simulated drives only.** The sensor rig has not been built yet, so there are no real recordings. The solver gives the same path as the [radar odometry simulator](../simulations/radar_odometry/), which was about 1 cm off on average on its simulated streets.

## Start

You need Linux and Python 3.11 or newer. From this folder:

```bash
python3 -m venv .venv
.venv/bin/pip install .
.venv/bin/rig-fusion serve
```

Open the address it prints, go to **Drives** and run the demo. No files are needed.

### On a phone or tablet

```bash
.venv/bin/rig-fusion serve --host 0.0.0.0
```

It prints a second address and an access code. Open that address on a device in the same network and enter the code once. If the page does not open, allow port 8770 in the computer's firewall.

The connection is not encrypted. Use it on a network you trust, or through a VPN or an HTTPS proxy. Do not open the port to the internet.

## What it does

| In the browser | On the command line | |
|---|---|---|
| **Drives**: run | `rig-fusion run drive.jsonl -o results` | Solves a recorded drive and saves `path.csv` and `summary.json` |
| **Live** | `rig-fusion live --input PIPE` | Follows a drive as it happens |
| **Drives**: start recording | `rig-sensors record` | Records a drive with the sensors |
| **Check** | `rig-fusion check drive.jsonl` | Looks for lost or damaged frames without solving |
| **Settings** | `rig-fusion settings > my.toml` | Mounting positions and sensor errors; use a file with `-c my.toml` |

Lengths in the results are in centimeters. `run` ends with exit code 0 if the whole drive was solved, 1 if there was a problem and 2 if it was used wrongly.

To see the error in cm, put a surveyed path next to the log: `drive.truth.csv` beside `drive.jsonl`, with the columns `t_s,x_cm,y_cm,heading_deg`.

## The log format

One JSON object per line. The first line is a header, and each line after it holds everything measured at one radar scan:

```json
{"type":"header","format":"rig-log","version":1,"dt":0.1,"start":null}
{"type":"frame","seq":0,"t":0.0,"gyro":0.002,"rtk":[1.2,3.4,0.01],"radar":[[12.31,0.21,-7.80]],"camera":[[17,-0.35]]}
```

| Field | Meaning |
|---|---|
| `dt` | Seconds between scans |
| `start` | Starting `[x, y, heading]`, or `null` to start at the first RTK fix |
| `gps_pulses` | Optional. `true` if the scans are started in step with GPS, so RTK has no clock error to look for |
| `seq` | Number of the timing pulse. A lost scan leaves a hole in the numbers |
| `t` | Seconds, from the same clock as the pulses |
| `gyro` | Turn rate, counterclockwise |
| `rtk` | `[x, y, heading]` of the vehicle origin, or `null` when there is no fix |
| `radar` | Points: `[distance, direction, Doppler]`, Doppler positive when the distance grows |
| `camera` | Tracked features: `[number, direction]`. A feature keeps its number while it is tracked |

Units are meters, seconds and radians. x points forward, y to the left, and angles grow counterclockwise. The simulator writes such logs: `node ../simulations/radar_odometry/export_log.js loop 1 my-folder`.

## Readings from the sensors

`rig-sensors` turns the raw data of the four sensors into these lines. It has its own guide: [Sensor programs](SENSORS.md). To try it without any sensors, with simulated raw data:

```bash
.venv/bin/pip install ".[sensors]"
.venv/bin/rig-sensors simulate my-recording
.venv/bin/rig-fusion serve --sensors my-recording      # then Drives > Start recording
```

## Live readings

Any program that writes these lines can feed it:

```bash
your-sensor-program | rig-fusion live -o results --record drive.jsonl
```

Each position is printed as one line of JSON. Ctrl+C or a stop signal finishes the drive and saves it. `--record` keeps the readings, so you can solve them again with other settings.

### Run it as a service

This starts the program with the computer and shows live drives in the browser.

```bash
sudo useradd --system --shell /usr/sbin/nologin rig-fusion
sudo python3 -m venv /opt/rig-fusion
sudo /opt/rig-fusion/bin/pip install .
sudo cp packaging/rig-fusion.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now rig-fusion
journalctl -u rig-fusion        # shows the address and the access code
```

Add the user that runs your sensor program to the group `rig-fusion`, and let that program write to `/run/rig-fusion/frames`. Closing the pipe ends a drive. It is then solved and saved in `/var/lib/rig-fusion`, and the program waits for the next one.

#### Record with the service

With the sensors connected to the same computer, the service can record drives itself:

```bash
sudo /opt/rig-fusion/bin/pip install ".[sensors]"
sudo install -D -m 0644 sensors.toml /etc/rig-fusion/sensors.toml
sudo install -D -m 0644 packaging/sensors.conf /etc/systemd/system/rig-fusion.service.d/sensors.conf
sudo cp packaging/60-rig-sensors.rules /etc/udev/rules.d/
sudo systemctl daemon-reload
sudo systemctl restart rig-fusion
```

## When data goes wrong

| What happens | What the program does |
|---|---|
| A line cannot be read | Skips it and counts it as a lost scan |
| Up to 5 scans in a row are lost | Carries the speed on and bridges the gap (the limit is a setting) |
| More are lost, or the numbers run backwards | Ends the drive there, solves what it has and gives the reason |
| RTK reports a false position | Gives it less say the worse it fits the other readings |
| A truck fills the radar's view | Ignores speeds that the vehicle could not have reached |

## How it works

| File | Job |
|---|---|
| `frames.py` | Reads and checks the log format |
| `doppler.py` | Finds the forward speed most radar points agree on |
| `fusion.py` | Follows the drive scan by scan, bridges lost scans |
| `solver.py` | Adjusts all poses at once; also finds the gyroscope's steady error and both clock errors |
| `session.py` | One drive, from first line to results |
| `cli.py`, `server.py`, `web/` | Command line and browser |

While driving, it solves the last 1200 scans (2 minutes at 10 per second) once a second. At the end it solves the whole drive again. On the 12-thread desktop used for testing, a live solve took at most 0.23 s, and the final solve of a 6.5-minute drive took 1 s.

The math is explained step by step in the [tutorial](../paper/worked_solutions/four_sensor_math_tutorial.pdf).

## Tests

```bash
.venv/bin/pip install -e ".[dev,browser,sensors]"
.venv/bin/pytest                # needs Node.js for the simulator comparison, and Chrome for the screens
.venv/bin/ruff check . && .venv/bin/mypy
```

The tests compare the solver with the simulator's own JavaScript, damage and drop data on purpose, stop the program in the middle of a drive, and use the browser page at eight screen sizes from a small phone to a desktop. The sensor programs run on simulated raw data, with stand-ins for the capture card, the IMU and the timing board.
