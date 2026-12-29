# Sensor programs

`rig-sensors` reads the radar, camera, IMU, RTK receiver and timing board. It joins their readings into the [log](README.md#the-log-format) that Rig fusion solves.

**Not yet run on real sensors.** The rig has not been built. The programs follow the makers' documents, and were tested with simulated raw data and with stand-ins for the devices.

## Try it without sensors

You need a C compiler and the Python headers for the package `spidev` (`sudo apt install build-essential python3-dev`). From this folder:

```bash
python3 -m venv .venv
.venv/bin/pip install ".[sensors]"
.venv/bin/rig-sensors simulate my-recording          # raw data of a made-up drive, about 12 MB per second
.venv/bin/rig-fusion serve --sensors my-recording
```

In the browser, open **Drives** and press **Start recording**. The recording plays in place of the sensors, at the speed at which it was made. On this 20-second drive the solved path is within about 1 cm.

## The parts it expects

The [schematic](../paper/hardware/four_sensor_rig_schematic.pdf) shows the wiring.

| Part | What the program supports | Connection |
|---|---|---|
| Radar | TI AWR2243BOOST with a DCA1000EVM capture card | Ethernet, computer address 192.168.33.30 |
| RTK receiver | Septentrio mosaic-H, as on the simpleRTK3B Heading, with two antennas | Serial port |
| Camera | Any camera with a trigger input that Linux shows as `/dev/video…` and that gives gray or color pictures | USB or CSI |
| IMU | TDK ICM-42688-P | SPI |
| Timing board | Raspberry Pi Pico | USB |

The schematic left the IMU and the timing board open. The ICM-42688-P and the Pico are choices made for these programs. Another IMU needs changes in `imu.py` and `devices.py`.

Mount the radar and the camera on the vehicle's center line, facing forward. The solver assumes that.

## Set it up

### 1. Timing board

It starts every radar scan and every picture, ten times a second, in step with the GPS pulse.

1. Install MicroPython on the Pico. Then copy the program to it: `mpremote cp firmware/timing_board/main.py :main.py`
2. Connect the pins. All parts share one ground, and all signals are 3.3 V.

| Pico pin | Goes to |
|---|---|
| GP2 | Pulse output of the RTK receiver |
| GP3 | SYNC_IN of the radar (J5 pin 9) |
| GP4 | Trigger input of the camera. Check which voltage it takes |
| GP5 | PGOOD of the radar (J5 pin 14). No pulses are sent before the radar has power |

3. Before you connect the radar and the camera, check GP3 and GP4 with an oscilloscope. The radar's pulse must be 1 µs long. TI allows 25 ns to 4 µs.

### 2. RTK receiver

Send these commands, for example in the receiver's web page under **Admin > Expert Console**:

```
setCOMSettings, COM1, baud921600
setSBFOutput, Stream1, COM1, PVTGeodetic+AttEuler, msec50
setPPSParameters, sec1, Low2High, 0.00, GPS, 3600, 1.0
exeCopyConfigFile, Current, Boot
```

The receiver also needs two things that these programs do not provide: heading from its two antennas switched on (`setGNSSAttitude`; the choices are in the guide for your receiver), and RTK corrections from a base station or a correction service. Only fixed solutions are used.

### 3. Radar

Load the profile [`awr2243_path_tracking.lua`](../simulations/awr2243_path_tracking.lua) with TI's mmWave Studio. The notes at its top list the switch and the wires. `rig-sensors` sets up the capture card itself.

The radar measures up to 60 m and 12.1 m/s (43 km/h). **Drive slower than that:** beyond it, speeds come out wrong.

Linux needs room for a whole scan, or packets are lost:

```bash
echo net.core.rmem_max=33554432 | sudo tee /etc/sysctl.d/60-rig-sensors.conf
sudo sysctl --system
```

### 4. Camera

Set it to external trigger and a short, fixed exposure with the tools that came with it. Then take 15 to 30 pictures of a flat checkerboard, from different angles and in all corners of the picture. Count the inner corners:

```bash
rig-sensors lens board/*.png --corners 9 6
```

It prints the `[camera]` table for the settings.

### 5. Settings

```bash
rig-sensors settings > sensors.toml
```

Every setting is explained in the file. Measure from the vehicle origin, the point on the road that the path describes. It sits below the middle of the rear axle. Rig fusion's own settings need the radar's and the camera's distance ahead of it too.

### 6. Check each sensor on the bench

```bash
rig-sensors watch clock -c sensors.toml     # also: rtk, imu, radar, camera
```

Your user needs access to the devices: `sudo usermod -aG dialout,video $USER`, then sign in again. For the IMU, copy `packaging/60-rig-sensors.rules` to `/etc/udev/rules.d/` and restart.

## Record a drive

| In the browser | On the command line |
|---|---|
| `rig-fusion serve --sensors sensors.toml`, then **Drives > Start recording** | `rig-sensors record -c sensors.toml \| rig-fusion live -o results` |

The page shows what each sensor is doing, on a phone, tablet or desktop. Recording goes on if you close the page. The path starts at the first fixed RTK position with a heading.

All raw data is kept: about 45 GB an hour, most of it from the radar. Recording of raw data stops when 500 MB of disk are left. The browser keeps recordings in `drives/recordings`.

Do a short first drive with straight road and bends, and check it:

```bash
rig-sensors check my-recording
```

It reports lost data, and compares the sensors with each other. If something is mounted differently from the settings, it says which setting to change, for example `[radar] mirrored = true`. Change the settings and check the same recording again with `-c sensors.toml`. No new drive is needed.

To make a log from raw data later, with better settings:

```bash
rig-sensors convert my-recording -c sensors.toml -o drive.jsonl
```

## When data goes wrong

| What happens | What the program does |
|---|---|
| A sensor cannot be reached | Says so, and tries again every two seconds. The others go on |
| The radar or camera misses a trigger | Notices that its count is off, leaves out up to three scans and goes on |
| Radar packets are lost | Uses the scan if less than 5% is missing |
| GPS is lost | The pulses stop until it is back |
| The timing board restarts, or a sensor's program crashes | Ends the drive, keeps the data and gives the reason |

## How it works

| File in `src/rig_sensors` | Job |
|---|---|
| `devices.py` | Talks to the sensors and gives raw bytes |
| `raw.py` | Raw recordings: the bytes as they came, and when |
| `clock.py` | Turns this computer's time into pulse numbers |
| `radar.py` | Samples to points with distance, direction and speed |
| `camera.py` | Follows features and turns pixels into directions |
| `imu.py`, `rtk.py` | Turn rate; position and heading of the vehicle origin |
| `join.py` | Puts everything from one pulse on one line |
| `record.py` | One process per sensor, live or from a recording |
| `check.py`, `simulate.py` | Finds wrong mountings; makes raw data to test with |

On the 12-thread desktop used for testing, a radar scan took 9 ms and a picture 18 ms, of the 100 ms there are. No packet was lost at the radar's data rate, sent from the same computer. A Jetson Orin Nano is slower, and has not been tested.

The register values, commands and data formats come from the makers: [Septentrio's firmware guide](https://cdn.sparkfun.com/assets/6/2/a/7/3/mosaic-T_Firmware_v4.14.4_Reference_Guide.pdf) (for the related mosaic-T), [TI's guide to the DCA1000EVM](https://www.ti.com/lit/pdf/spruij4) and TDK's data sheet DS-000347 for the ICM-42688-P.
