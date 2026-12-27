# Realistic Scanning Simulations

A survey rover drives through four places and scans them with a radar, an ultrasonic array, a stereo camera and a reference LiDAR. The pages show how far each measured point is from the true surface.

**All data here is simulated.** It is useful for comparing sensors and planning tests. It is not evidence of real-world accuracy.

| Page | Scene |
|---|---|
| [forest.html](forest.html) | Uneven woodland trail, 330 trees, undergrowth, logs and rocks |
| [park.html](park.html) | Lawns, pond, paths, playground, people |
| [city.html](city.html) | Signalled junction, shops, parked cars, traffic, pedestrians |
| [office_warehouse.html](office_warehouse.html) | Desks and glass meeting rooms, joined to a racked warehouse with a forklift |

Open [index.html](index.html) in a browser to choose one. The pages need an internet connection to load three.js. Add `?seed=2` to an address to repeat a run with different random errors.

## What makes the measurements realistic

- Each reading is a ray traced against the scene's geometry, including moving people and vehicles.
- The mapping step sees only noisy ranges and an imperfect rover position, never the true surface.
- Fog, rain, darkness, temperature, humidity, glass and leaves affect each sensor differently.
- Outdoors the rover uses **RTK + visual SLAM**. The simulator checks how much sky the antenna sees past trees and buildings. With a fix, position is good to 1.4 cm horizontally and 2.0 cm vertically. Without one, visual SLAM carries the position and weak RTK limits its drift. In darkness or thick fog the camera cannot track, so only the wheels help.
- **Control points** are surveyed targets beside the route, 25 m apart by default. **Loop closure** matches places the rover drives past a second time. Together they correct the whole track afterwards, and every mapped point moves with it. The correction uses only noisy sightings, never the true error.
- For comparison, choose **RTK, never lost** (best case) or **Weak RTK, no SLAM**. Indoors there is no satellite signal, so position drifts.

## Sensor models

| Sensor | Model | Main limits shown |
|---|---|---|
| 79 GHz radar | Radar equation, 4 GHz bandwidth, speckle, rain, fog and leaf loss | Poor height accuracy; blurs if motion is not corrected |
| 21 kHz acoustic | Full ISO 9613-1 absorption, 16 microphones, 10° beam, one ping in the air at a time | Few points; direction known only to the beam width |
| Stereo camera | 12 cm baseline, 0.25 pixel matching error; combines views over 2 m of travel by default, with 0.02° and 3 mm relative pose error | Weakest straight ahead; fails in darkness, fog and on blank walls; sees through glass |
| Reference LiDAR | 2 cm range noise | Sees through glass; weakened by fog |

## Assumptions and limits

- Material reflectivity, leaf density and positioning errors are representative values chosen for this model. They are not measurements. They are at the top of `physics.js` and in each scene in `scenes.js`.
- An RTK fix is assumed to need 35% of the sky, and takes 5 seconds to return. SLAM drift is 1% of distance, and wheel drift 3%. The forest results depend strongly on these values.
- Control points are assumed to be surveyed to 1 cm and sighted to 1 cm. Placing targets that accurately in a forest needs a total station. Loop matches are assumed good to 3 cm and 0.1°, with no false matches.
- SAR is modeled by its resolution and focusing loss. The pages do not form SAR images from raw radar signals.
- Leaves are traced as porous volumes, and people and vehicles as simple shapes, so a point can sit slightly off the drawn surface.
- Small decoration is drawn but not scanned: grass tufts, awnings, signs and everything outside the survey area.
- Echoes that bounce more than once are not modeled. The LiDAR model leaves out false returns from fog, so its fog results are optimistic.

## Compare with real tests

The results table has a **Real** row under each simulated sensor. It says "not measured yet" until you add check points. The number in brackets is real minus simulated, in cm.

1. Survey fixed check points with a total station. Record the same points with each sensor.
2. Add one row per sensor and point to `measured_checkpoints.csv`, in meters.
3. Publish that file with the site, or choose **Load check points (CSV)** on a page. Pages opened straight from disk need the button each time.

| Column | Meaning |
|---|---|
| `scene`, `sensor` | `forest`, `park`, `city` or `office`; `lidar`, `radar`, `acoustic` or `camera` |
| `date`, `point_id`, `notes` | For your records |
| `ref_x_m`, `ref_y_m`, `ref_z_m` | Surveyed position |
| `meas_x_m`, `meas_y_m`, `meas_z_m` | Position from the sensor, in the same coordinate system |
| `ref_range_m`, `meas_range_m` | True and measured distance from the sensor |

Fill in the coordinates, the ranges or both. A bench test needs only the ranges. "Error up to 10 m" needs both. Incomplete rows are skipped and listed on the page.

The error formulas match the simulator's, but the points differ: check points are chosen targets, while the simulator scores every surface it hits. Set the page's conditions to match the test day, and use at least 20 check points per sensor.

## Check the model

```bash
node validate.js          # run the checks and print the statistics
node validate.js --write  # also update simulated_results.csv
```

This tests the physics against known values, compares the fast ray tracer with a brute-force one, and confirms that the rover's route is clear. It then averages five random seeds per scene over a full lap, which takes about two minutes. In `simulated_results.csv`, `clear` and `dark + fog` use control points and loop closure. `no survey`, `loops only` and `control only` show what each adds. `ideal RTK` and `weak RTK` are the comparison modes.

## Files

`physics.js` holds the sensors and ray tracing, `scenes.js` the layouts, `render.js` the graphics, `measured.js` the real-test calculations and `app.js` the controls. In exported CSV files y is up; in PLY files z is up.
