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
- Positioning suits the place: RTK in the open, worse under trees and between buildings, and drift indoors.

## Sensor models

| Sensor | Model | Main limits shown |
|---|---|---|
| 79 GHz radar | Radar equation, 4 GHz bandwidth, speckle, rain, fog and leaf loss | Poor height accuracy; blurs if motion is not corrected |
| 21 kHz acoustic | Full ISO 9613-1 absorption, 16 microphones, 10° beam, one ping in the air at a time | Few points; direction known only to the beam width |
| Stereo camera | 12 cm baseline, 0.25 pixel matching error | Fails in darkness, fog and on blank walls; sees through glass |
| Reference LiDAR | 2 cm range noise | Sees through glass; weakened by fog |

## Assumptions and limits

- Material reflectivity, leaf density and positioning errors are representative values chosen for this model. They are not measurements. They are at the top of `physics.js` and in each scene in `scenes.js`.
- SAR is modeled by its resolution and focusing loss. The pages do not form SAR images from raw radar signals.
- Leaves are traced as porous volumes, and people and vehicles as simple shapes, so a point can sit slightly off the drawn surface.
- Small decoration is drawn but not scanned: grass tufts, awnings, signs and everything outside the survey area.
- Echoes that bounce more than once are not modeled. The LiDAR model leaves out false returns from fog, so its fog results are optimistic.

## Check the model

```bash
node validate.js          # run the checks and print the statistics
node validate.js --write  # also update simulated_results.csv
```

This tests the physics against known values, compares the fast ray tracer with a brute-force one, and confirms that the rover's route is clear. It then averages five random seeds per scene, in clear conditions and in darkness with 25 m fog.

## Files

`physics.js` holds the sensors and ray tracing, `scenes.js` the layouts, `render.js` the graphics and `app.js` the controls. In exported CSV files y is up; in PLY files z is up.
