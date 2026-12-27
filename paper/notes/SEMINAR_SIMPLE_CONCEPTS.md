# Seminar Teaching Guide: Simple Core Concepts of Visuo-Acoustic 3DGS-SLAM & Wave-Space Surveying

**A Plain-English, Intuition-First Companion to the [Master Technical Paper](../MASTER_ACOUSTIC_SAR_3D_SURVEYING_AND_3DGS_SLAM.md)**  
*Designed for a 30–45 minute technical seminar with live demos in the [3D Simulator](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/archive/3d_acoustic_voxel_gaussian_splat_simulation_r1.html).*

---

## 1. Why Cameras & LiDAR Fail — and How Sound Fills the Gap

- **The Problem:** Cameras and LiDAR rely on **light**. Light passes straight through **glass**, bounces off **mirrors** like a false hallway, gets lost on **blank white walls**, and is blinded by **smoke, fog, or darkness**.
- **The Solution:** Pair a 60 Hz camera with a **near-ultrasonic phased array (18–24 kHz)**—just above human hearing, using standard audio hardware—so **sound** provides a rock-solid physical anchor whenever light fails.
- **Key Takeaway:** *Light gives sharp pixels; sound gives physical truth.*

---

## 2. How Sound Measures Distance (and the 178 ms Moving-Rover Problem)

- **The Analogy:** Shouting across a canyon and timing the echo. Distance is simply:

  $$
  \text{Distance} = \frac{\text{Speed of Sound} \times \text{Round-Trip Time}}{2}
  $$

- **The 100 ft Catch:** Sound travels at $\sim 343\text{ m/s}$ (much slower than light). A round-trip to **100 ft (30.48 m)** takes **177.6 ms**—almost one-fifth of a second!
- **Why Motion Matters:** If a rover drives at $1.5\text{ m/s}$, it moves **26.6 cm** while waiting for the echo, smearing walls by **13.3 cm**.
- **The Fix:** Interpolate the rover's exact pose at both **transmit time ($T_{tx}$)** and **receive time ($T_{rx}$)** along a smooth 1PPS-locked trajectory spline.

---

## 3. Hearing Around Corners (NLOS Second-Bounce Mapping)

- **The Idea:** When sound hits a hard wall, it doesn't just bounce straight back—it also **ricochets like a billiard ball** down a blind hallway around the corner, hits a hidden wall, and bounces back to the rover.
- **What We Do:** Subtract the known first-wall distance from the late echo's total distance. The leftover distance maps **hidden rooms and blind T-junctions** before the camera ever sees them!
- **Seminar Demo Cue:** Click **`NLOS Corner`** in the [3D Simulator](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/archive/3d_acoustic_voxel_gaussian_splat_simulation_r1.html) to watch purple **NLOS Ghost** splats appear behind the blind wall.

---

## 4. "Touching Without Touching": Acoustic Material Fingerprinting

- **The Idea:** Different surfaces shape the returning echo differently:
  - **Tempered Glass** ($\rho = 0.96$): Invisible to cameras, but rings back a crisp, strong echo.
  - **Concrete** ($\rho = 0.94$): Hard, sharp reflection.
  - **Drywall** ($\rho = 0.85$): Slightly softer.
  - **Acoustic Curtain / Fabric** ($\rho = 0.22$): Absorbs sound and returns a weak, damped tail.
- **Why It Matters:** A robot won't crash into a spotless glass door—even if the camera sees right through it.

---

## 5. "Acoustic Flash" Mode: Navigating in Total Blackout & Smoke

- **The Idea:** When smoke or darkness hits, the camera's image sharpness drops to zero. Instead of crashing, the system automatically sets visual weight $w_{\text{rgb}} \to 0$ and acoustic weight $w_{\text{ac}} \to 1$.
- **Seminar Demo Cue:** Toggle **`Blackout / Smoke`** in the [3D Simulator](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/archive/3d_acoustic_voxel_gaussian_splat_simulation_r1.html). The lights go out, smoke fills the room, and the rover keeps navigating and mapping using pure 100 ft sound + IMU.

---

## 6. Filtering Out Moving People (4D Doppler Separation)

- **The Analogy:** A passing ambulance siren shifts pitch higher as it approaches and lower as it moves away (**Doppler Effect**).
- **What We Do:** A person walking at $1.8\text{ m/s}$ shifts our 21 kHz chirp by **+220 Hz**. Anything shifting more than **25 Hz** is flagged as a **4D Dynamic object** (amber) so walking people don't leave permanent "ghost walls" in the static 3D map.

---

## 7. Seeing Invisible Heat (Thermal Plume Tomography)

- **The Idea:** Sound travels **faster in warm air** than in cold air.
- **How We Exploit It:** The stereo camera locks down the true geometric distance to a wall. If the sound echo arrives **earlier** than expected, the air in between is warmer! A $+5^\circ\text{C}$ HVAC heat plume makes sound arrive $1.5\text{ ms}$ early—revealing invisible heat plumes in 3D space.

---

## 8. Why We Skip Point Clouds (Coarse-to-Fine 3D Gaussian Splats & Direct Contours)

- **Old Way (LiDAR):** Collect millions of tiny dots $\to$ build a heavy triangle mesh $\to$ simplify flat walls $\to$ slice contours.
- **Our Way:**
  1. **3D Gaussian Splats:** Start with a wide **acoustic disk** (which locks in true metric scale), then let the camera split only the detailed edges into tiny 3D ellipsoids.
  2. **Direct-to-Contour (Mumford-Shah):** For civil surveying, solve smooth terrain patches and sharp **CAD breaklines** (curbs, ditches, building corners) directly from the wave echoes into `.DXF` files—no million-point cloud required.

---

## 9. 10-Minute Live Seminar Demo Script

1. Open the **[100 ft Visuo-Acoustic 3DGS-SLAM Simulator (r1)](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/archive/3d_acoustic_voxel_gaussian_splat_simulation_r1.html)**.
2. **Glass Wall:** Point out the cyan splats locking onto the transparent glass partition.
3. **NLOS Corner:** Click `NLOS Corner` and watch purple ghost splats map the hidden hallway behind the wall.
4. **Doppler Filter:** Uncheck `5. 4D Doppler Filter` to show people smearing the map, then re-check it to isolate them cleanly in amber.
5. **Acoustic Flash:** Click `Blackout / Smoke` and show the A-Scope echo peaks keeping the rover alive in total darkness.
6. **RIR Probe:** Click `Emit RIR Probe` to visualize the spherical acoustic wavefront and live Room Impulse Response.

---

## 10. Slider-by-Slider & Toggle Worked Cheat Sheet (Live Simulator Reference)

Every control in [`3d_acoustic_voxel_gaussian_splat_simulation_r1.html`](https://band72.github.io/Acoustic-SAR-3D-Scanning/simulations/archive/3d_acoustic_voxel_gaussian_splat_simulation_r1.html) corresponds to a worked calculation in [`MASTER_WORKED_SOLUTIONS.xlsx`](../worked_solutions/MASTER_WORKED_SOLUTIONS.xlsx) (`Slider & Setting Problems` tab):

| UI Control | Default / Range | Worked Problem & Exact Numerical Answer |
|---|---|---|
| **Carrier Freq (`fc`)** | `21.0 kHz` (`18–24`) | Absorption (full ISO 9613-1:1993 formula, 20 °C) $\alpha = \mathbf{0.565\text{ dB/m}}$ at 50% RH; raising `fc` to `24 kHz` increases both absorption (to $0.690\text{ dB/m}$) and Doppler sensitivity. |
| **Chirp Bandwidth (`B`)** | `6.0 kHz` (`2–6`) | Range resolution $\Delta R = 343.33 / (2 \times 6000) = \mathbf{2.86\text{ cm}}$; LFM pulse gain $G_{\text{pc}} = 10\log_{10}(6000 \times 0.015) = \mathbf{+19.54\text{ dB}}$. Dropping `B` to `2 kHz` coarsens $\Delta R$ to `8.58 cm`. |
| **Beamwidth / Range** | `24° / 30.5 m` (`10–30.5`) | At $R = 30.48\text{ m}$ (100 ft), ToF $= 2(30.48)/343.33 = \mathbf{177.6\text{ ms}}$ and $24^\circ$ beam width $= 2(30.48)\tan(12^\circ) = \mathbf{12.96\text{ m}}$. |
| **HVAC Plume $\Delta T$** | `+5.0 °C` (`0–15`) | Inside the plume ($25^\circ\text{C}$), $c_{\text{plume}} = 331.3\sqrt{1 + 25/273.15} = \mathbf{346.20\text{ m/s}}$, causing a $\mathbf{25.5\text{ cm}}$ apparent range shift over 30.48 m. |
| **Ambient RH (%)** | `50%` (`10–95%`) | By the full ISO 9613-1:1993 formula, $\alpha$ at 21 kHz and 20 °C peaks near `RH = 33%`. Slightly drier air (`RH = 40%`) raises $\alpha$ to $\mathbf{0.617\text{ dB/m}}$, adding $3.17\text{ dB}$ extra two-way loss at 100 ft; much drier air (`RH = 20%`) lowers it to $\mathbf{0.521\text{ dB/m}}$, which is $2.69\text{ dB}$ less loss than at 50%. |
| **Walking Humans / Speed** | `3 / 1.8 m/s` (`0–2.6`) | At $v_{\text{rad}} = 1.8\text{ m/s}$, $\Delta f_d = 2(1.8)(21000)/343.33 = \mathbf{+220.2\text{ Hz}}$. |
| **1. NLOS 2nd-Bounce** | `ON` | Primary wall at $8.0\text{ m}$ + delayed echo at $85\text{ ms}$ ($14.59\text{ m}$ total) $\implies \mathbf{6.59\text{ m}}$ hidden corridor mapped. |
| **2. Material & Glass ID ($\rho$)** | `ON` | At $R = 15\text{ m}$, Glass ($\rho=0.96$) gives normalized echo $\mathbf{0.581}$ vs. Curtain ($\rho=0.22$) at $\mathbf{0.133}$. |
| **4. Acoustic Flash** | `OFF/ON` | When darkened/smoked, $w_{\text{rgb}} \to \mathbf{0.0}$ and $w_{\text{ac}} \to \mathbf{1.0}$. |
| **5. 4D Doppler Filter** | `ON (>25 Hz)` | Minimum radial speed to trigger 4D separation: $v_{\min} = 25(343.33)/(2\times 21000) = \mathbf{0.204\text{ m/s}}$. |
| **6. Thermal Tomography** | `ON` | Measured $t = 176.05\text{ ms}$ over $d_{\text{vis}} = 30.48\text{ m}$ $\implies c_{\text{eff}} = 346.27\text{ m/s} \implies T_{\text{eff}} = \mathbf{25.2^\circ\text{C}}$. |
| **Tx/Rx Motion Comp** | `ON` | At $v_x = 1.5\text{ m/s}$ and $t_{\text{tof}} = 177.6\text{ ms}$, removes $\Delta x / 2 = \mathbf{13.32\text{ cm}}$ wall drift. |
| **Wall / Glass / Object Collisions** | Always active | Rover ($r = 0.58\text{ m}$) and humans ($r = 0.35\text{ m}$) collide against all concrete, glass, drywall, and curtain segments ($0.09\text{ m}$ half-thickness) and each other. |
