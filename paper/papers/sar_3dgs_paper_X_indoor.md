# Volumetric Voxel and Hybrid 2D/3D Gaussian Splatting Simulation for Synthetic Aperture Radar (SAR)

**Run Configuration:** Environment = `INDOOR`, Band = `X-Band (9.65 GHz)`, Pol = `HH`, Bandwidth = `600 MHz`, Aperture = `4.5 m`, InSAR Baseline = `0.35 m`.

## 1. Governing Physics Equations
- **ITU-R Radio Refractivity:** N = 77.6(P/T) + 3.73 × 10<sup>5</sup> (e/T<sup>2</sup>)
- **Fresnel Polarimetric Reflection:** R<sub>HH</sub>(θ<sub>i</sub>) = (cos θ<sub>i</sub> − √(ε<sub>r</sub> − sin<sup>2</sup> θ<sub>i</sub>)) / (cos θ<sub>i</sub> + √(ε<sub>r</sub> − sin<sup>2</sup> θ<sub>i</sub>))
- **Beer–Lambert Two-Way Extinction:** L<sub>two-way</sub> = S<sub>occ</sub><sup>2</sup> exp(−2 ∫ κ<sub>e</sub>(l) dl)
- **Coherent Baseband Phasor Summation:** E<sub>rx</sub>[b] = ∑<sub>m</sub> A<sub>m</sub> W<sub>b</sub>(R<sub>m</sub>) exp(−j(2 k<sub>eff</sub> R<sub>m</sub> + φ<sub>m</sub> + ω<sub>D,m</sub> t))
- **InSAR Ambiguity Height:** h<sub>2π</sub> = λ<sub>eff</sub> R sin θ<sub>i</sub> / (2 B<sub>⊥</sub>)

## 2. Live Survey & Audit Results
- Atmospheric Refractivity: 307.19 N-units
- Ground Control Point (GCP) 3D RMSE: 0.0032 m
- SAR Phase-Center DEM Elevation RMSE: 0.0086 m