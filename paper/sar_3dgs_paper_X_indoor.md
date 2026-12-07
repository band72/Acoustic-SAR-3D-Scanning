# Volumetric Voxel and Hybrid 2D/3D Gaussian Splatting Simulation for Synthetic Aperture Radar (SAR)

**Run Configuration:** Environment = `INDOOR`, Band = `X-Band (9.65 GHz)`, Pol = `HH`, Bandwidth = `600 MHz`, Aperture = `4.5 m`, InSAR Baseline = `0.35 m`.

## 1. Governing Physics Equations
- **ITU-R Radio Refractivity:** $N = 77.6(P/T) + 3.73 \times 10^5 (e/T^2)$
- **Fresnel Polarimetric Reflection:** $R_{\text{HH}}(\theta_i) = \frac{\cos\theta_i - \sqrt{\varepsilon_r - \sin^2\theta_i}}{\cos\theta_i + \sqrt{\varepsilon_r - \sin^2\theta_i}}$
- **Beer–Lambert Two-Way Extinction:** $L_{\text{two-way}} = S_{\text{occ}}^2 \exp\left(-2 \int \kappa_e(l)\,dl\right)$
- **Coherent Baseband Phasor Summation:** $E_{\text{rx}}[b] = \sum_m A_m W_b(R_m) \exp(-j(2 k_{\text{eff}} R_m + \phi_m + \omega_{D,m} t))$
- **InSAR Ambiguity Height:** $h_{2\pi} = \frac{\lambda_{\text{eff}} R \sin\theta_i}{2 B_\perp}$

## 2. Live Survey & Audit Results
- Atmospheric Refractivity: 307.19 N-units
- Ground Control Point (GCP) 3D RMSE: 0.0032 m
- SAR Phase-Center DEM Elevation RMSE: 0.0086 m