# CalibLight System Design

## 1. Purpose and Generalization

CalibLight is a local-first radiometric illumination design and calibration-driven simulation tool for planar-target optical calibration setups. Rather than tuning illumination for a single static setup, CalibLight models a general class of multi-camera calibration rigs, mounts, reflective/matte planar targets, and fiducial patterns across a full 6-DoF target pose sweep:

- **Multi-camera rigs**: mono, stereo, tri-camera, and 6-camera (or $N$-camera) rigs with arbitrary per-camera 6-DoF extrinsics (`cam_se3_rig`), intrinsics, Brown-Conrady distortion, bandpass optical filters, polarizers, and tilted **Scheimpflug** sensors (`tau_x`, `tau_y`).
- **Flexible source mounting**: LED sources can be mounted rigidly in the **World** frame, **Rig** frame, **Camera** frame, or **Target** frame. During any target pose sweep, World/Rig/Camera-mounted sources remain strictly stationary; only Target-mounted sources move with the target.
- **Reflective and matte planar targets**: E Ink displays (separate white/black diffuse reflectance, wavelength-dependent spectral curves, directional cover-layer specular glare, empirical polarization response), ceramic matte plates, glossy display stacks, and matte paper.
- **Calibration patterns & real detector evaluation**: Analytic supersampled **RingGrid** (hex/rect, coded or plain with origin fiducials) and **PuzzleBoard** targets evaluated against ground-truth projected coordinates using the same Rust detectors used in calibration pipelines (`ringgrid`, `calib-targets`).

---

## 2. Crate & Frontend Architecture

```
┌─────────────────────────────────────────────────────────────────────────┐
│  web/ (Bun + React 19 + TypeScript + Vite 8 + Tailwind v4 + Zustand)    │
│  Built exclusively on @vitavision/* (lab-ui):                           │
│   • @vitavision/workbench (AppShell, NavRail, SplitPane, StatusBar)     │
│   • @vitavision/ui        (Controls, PoseInput, Slider, Table, Badge)   │
│   • @vitavision/three-react / @vitavision/three (3D Rig/Frusta/Lights)  │
│   • @vitavision/stage2d + @vitavision/overlays (Image, Heatmap, Targets)│
│   • @vitavision/charts    (ColormapLegend, Sweep Charts)                │
└───────────────────────────────┬─────────────────────────────────────────┘
                                │ HTTP / JSON (/api/*)
┌───────────────────────────────▼─────────────────────────────────────────┐
│  crates/calib-light-server (Axum 0.8 + Tokio + Tower-HTTP)              │
│   • Serves REST API + optional --static-dir for built web/dist          │
└───────────────┬───────────────────────────────┬─────────────────────────┘
                │                               │
┌───────────────▼───────────────┐   ┌───────────▼─────────────────────────┐
│  crates/calib-light-cli       │   │  crates/calib-light-eval            │
│  Headless presets, render,    │   │  Wraps ringgrid & calib-targets     │
│  sweep, compare, import-rig   │   │  for localization bias & RMS error  │
└───────────────┬───────────────┘   └───────────┬─────────────────────────┘
                │                               │
                └───────────────┬───────────────┘
                                ▼
┌─────────────────────────────────────────────────────────────────────────┐
│  crates/calib-light-core (Pure Rust physics, camera, synth & metrics)   │
│   • units (Provenance, Tagged<T>, SpectralCurve)                        │
│   • geometry (Pose3, PoseSweepConfig)                                   │
│   • source (CosinePower, TabulatedPolar, MountFrame, Layout builders)   │
│   • material (Lambertian + GGX specular + polarization BRDF)            │
│   • camera (Pinhole, BrownConrady5, Scheimpflug, EMVA 1288, CameraRig)  │
│   • radiometry (IrradianceGrid, per-group superposition, radiance)      │
│   • pattern (Analytic RingGrid & PuzzleBoard + GT features)             │
│   • synth (Multisampled ray-plane synth, PSF, Poisson/read noise)       │
│   • metrics (Rayon pose sweeps, worst-case stats, A/B compare, CSV)     │
│   • importer (vision-calibration JSON schema importer)                  │
│   • presets (Public datasheet & generic rig presets)                    │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 3. Coordinate Frame Conventions

All 3D quantities use SI units (`meters`, `radians`, `watts`, `seconds`) unless explicitly suffixed (e.g., `_mm`, `_deg`, `_nm`, `_um`, `_ms`).

1. **World Frame (`W`)**: Right-handed, `+Z` up (matching `@vitavision/three`'s `Z_UP`). For an upward-looking bench sensor at the origin, the camera looks roughly along `+Z`.
2. **Rig Frame (`R`)**: Located in World via `rig_se3_world` ($T_{W \leftarrow R}$ mapping Rig points to World, or equivalently rig pose in world). Each camera $i$ has extrinsics `cam_se3_rig` ($T_{C_i \leftarrow R}$, matching `vision-calibration` export schemas). Thus for a point $\mathbf{p}_R$ in Rig frame:
   $$\mathbf{p}_{C_i} = T_{C_i \leftarrow R}\,\mathbf{p}_R, \qquad T_{W \leftarrow C_i} = T_{W \leftarrow R} \cdot T_{C_i \leftarrow R}^{-1}.$$
3. **Camera Frame (`C`, OpenCV convention)**: `+X` right, `+Y` down, `+Z` forward along the optical axis.
4. **Target Frame (`T`)**: Planar board on $z_T = 0$, with board axes `+X` right and `+Y` down (image/pattern convention). The **front reflective normal** is $\hat{\mathbf{n}}_T = (0, 0, -1)^T$, so when the target sits in front of an upward-looking camera at $z_C = d > 0$ with `cam_se3_target = (I, [0, 0, d])` (identity rotation), the board's `+X/+Y` aligns with camera `+X/+Y` (un-mirrored) and its front normal points toward the camera ($-\hat{\mathbf{z}}_C$).

---

## 4. Physical & Radiometric Models

### 4.1 Direct LED Irradiance
Each LED source $k$ with total optical radiant flux $\Phi_k$ (`W`) and beam profile $I_k(\theta) = \Phi_k \cdot \hat{I}_k(\theta)$ (normalized over the forward hemisphere so $\int_0^{\pi/2} 2\pi \hat{I}_k(\theta)\sin\theta\,d\theta = 1$):

- **Cosine-power beam** with FWHM $\theta_{\text{FWHM}}$:
  $$m = \frac{-\ln 2}{\ln(\cos(\theta_{\text{FWHM}} / 2))}, \qquad I_k(\theta) = \frac{m + 1}{2\pi}\,\Phi_k \max(\cos\theta, 0)^m.$$
- **Tabulated polar curve**: piecewise-linear relative intensity normalized numerically via trapezoidal integration over $2\pi\sin\theta\,d\theta$.

At surface point $\mathbf{p}$ with unit normal $\hat{\mathbf{n}}$ and unit vector toward source $\hat{\mathbf{\omega}}_i = (\mathbf{s}_k - \mathbf{p}) / r$:
$$E_k(\mathbf{p}) = g_{\text{group}(k)}\,\frac{I_k(\theta_{\text{emit}}) \cdot \max(\hat{\mathbf{n}} \cdot \hat{\mathbf{\omega}}_i, 0)}{r^2}\quad [\mathrm{W/m^2}].$$
Per-group irradiance fields are tracked separately so linear superposition ($E_{\text{total}} = \sum_g s_g E_g$) holds identically.

### 4.2 Target Surface BRDF
At target point $(x_T, y_T)$ with pattern white fraction $w \in [0, 1]$:
$$f_r(\hat{\mathbf{\omega}}_i, \hat{\mathbf{\omega}}_o, \lambda) = p_{\text{diff}}\,\frac{\rho_d(w, \lambda)}{\pi} + p_{\text{spec}}\,s_{\text{spec}}\,\frac{D(\mathbf{h};\alpha)\,F(\hat{\mathbf{\omega}}_o \cdot \mathbf{h}; F_0(\lambda))\,G(\hat{\mathbf{n}}, \hat{\mathbf{\omega}}_i, \hat{\mathbf{\omega}}_o;\alpha)}{4(\hat{\mathbf{n}}\cdot\hat{\mathbf{\omega}}_i)(\hat{\mathbf{n}}\cdot\hat{\mathbf{\omega}}_o)}$$
where $\rho_d(w,\lambda) = w\,\rho_{\text{white}}(\lambda) + (1-w)\,\rho_{\text{black}}(\lambda)$, $\mathbf{h} = \mathrm{normalize}(\hat{\mathbf{\omega}}_i + \hat{\mathbf{\omega}}_o)$, $D$ is Trowbridge-Reitz GGX ($\alpha = r^2$), $F$ is Schlick Fresnel, $G$ is Smith GGX geometry, and $(p_{\text{diff}}, p_{\text{spec}})$ apply empirical unpolarized / parallel-polarized / cross-polarized attenuation factors.

### 4.3 Camera Projection, Scheimpflug Tilt & Radiometric Signal
A 3D point in camera frame $\mathbf{p}_C = (X, Y, Z)^T$ ($Z > 0$) projects through:
1. Normalized pinhole: $\mathbf{n} = (X/Z, Y/Z)^T$.
2. Distortion (`BrownConrady5`: $k_1, k_2, k_3, p_1, p_2$): $\mathbf{d} = \mathcal{D}(\mathbf{n})$.
3. Sensor tilt (`Identity` or OpenCV **Scheimpflug** homography $H(\tau_x, \tau_y) = P_z\,R_y(\tau_y)\,R_x(\tau_x)$): $\mathbf{s} = \mathrm{dehomog}(H\,\mathbf{d})$.
4. Pixel intrinsics: $u = f_x s_x + c_x$, $v = f_y s_y + c_y$.

Sensor spectral irradiance $E_{\text{sensor}}$ at pixel off-axis angle $\theta_c$ for surface radiance $L(\lambda)$:
$$E_{\text{sensor}}(\lambda) = L(\lambda)\,\frac{\pi}{4 N^2 (1 + m)^2}\,\cos^4\theta_c \cdot T_{\text{lens}}(\lambda) \cdot T_{\text{filter}}(\lambda),$$
integrated into photo-electrons over pixel area $A_{\text{pix}}$ and exposure $t_{\text{exp}}$:
$$\mu_{e^-} = \sum_{\lambda} E_{\text{sensor}}(\lambda)\,A_{\text{pix}}\,t_{\text{exp}}\,\mathrm{QE}(\lambda)\,\frac{\lambda}{h c} + i_{\text{dark}} t_{\text{exp}},$$
followed by optional Gaussian PSF convolution, deterministic seeded Poisson shot noise + Gaussian read noise ($\sigma_{\text{read}}$), full-well clamping, gain conversion ($g_{\text{DN}/e^-}$), black level offset, and bit-depth quantization.

---

## 5. Provenance & Calibration Discipline

Every uncertain physical parameter is wrapped in `Tagged<T> { value, provenance, note }`, where `provenance` is one of:
- `Measured`: imported calibrated camera intrinsics/extrinsics or laboratory-measured curves.
- `Datasheet`: published manufacturer specs (e.g., IMX287/IMX265 pixel pitch, full-well capacity, read noise, nominal QE).
- `Assumed`: engineering priors not yet measured on the physical hardware (e.g., E Ink white/black reflectance, GGX roughness, uncalibrated LED flux).

Irradiance heatmaps and UI metrics explicitly display whether inputs are calibrated or contain `Assumed` parameters.

---

## 6. REST API Overview (`calib-light-server`)

| Method | Path | Purpose |
|---|---|---|
| `GET` | `/api/health` | Liveness & workspace version |
| `GET` | `/api/presets` | List built-in public hardware presets |
| `GET` | `/api/presets/{id}` | Fetch full `SceneConfig` for a preset |
| `POST` | `/api/layout/generate` | Generate parametric Ring / DualBars / 4-Quad / Target-Ring sources |
| `POST` | `/api/irradiance` | Compute target irradiance grid + per-group grids + resolved 3D poses & camera rays |
| `POST` | `/api/render` | Synthesize camera image (PNG, glare/saturation planes, metrics, GT, optional detector eval) |
| `POST` | `/api/sweep` | Evaluate lighting across pose sweep (with optional detector eval) |
| `POST` | `/api/compare` | Compare Baseline vs Candidate on identical poses & shared color scale |
| `POST` | `/api/import/calibration-rs` | Import local `vision-calibration` JSON rig/pose export |
| `POST` | `/api/export/csv` | Export sweep or comparison table as CSV |
