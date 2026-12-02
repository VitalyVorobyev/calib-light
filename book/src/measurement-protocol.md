# Cobot & Camera Measurement Protocol

This chapter specifies the exact laboratory data collection protocol required to transition CalibLight's surface BRDF, cover-glass, LED emission, and sensor parameters from `Assumed` to **`Measured`** (`Phase 6` parameter fitting).

---

## 1. Measurement Goals & Output Model Parameters

Collecting structured calibration captures on your physical cobot bench lets CalibLight fit:

1. **Sensor EMVA 1288 baseline**: system gain $K$ ($\text{DN}/\text{e}^-$), read noise $\sigma_{\text{read}}$, black level $\text{DN}_0$, dark current $I_{\text{dark}}$, and corner vignetting profile.
2. **Geometric poses**: accurate camera intrinsics, Scheimpflug/distortion parameters, rig extrinsics, and **cobot flange-to-target hand-eye transform** so every goniometer frame knows exact $(\theta_i, \theta_o, \Delta\phi)$ relative to the true target surface normal $\hat{\mathbf{n}}$.
3. **Target spectral diffuse reflectance** $\rho_{\text{white}}(\lambda)$ and $\rho_{\text{black}}(\lambda)$ calibrated against a reference white standard (Spectralon / PTFE / calibrated matte ceramic).
4. **Cover-glass & specular parameters**: effective cover refractive index $n_{\text{cover}}$ / AR reflectance scale $s_{\text{AR}}$, GGX roughness $\alpha_{\text{surf}}$, and depolarizing substrate multiplier under cross-polarization.
5. **LED radiant power & beam profile**: absolute radiant power scale $\Phi$ (`W`) and tabulated polar beam curve $I(\theta)$.

---

## 2. Mandatory Camera Lock-Down Checklist

> **Critical:** Nonlinear ISP processing ruins radiometric inversion. Verify every item below before recording a single frame.

- **Pixel format**: raw linear **12-bit or 16-bit monochrome** (`Mono16` / `Mono12` saved as 16-bit PNG or TIFF without tone scaling). Never use 8-bit JPEG or auto-stretched previews.
- **ISP settings disabled**: Gamma $= 1.0$ (off), Analog/Digital Gain $= 0\text{ dB}$ (fixed), Auto-Exposure **OFF**, Auto-Gain **OFF**, LUT / Sharpening / Black-Level Auto-Clamp **OFF**.
- **Optical hardware locked**: tape down focus ring and iris ring after setting focus; record nominal $f/\#$ and filter bandpass center/FWHM (`"none"` or `"405nm_15nm"`).
- **Clipping rule**: reject any Region-of-Interest (ROI) sample containing $\ge 1\%$ pixels at `max_dn` (e.g., $\ge 65520$ for 16-bit shifted or $\ge 4090$ for 12-bit). Use dual-exposure bracketing ($t_{\text{short}}, t_{\text{long}}$) when measuring bright specular peaks!

---

## 3. Capture Blocks (A Through E)

Execute blocks **A–E** in one bench session (~30–45 minutes total once scripted). Keep workspace lights dimmed/constant (or shrouded) and record ambient dark/blank frames at each target pose if ambient light $> 1\%$ of LED signal.

### Block A — Sensor Dark, Gain (PTC) & Vignetting (~5 min)

1. **Dark stack (lens cap ON)**: capture **20 frames** at `exposure_ms` $= [0.5, 2.0, 10.0, 50.0]$ -> measures $\text{DN}_{\text{black}}$, temporal $\sigma_{\text{read}}$, and $I_{\text{dark}}$.
2. **Photon Transfer Curve (PTC, lens cap OFF, diffuse uniform illumination)**: place a sheet of frosted acrylic / Spectralon out of focus near the lens and capture **2 frames per exposure** across 10–12 exposures spanning $5\%$ to $95\%$ of full well (e.g., `0.2` to `20 ms`). Taking $(I_1 - I_2)$ difference images cancels fixed-pattern spatial non-uniformity and isolates exact system gain $K$ ($\text{DN}/\text{e}^-$).
3. **Flat field**: one well-exposed ($50\text{–}70\%\text{ DN}$) uniform diffuser frame at the locked working aperture to measure true lens $\cos^4\theta$ + mechanical vignetting.

### Block B — Geometric Calibration & Cobot Hand-Eye (~10 min)

1. With all cameras focused at the working distance, capture **20–30 varied 6-DoF cobot poses** of your coded calibration target (`RingGrid` or `PuzzleBoard`), recording each pose's **cobot TCP / flange pose** `(base_T_flange)` synchronized with frame timestamps.
2. Run `vision-calibration` to export `rig_extrinsics` / `rig_handeye` JSON containing `cam_se3_rig`, `rig_se3_target`, and `flange_se3_target`.
   *Result*: every subsequent BRDF sweep pose gives sub-degree ground truth $(\hat{\mathbf{n}}, \hat{\omega}_i, \hat{\omega}_o)$ without manual protractor measurements.

### Block C — Cobot Angular BRDF Sweep (Core Surface Dataset, ~15 min)

Display a **split pattern** (or two half-panels: solid uniform **White** patch next to solid uniform **Black** patch, plus a small fiducial border or known cobot hand-eye pose so patch ROIs stay localized). Keep **one known LED** (or one isolated directional source with known distance/position) switched on so incidence direction $\hat{\omega}_i$ is unambiguous!

1. **Plane-of-incidence angular sweep**: command the cobot to tilt the target normal through the bisector angle between LED and camera (`theta_bisector` or target pitch `Ry` from $-40^\circ$ to $+40^\circ$):
   - **Coarse diffuse sweep**: $5^\circ$ steps across $-40^\circ \dots +40^\circ$ (17 poses) at nominal exposure ($t_{\text{long}}$, ~3–5 frames averaged per pose).
   - **Fine specular lobe scan**: $1^\circ\text{–}2^\circ$ steps within $\pm 12^\circ$ of the mirror specular peak at **both** $t_{\text{long}}$ and $t_{\text{short}} \approx 0.05\,t_{\text{long}}$ (so narrow Fresnel/GGX spikes never saturate!).
2. **Ambient / stray-light subtraction**: at every pose (or every 4th pose if constant), capture 1 frame with the LED **OFF** so background radiance is cleanly subtracted.
3. **Diffuse White Reference Standard** (crucial for absolute albedo): place a known matte reference tile (e.g. calibrated Spectralon 99%, white Zenith/PTFE, or matte Alumina ceramic with known reflectance $\rho_{\text{ref}}$) at the nominal fronto-parallel pose `(0, 0, Z0)` under the exact same LED & exposure settings. Dividing target signal by reference signal removes unknown uncalibrated LED efficiency errors!
4. **Optical axes to vary** (repeat compact 9-pose subset `-30°, ..., +30°` when applicable):
   - **Wavelengths**: repeat for each LED wavelength planned (`405 nm`, `525 nm`, `630 nm`, etc.) — especially important if E Ink ink pigments or AR coatings vary strongly with wavelength.
   - **Polarization**: repeat the specular-region scan with **(a) unpolarized**, **(b) parallel linear polarizers**, and **(c) crossed linear polarizers** (`source_pol` $\perp$ `camera_pol`). This directly decouples `substrate_depolarization` from `ar_reflectance_scale`!
   - **Surfaces**: repeat Block C cleanly for each physical sample (`E Ink AG`, `E Ink Gloss`, `Ceramic`, `Metal`, etc.).

### Block D — LED Flux & Beam Profile Calibration (~5 min)

1. **Optical power check**: if you have an optical power meter / photodiode at the working plane, measure irradiance $E_{\text{center}}$ ($\text{W}/\text{m}^2$) at known distance $d$ on-axis. If not, keep **relative current (`mA`)** and datasheet luminous/radiant flux recorded alongside Block C's diffuse white standard so CalibLight can solve the overall scale factor consistently.
2. **LED angular beam check (optional)**: translate the cobot holding the White reference tile laterally across X/Y at fixed $Z_0$, or aim one LED across the flat reference wall/white card viewed normally by a calibrated camera to measure radial falloff $I(\theta_{\text{emit}})$ -> exports directly to `BeamProfile::TabulatedPolar`.

### Block E — DoF, Cover Parallax & Detector Validation Frames (~5 min)

1. **Z-sweep focus check**: hold the target fronto-parallel (`0°` tilt) with the **actual calibration pattern** displayed (`RingGrid` or `PuzzleBoard`) and step $Z$ through `focus_z ± 60 mm` in $10\text{ mm}$ steps across two apertures (e.g. `f/2.8` and `f/5.6`).
2. **Oblique parallax check**: step cobot target tilt $R_x \in \{0^\circ, 15^\circ, 30^\circ, 40^\circ\}$ at fixed $Z_0$ under clean non-saturated cross-polarized or glare-free lighting. Running `ringgrid` / `PuzzleBoard` on these real frames lets us directly measure cover-glass refraction shift and contrast sensitivity against CalibLight's predictions!

---

## 4. Recommended Dataset Packaging & Privacy Rules

Store captured runs **outside git tracking** (remember `data/` and `privatedata/` are ignored in `.gitignore`; see ADR 0004 regarding proprietary hardware data). Organize each measurement session with this layout:

```text
data/session_YYYYMMDD_<rig_name>/
├── manifest.json                   # Session metadata, optics, LED positions, wavelength, pol state
├── vision_calib_export.json        # Block B export (intrinsics, cam_se3_rig, flange_se3_target)
├── block_a_sensor/
│   ├── dark_00.5ms.tiff ...
│   ├── ptc_01ms_a.tiff, ptc_01ms_b.tiff ...
│   └── flatfield_f4.tiff
├── block_c_brdf/
│   ├── frames.csv                  # Per-frame metadata (see columns below)
│   ├── ref_white_long.tiff
│   └── pose_000_long.tiff, pose_000_short.tiff, pose_000_dark.tiff ...
├── block_d_leds/
│   └── beam_wall_flat.tiff         # Optional LED wall capture or power-meter CSV
└── block_e_validation/
    └── z_sweep_250mm.tiff ...
```

### `frames.csv` Schema

| Column | Example | Notes |
|---|---|---|
| `frame_id` | `c_eink_ag_405_p012_short` | Unique frame stem matching `.tiff` / `.png` |
| `material_id` | `eink_ag` | Surface sample name |
| `camera_id` | `cam_0` | Camera identifier matching `manifest.json` |
| `wavelength_nm` | `405` | Active LED peak wavelength (or `ambient` for LED-OFF frame) |
| `source_pol` | `linear_vertical` | `unpolarized`, `linear_vertical`, `linear_horizontal` |
| `camera_pol` | `linear_horizontal` | Analyzer state on lens |
| `exposure_ms` | `0.80` | Exact locked exposure in ms |
| `f_number` | `4.0` | Locked lens aperture |
| `led_id` | `led_test_0` | Which isolated LED was active (`none` for dark/ambient frame) |
| `led_current_ma` | `350` | Drive current recorded per frame |
| `tcp_x_m, ..., tcp_qw` | `...` | Cobot flange pose `(x,y,z,qx,qy,qz,qw)` at trigger time |
| `roi_white_mean_dn` | `28410.5` | Optional pre-computed linear ROI mean (if omitted, fitted from image) |
| `roi_black_mean_dn` | `2415.2` | Optional pre-computed linear ROI mean on black patch |
| `saturated_pct` | `0.0` | Fraction of ROI pixels at ADC saturation ceiling |

Once you provide a folder following this structure (or even just `vision_calib_export.json` + Block C `frames.csv` + reference standard frames), Phase 6 of CalibLight can fit exact `SurfaceModel`, `white_diffuse`, `black_diffuse`, `ggx_roughness`, `ar_reflectance_scale`, `substrate_depolarization`, and `BeamProfile` curves directly and upgrade their tags from `Assumed` to `Measured`.
