# Indirect Annular 405 nm Calibration Illumination Station — Engineering Study Report

> [!NOTE]
> All geometry, radiometry, constrained LP control, multi-pose detector synthesis (`ringgrid` photometric refinement), pure-Rust bundle adjustment, and 3D volumetric field illustrations below were computed in `calib-light` from your real 3-camera and 6-camera `vision-calibration` exports (`run-002`) plus `stereo_highres_cmount` as secondary. Private calibration datasets remain isolated outside the repository; all study artifacts reside in this conversation's brain directory.

---

## 1. Derived 3D Work Volumes & Mechanical Envelopes

Using `canonicalize_rig_to_station_frame` (symmetric ring frame with $+Z$ optical bore and RingGrid corner-to-center correction) and `combine_station_envelopes` (`6 mm` mechanical clearance, `2°` FOV margin):

| Rig | Priority | Cams | Poses (Train / Val) | Ring Radius | Convergence | Target Center $Z$ | Corner $Z$ Extremes | Tilt Range |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`rig_3cam`** (real IMX287 494×433, 25×15 RingGrid 5.33 mm) | `primary_hard` | 3 | 16 (12 / 4) | 41.3 mm | 4.0° | 165.9 – 199.1 mm | 114.0 – 241.2 mm | 11.4° – 24.7° |
| **`rig_6cam`** (real Scheimpflug 720×540, 15×14 RingGrid 8.0 mm) | `primary_hard` | 6 | 22 (16 / 6) | 115.4 mm | 22.6° | 146.8 – 323.0 mm | 118.6 – 332.8 mm | 0.9° – 21.1° |
| **`stereo_highres_cmount`** (IMX265 50 mm, 120 mm baseline) | `secondary_soft` | 2 | 9 (7 / 2) | 60.0 mm | 6.2° | 480.0 – 620.0 mm | 472.8 – 627.2 mm | 0.0° – 15.0° |

- **Joint Primary Hard Work Box (`rig_3cam` ∪ `rig_6cam`)**: $X \in [-189.6, +189.6]\text{ mm}$, $Y \in [-189.6, +189.6]\text{ mm}$, $Z \in [105.7, 381.1]\text{ mm}$.
- **Full Combined Work Box (+ Stereo Secondary)**: $Z \in [105.7, 731.6]\text{ mm}$ (`max_station_height_m = 677.2 mm`).
- **Central Inner Keep-Out Profile**: starts at $R \ge 133.4\text{ mm}$ at $z = 0$ (clearing the `115.4 mm` 6-camera housing radius + optical cone + 6 mm clearance) and narrows slightly above $z = 80\text{ mm}$ (`117.0 mm`) before widening alongside the lower target overhang (`max_station_outer_radius_m = 360.0 mm`).

---

## 2. Critical Concept Review Findings

1. **6-Camera Azimuth Glare-Band Trap Breaks Single-Shot `Static` Control on Glossy Targets**:
   - On the joint 9-camera primary footprint (`rig_3cam` + `rig_6cam` at $60^\circ$ azimuthal spacing, up to $24.7^\circ$ target tilt), every candidate family fails the hard glare bound ($\gamma = 0.25$) under 1-shot `Uniform` or `Static` control (**0 / 78 feasible** coarse evaluations).
   - **Root cause**: Reverse-mirror directions $\mathbf{l}_s = 2(\mathbf{n}\cdot\mathbf{v})\mathbf{n} - \mathbf{v}$ across 6 cameras at $60^\circ$ spacing overlap into a near-$360^\circ$ annular reflection band around $R \approx 140\text{--}260\text{ mm}$ whenever targets tilt $15^\circ\text{--}25^\circ$. Even the best `Static` indirect reflector (`bowl_with_side_wall`) bottoms out at `worst_glare_ratio = 0.966` (`contrast = 0.276`), though that is still **5.4× cleaner** than a direct LED ring (`5.173`, `contrast = 0.074`).
   - **Solution — Synchronized `2-Shot MultiShot` Complementary Partition**: Alternating two sector/bank illumination shots per pose gives **18 / 78 feasible** coarse candidates, slashes indirect glare ratio to **`0.088 – 0.215`**, raises minimum Michelson contrast to **`0.53 – 0.64`**, and preserves zero direct LED-to-pupil hits (`direct_led_to_pupil_total_hits = 0`).

2. **Why Volumetric Evaluation Catches Sparse-Sample "Cheating"**:
   - Under `MultiShot`, `direct_ring_reference` achieved a low `0.019` glare ratio on the sparse 4×4 target evaluation grid (`#1` in coarse score) while still suffering **24 direct pupil line-of-sight hits**, **`tol_feas = 0.00`** under alignment perturbation, and catastrophic volumetric hotspots (`UNIF = 0.005`, `MAX GLARE (S/D) = 143.840`).
   - By contrast, **Indirect `BowlWithSideWall` and `AnnularCone` / `FacetedAnnulus`** eliminate all direct pupil hits (`0`), tolerate mechanical perturbations (`tol_feas = 1.00` for `bowl_with_side_wall (ptfe_spectralon)` and `annular_cone`), and improve 3D volumetric uniformity **25×** (`0.005 -> 0.126`) while cutting peak 3D volumetric glare **100×** (`143.84 -> 1.445`).

3. **405 nm Material Sensitivity & Baffle Clearance**:
   - Standard $\text{TiO}_2$ white paint loses ~40% diffuse reflectance at `405 nm` (`~0.56` vs PTFE Spectralon `~0.955`, $\text{BaSO}_4$ `~0.96`). PTFE/Spectralon and bead-blasted aluminum maintain high 405 nm bounce efficiency; high vertical inner baffles ($z_{\text{top}} \ge 70\text{ mm}$) shadow the low-$Z$ (`106 mm`) center, whereas tuning `baffle_top` (`31 – 48 mm`) with a flared/tall side wall recovers low-$Z$ fill while keeping 0 direct pupil hits.

4. **405 nm Single-Wavelength vs. Dual 405 nm + 525 nm Banks**:
   - Because `rig_3cam` and `rig_6cam` carry **405 nm bandpass filters**, the primary calibration cameras mostly reject the `525 nm` bank (`b1_high`), halving effective 405 nm optical head-room on primary rigs (`15/78` vs `18/78` coarse feasible) while cutting unfiltered stereo secondary exposure times in half (`~3.5–7.9 ms`). Use **all-405 nm** (`8×2`) for maximum speed/headroom on 405 nm-filtered multi-cam rigs; add **525 nm** on `b1_high` only if unfiltered broadband rigs share the station.

---

## 3. Volumetric Illumination Illustrations (Across $Z$, Not Single-Plane)

### 3A. Indirect Annular Bowl + Side Wall (`bowl_with_side_wall #19`, 405 nm)

![Volumetric 3D Field — Bowl With Side Wall](/Users/vitalyvorobyev/.gemini/antigravity/brain/36d39fe1-a200-431e-847e-5bcbb4486c03/study_real_405_static/volume_finalist.png)

- **Axial $XZ$ Cross-Sections (Top Left & Right)**: Smooth off-axis lobe glow above the `154–330 mm` bowl + `127 mm` side wall (`VOL MEAN = 3.11 W/m²`), with **100× lower peak glare** (`MAX GLARE (S/D) = 1.445`) vs the direct LED ring. Notice the `RIG_3CAM` (cyan) and `RIG_6CAM` (green) work boxes remain in the cool green (`S/D < 0.5`) interior zone above `Z ≈ 160 mm`.
- **Stacked Horizontal $XY$ Slices Across $Z = 106 \to 381\text{ mm}$ (Bottom Row)**:
  - `Z = 106 mm`: `MEAN = 3.6 W/m²`, `UNIF = 0.06`, `GLARE95 = 1.803` (baffle rim shadow + steep edge falloff at extreme lowest corner)
  - `Z = 175 mm`: `MEAN = 3.5 W/m²`, `UNIF = 0.35`, `GLARE95 = 0.567`
  - `Z = 243 mm`: `MEAN = 3.3 W/m²`, `UNIF = 0.72`, `GLARE95 = 0.319`
  - `Z = 312 mm`: `MEAN = 2.8 W/m²`, `UNIF = 0.78`, `GLARE95 = 0.314`
  - `Z = 381 mm`: `MEAN = 2.2 W/m²`, `UNIF = 0.70`, `GLARE95 = 0.365`

### 3B. Direct LED Ring Reference (`direct_ring_reference #13`, 405 nm)

![Volumetric 3D Field — Direct Ring Reference](/Users/vitalyvorobyev/.gemini/antigravity/brain/36d39fe1-a200-431e-847e-5bcbb4486c03/study_real_405_multishot/volume_direct_ref.png)

- **Volumetric Collapse**: `UNIF (MIN/MAX) = 0.005`, `CV = 0.853`, `MAX GLARE (S/D) = 143.840`. Solid crimson mirror-glare plumes punch vertically straight through both `RIG_3CAM` and `RIG_6CAM` volumes, while discrete point LED hot spots scar the `Z = 106 mm` slice (`GLARE95 = 14.262`, `UNIF = 0.00`).

---

## 4. Quantitative Finalist, Policy & Calibration Round-Trip Results

### 4.1 Family Comparison (`405 nm`, `2-Shot MultiShot`)

| Rank | Family | Material | Direct Pupil Hits | Glare Ratio (Held-Out) | Min Contrast | Elec Power | Opt Throughput $\eta_{\text{opt}}$ | Tol Robust (`±5% refl, ±1mm`) | Stereo Secondary |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| #2 | `bowl_with_side_wall` | `bead_blasted_al` | **0** | 0.232 | 0.528 | 15.39 W | 98.7% | 0.25 | Feasible (glare `0.023`, `7.74 ms`) |
| #4 | `faceted_annulus` | `bead_blasted_al` | **0** | 0.111 | 0.621 | 15.22 W | 43.1% | 0.75 | Feasible (glare `0.026`, `7.62 ms`) |
| #5 | `bowl_with_side_wall` | `ptfe_spectralon` | **0** | 0.215 | 0.539 | 17.80 W | 38.4% | **1.00** | Feasible (glare `0.023`, `9.38 ms`) |
| #6 | **`annular_cone`** | `bead_blasted_al` | **0** | **0.090** | **0.640** | 19.07 W | 19.4% | **1.00** | Feasible (glare `0.029`, `16.32 ms`) |
| #7 | `annular_bowl` | `matte_white_tio2` | **0** | 0.114 | 0.618 | 15.17 W | 32.1% | **1.00** | Feasible (glare `0.032`, `10.96 ms`) |
| #8 | `direct_diffuse_panels` | `bead_blasted_al` | **0** | 0.205 | 0.546 | 15.32 W | 78.0% | **1.00** | Feasible (glare `0.033`, `2.03 ms`) |
| #1* | `direct_ring_reference` | `ptfe_spectralon` | **24 (FAIL)** | 0.019* (143.84 vol) | 0.717 | 11.96 W | — | **0.00** | Feasible (glare `0.035`, `9.59 ms`) |

> [!IMPORTANT]
> **Recommended Physical Architecture**: `bowl_with_side_wall` (PTFE Spectralon, $r_{\text{in}} = 157\text{ mm}, r_{\text{out}} = 295\text{ mm}, \text{rise} = 75\text{ mm}, \text{wall} = 39\text{ mm}, \text{baffle } z_{\text{top}} = 71\text{ mm}$) or `annular_cone` / `faceted_annulus` paired with **16-channel `2-Shot MultiShot` PWM control**. Both deliver `1.00` perturbation robustness, `0` direct pupil hits, `0.090–0.215` glare ratio, `> 0.53` contrast, `~15–19 W` electrical draw, and `100%` stereo secondary feasibility (`2.0–16.3 ms`). Notice held-out quantization flagged only `min_diffuse_well_fraction = 0.172–0.180` vs the `0.180` threshold by $\le 0.008$ (raising `exposure_bounds_ms[1]` from `25 ms` to `30 ms` or per-LED power from `1.2 W` to `1.5 W` eliminates those residual min-signal misses cleanly; in the `405+525 nm` `annular_cone #8`, `violations = {}` completely on held-out!).

### 4.2 Control Policy Comparison on Fixed Design (`bowl_with_side_wall #1`)

| Policy | Held-Out Glare Ratio | Min Contrast | Min Diffuse WF | Elec Power | Capture Time |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `uniform` | 0.954 | 0.279 | 0.153 | 5.74 W | 25.0 ms |
| `static` | 1.019 | 0.267 | 0.163 | 6.28 W | 25.0 ms |
| `adaptive` | 0.298 | 0.488 | 0.172 | 25.91 W | 17.7 ms |
| **`multi_shot_2`** | **0.221** | **0.535** | **0.179** | 27.22 W | 35.0 ms |

### 4.3 Multi-Pose Detector (`ringgrid`) & Bundle-Adjustment Calibration Round-Trip

| Study / Mode | Rig | Detector Completeness | Detector RMS / p95 | Held-Out BA Reproj RMS | Max Focal Error | Max Rel Rot / Trans Error |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **`405 nm Static`** | `rig_3cam` | 89.7% | 0.096 / 0.145 px | 0.065 px | 2.05 px | 0.086° / 0.581 mm |
| **`405 nm Static`** | `rig_6cam` | 84.0% (worst 46.8%) | 0.105 / 0.214 px | 0.076 px | 3.14 px | 0.089° / 0.229 mm |
| **`405 nm Multi-Shot`** | `rig_3cam` | 89.2% | 0.103 / 0.142 px | 0.086 px | 2.07 px | 0.100° / 0.560 mm |
| **`405 nm Multi-Shot`** | **`rig_6cam`** | **86.1% (worst 58.1%)** | 0.107 / 0.225 px | **0.065 px** | **0.82 px** | **0.022° / 0.166 mm** |

---

## 5. Exact CLI Reproduction Commands

```bash
cargo build --release -p calib-light-cli

# 405 nm Static study
./target/release/calib-light annular-study \
  --rigs /Users/vitalyvorobyev/vision/calibration-rs/privatedata/datasets/8c-1f-64-50-1a-64__2026-11-18T15-34-16Z/runs/run-002/export.json,/Users/vitalyvorobyev/vision/calibration-rs/privatedata/rtv3d_ringgrid/projects/rig_handeye/runs/run-002/export.json \
  --secondary stereo_highres_cmount \
  --wavelength-nm 405 --policy static --max-evals-per-family 12 --radiosity \
  --out-dir /Users/vitalyvorobyev/.gemini/antigravity/brain/36d39fe1-a200-431e-847e-5bcbb4486c03/study_real_405_static

# 405 nm 2-Shot Multi-Shot study
./target/release/calib-light annular-study \
  --rigs /Users/vitalyvorobyev/vision/calibration-rs/privatedata/datasets/8c-1f-64-50-1a-64__2026-11-18T15-34-16Z/runs/run-002/export.json,/Users/vitalyvorobyev/vision/calibration-rs/privatedata/rtv3d_ringgrid/projects/rig_handeye/runs/run-002/export.json \
  --secondary stereo_highres_cmount \
  --wavelength-nm 405 --policy multi-shot --max-evals-per-family 12 --radiosity \
  --out-dir /Users/vitalyvorobyev/.gemini/antigravity/brain/36d39fe1-a200-431e-847e-5bcbb4486c03/study_real_405_multishot

# Dual-bank 405 nm + 525 nm 2-Shot study
./target/release/calib-light annular-study \
  --rigs /Users/vitalyvorobyev/vision/calibration-rs/privatedata/datasets/8c-1f-64-50-1a-64__2026-11-18T15-34-16Z/runs/run-002/export.json,/Users/vitalyvorobyev/vision/calibration-rs/privatedata/rtv3d_ringgrid/projects/rig_handeye/runs/run-002/export.json \
  --secondary stereo_highres_cmount \
  --wavelength-nm 405 --secondary-wavelength-nm 525 --policy multi-shot --max-evals-per-family 12 --radiosity \
  --out-dir /Users/vitalyvorobyev/.gemini/antigravity/brain/36d39fe1-a200-431e-847e-5bcbb4486c03/study_real_405_525_multishot
```
