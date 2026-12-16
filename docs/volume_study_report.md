# Calibration light station: volume study report

This report covers the volume study of the indirect light station for the upward-looking camera
rigs: which station family to build, how large the flat table must be, how its channels are wired
and controlled, and what that costs in electrical power. It supersedes the conclusions of
[`annular_study_report.md`](annular_study_report.md), whose bowl-reflector finalist does not fit
the work volume (Section 6).

For a **static, all-on** station on the real rigs, the real display target and the real ring
grids, [`station_design_report.md`](station_design_report.md) supersedes the recommendation of this
report: it judges stations by the detector on rendered images and prefers a soft-edged diffuser
table without switched sectors. The transport model, the sector masks and the power tables of this
report still stand for a switched table.

Section 7 lists the limits of the study. All target, film and polariser parameters are `Assumed`.
The generic sensor is a deliberate worst case. The real rigs enter only as aggregated numbers.

## 1. Problem and work volume

The cameras sit in a sensor head of radius 120 mm at the centre of the station and look **up**
(station frame: `+Z` up, table plane `z = 0`). A planar calibration target hovers above the
station with its reflective front face looking down at the cameras. The front-face normal is
`(0, 0, −1)` in the target frame. The light station must light that face so that the
calibration-pattern detectors work on every pose of the calibration sequence.

| item | value |
|---|---|
| work volume | cylinder, radius 150 mm, z = 50 … 300 mm above the table plane |
| pose sampler | 5 heights (50, 100, 175, 250, 300 mm) × 11 tilt/azimuth combinations (tilt 0°, 12°, 24°) × 3 lateral-offset variants = 165 poses per target; 123 train / 42 held out; none rejected |
| targets | E-Ink ED103TC2 panel (active area 209.7 × 157.3 mm, housing 288 × 188 mm) with a PuzzleBoard pattern (11 mm cells); laminated matte print with a coded hex RingGrid (8.5 mm pitch, 12 × 14 rings) on the same active area |
| wavelengths | 405 nm and 525 nm |
| target variants (nominal) | `eink_s15_r020_405`, `eink_s15_r020_525`, `ringgrid_405`, `ringgrid_525` |
| sensitivity variants | E-Ink anti-glare scatter σ_AG 5° / 25° (both wavelengths), E-Ink white reflectance ρ_w(405) 0.15 / 0.25 |
| sensors | a generic 9-camera head (pupils on rings of 0, 60 and 115 mm, 4 per ring, all aimed at z = 175 mm, IMX287, f/4, ±40° horizontal FOV) and two real rigs, `rig_3cam` and `rig_6cam`, imported from calibration exports |
| mechanical clearance | 10 mm between any station structure and the swept target housing |

The generic sensor is a worst case. Its outer pupils sit 115 mm off axis and look steeply across
the table, so they see the specular image of the table at low heights, which neither real rig
does.

## 2. Method

### 2.1 Transport

Every design is reduced to a linear response model by `build_station_transport`. For each
(rig, pose, camera, visible target sample) there is one row. For each switchable channel there is
one column. The entries are unit-drive photo-electron rates (e⁻/ms) of the white diffuse signal
`D_w`, the black diffuse signal `D_b` and the specular glare `S`. The model includes radiosity
inter-reflection, occlusion by the target and the sensor head, and the target BRDF (GGX specular
lobe plus diffuse). A mask is a binary ON/OFF vector; the row sums over the ON channels give every
KPI. This makes the policy search cheap.

Validation, all in the test suite:

| check | result |
|---|---|
| on-axis irradiance of a Lambertian annulus vs the closed form `E = πL (b²/(b²+h²) − a²/(a²+h²))` | relative error 3.8·10⁻³ (z = 50 mm), 2.8·10⁻³ (150 mm), 8.8·10⁻⁴ (300 mm) |
| off-axis and tilted receivers vs analytic polygon irradiance, every channel separately | < 2 % on every checked row |
| all-ON table, E(50 mm) / E(200 mm) vs the sin² closed form | 0.24854 vs 0.24935 (0.3 %) |
| specular near-field refinement, convergence over κ = 0.5 / 0.25 / 0.125 | inside a lit cell: within 0.19 % (satin) and 0.03 % (glossy) of `L·albedo`; specular tail: last step 0.5 % |
| rendered pre-noise image vs response rows (same pose, mask and exposure) | < 3 % at every checked sample |
| sample-grid convergence of the per-camera proxies (reference: 21 columns) | 17 columns: median deviation 6 % (glare gradient), 1.2 % (CNR), 2.7 % (camera uniformity) |

The earlier specular softening of the transport did not converge for glossy targets. It
overestimated specular tails by up to 100× and is no longer used for tables.

Sample grid: 9 columns do not give stable shares (degraded share 3.6 % at 9 columns vs 6.6 % at
17). 13 columns are enough to rank designs: severe share within 0.1 pp of 17 columns, degraded
share 0.7–1 pp lower. All decisions below use 17 columns.

### 2.2 Per-camera KPIs and the severity model

The camera is the unit of exposure. Each camera exposes so that its brightest visible white
sample reaches 70 % of full well. The KPIs at the camera's worst sample are:

- CNR: `(e_w − e_b) / √(e_w + σ_read²)`;
- glare-gradient bias proxy: change of glare over one feature pitch per local modulation;
- GDR: `S / D_w`;
- Michelson contrast: `(D_w − D_b) / (D_w + D_b + 2S)`;
- camera white uniformity: min / max of `D_w + S` over the camera's samples.

Dark current and ambient light are neglected.

Each (pose, camera) pair is **severe** if a severe limit is violated, otherwise **degraded** if a
degraded limit is violated, otherwise **ok**:

| proxy | severe if | degraded if |
|---|---|---|
| CNR | < 31.6 | < 41.2 |
| glare gradient | > 1.21 | > 0.725 |
| GDR | > 1.77 | > 1.51 |
| Michelson | < 0.19 | < 0.221 |
| camera uniformity | < 0.056 | < 0.10 |

**Evidence.** The limits were fitted on a detector experiment. Rendered views were run through
the production detectors (PuzzleBoard and RingGrid) and compared with the same view under clean
light: uniform, glare-free, well exposed, same noise seeds.

- **Outcome classes:**
  - severe: completeness < 0.8 × reference, excess RMS > 0.10 px, mean shift > 0.05 px, or nothing matched;
  - degraded: completeness < 0.95 × reference, excess RMS > 0.03 px, or mean shift > 0.03 px.
- **Data:** 11 520 views, of which 8 160 are informative. Outcomes on those: 7 248 ok, 718 degraded, 194 severe.
- **Fit rule:** for each proxy, the most permissive limit whose tail holds ≥ 15 % severe (≥ 30 % degraded-or-worse) outcomes. A limit is kept only if its rank correlation has the expected sign.
- **Agreement:** a refit on the final run reproduced the limits within 1 %. Agreement between predicted and observed class is 0.81.

**Limits of the model.**

- **It is a coarse screen.** In the calibration run the severe limits flag 53 % of the severe views
  at 14 % precision (7× the base rate). In the final run, recall of the severe class is 40 % at
  14 % precision, and 4.8 % of the ok views are predicted severe.
- **CNR and camera uniformity carry most of it** (tail recall 39 % each). The three glare proxies
  add 7–9 % each.
- **Misses are mostly decode failures** (RingGrid, and PuzzleBoard decoding under a large glare
  area) that no illumination proxy predicts.
- **19 % of the rendered views are uninformative.** There the detector fails even under clean
  light (fewer than 20 reference matches), mostly at steep viewing angles. These views carry no
  information about illumination and are excluded.

### 2.3 Policies

A policy chooses one ON/OFF mask per pose. All ON cells are driven at one common level.

| policy | what it is | implementable |
|---|---|---|
| `all_on` | every cell ON | yes |
| `geo_mX` | geometric specular-notch mask (`compute_sector_mask`): OFF every cell inside the mirror cone of half-angle X° of any visible target point | yes |
| `balanced` | per pose, the best of all-ON and the geometric masks at 5/10/15/20° under the severity objective (fewest severe cameras, then worst margin, then fewest degraded); all-ON wins ties | yes (single shot, needs the target pose) |
| `balanced_oracle` | `balanced` followed by a greedy ON→OFF descent on the response model | bound |
| `oracle_g0.05` | greedy GDR descent toward the handoff limit GDR < 0.05 | bound |
| `per_camera_ub` | a refined balanced mask per camera, one shot per camera | upper bound |

`balanced` is never worse than all-ON under the severity objective. A unit test checks this,
including under the rated-load cap.

### 2.4 Power model

The drive level is in units of the study's nominal 1 W optical per LED channel. A cell draws
`π L A / (η_cav η_wp)` electrical power for its exitance. The assumed efficiencies are LED wall
plug 0.35 at 405 nm and 0.30 at 525 nm, and cavity plus diffuser 0.5.

Two drive levels are reported:

- The **reference level** of the search fills the brightest camera at a 20 ms reference exposure.
- The **operating level** fills *every* camera within the longest admissible exposure (20 ms). It
  is then capped by a rated electrical load of **0.1 W/cm²** per emitting cell area (1000 W/m²,
  `Assumed`).

Why 0.1 W/cm²: it is a continuous rating for mid-power LEDs on an aluminium-core board behind the
diffuser cavity, cooled through a finned heat sink with forced air. Natural convection alone
removes only about 0.03–0.05 W/cm² at a 40 K rise. Pulsed operation at the low duty cycle of a
calibration sequence would allow more, but the station must also run continuously in the
Station explorer and during set-up.

A pose whose required level exceeds the cap is **exposure-limited**. It runs at the cap, and the
cameras that need more light stay below the well fill, which lowers their CNR. The `balanced`
policy scores every candidate mask at its own capped operating point, so a mask that would need
more than the rated load per cell is judged with the light it can actually deliver.

## 3. Candidates

| group | design | channels |
|---|---|---|
| `REC` | recommended station: flat table 8 sectors × 3 rings, r_in 125, r_out 350 mm, ring boundaries 211 / 275 mm, equal-radiance ring trims 0.616 / 0.664 / 1 (inner to outer), so that all-ON equals `T0` | 24 |
| `T0` | single-channel flat table, r_in 125, r_out 350 mm | 1 |
| `T1` | sectorized flat tables (nominal 8×1 / 12×2 at 350 mm, 16×3 at 400 mm; sweep 6–16 sectors × 1–3 rings × 250–400 mm) | 8–48 |
| `T2` | `T1` with equal-radiance ring trims | 12–48 |
| `H1` | 8×2 table plus a 45° inward-tilted rim, 60 mm high, beyond the target's reach | 24 |
| `R1a`, `R1b` | bowl reflector with side wall (the earlier study's finalist envelope, r 157–295 mm, rise 75 mm), as published (`a`) and height-scaled to clear the work volume (`b`, scale 0.34) | 16 |
| `R2a`, `R2b` | annular cone in the same envelope | 16 |
| `X` | direct LED ring at r 160 mm, z 10 mm, aimed at z 200 mm (reference) | 16 |
| `P` | 16×3 r400 table with crossed linear polarisers (source film and camera analyser; transmission 0.55 / 0.80 and extinction ratio 30 / 500 at 405 / 525 nm, `Assumed`) | 48 |
| `F` | 16×3 r400 table plus a low-z inward-aimed fill ring of 16 LEDs at r 122.5 mm (elevation 20° / 35°, power 0.5 / 1.0 of a table channel) | 64 |

The flat tables are flush with the station plane (z = 0). All of them clear the volume
mechanically.

## 4. Results

All shares are of (pose, camera) pairs, worst over targets and sensors unless stated otherwise.

### 4.1 Family ranking

Nominal targets, three sensors, 17 sample columns, all policies (excerpt of 62 rows).

| # | candidate | policy | severe % | degraded % | ch | median electrical W (reference level) |
|---|---|---|---|---|---|---|
| 1 | P 16×3 r400 cross-polarised | all_on | 0.0 | 0.0 | 48 | 643.2 |
| 2 | T1 16×3 r400 | per_camera_ub (UB) | 0.0 | 0.3 | 48 | 168.7 |
| 4 | T1 16×3 r400 | balanced_oracle | 0.0 | 0.9 | 48 | 83.6 |
| 6 | T1 16×3 r400 | balanced | 0.1 | 2.9 | 48 | 72.1 |
| 8 | H1 8×2 rim | all_on | 0.4 | 5.5 | 24 | 38.6 |
| 11 | T0 1×1 r350 | all_on | 0.5 | 7.1 | 1 | 35.8 |
| 16 | T1 16×3 r400 | all_on | 0.7 | 6.5 | 48 | 36.7 |
| 29 | F 16×3 + fill e20 | all_on | 6.2 | 24.4 | 64 | 18.5 |
| 33–36 | T1 16×3 r400 | geo_m5 … geo_m20 | 13.0–14.6 | 13–18 | 48 | 69–89 |
| 44 | R1b bowl, h 34 % | all_on | 23.2 | 10.2 | 16 | 142.6 |
| 48 | R2b cone, h 34 % | all_on | 29.7 | 13.5 | 16 | 421.8 |
| 56 | R1a bowl, as published | all_on | 39.6 | 2.8 | 16 | 37.8 |
| 57 | X direct ring | all_on | 42.2 | 28.4 | 16 | 1.3 |
| 59–62 | T1 8×1 r350 | geo_m5 … geo_m20 | 49.2 | 26 | 8 | 44–48 |

Per sensor (severe / degraded %):

| design | generic | rig_3cam | rig_6cam |
|---|---|---|---|
| P all_on | 0.0 / 0.0 | 0.0 / 0.0 | 0.0 / 0.0 |
| T1 16×3 balanced_oracle | 0.0 / 0.9 | 0.0 / 0.0 | 0.0 / 0.0 |
| T1 16×3 all_on | 0.7 / 6.5 | 0.0 / 0.0 | 0.0 / 0.0 |
| T0 all_on | 0.5 / 7.1 | 0.0 / 0.0 | 0.0 / 0.0 |
| F e20 all_on | 6.2 / 24.4 | 0.0 / 0.4 | 0.0 / 0.0 |
| R1b all_on | 23.2 / 10.2 | 0.0 / 2.2 | 2.0 / 2.6 |
| X all_on | 42.2 / 28.4 | 4.0 / 12.5 | 0.7 / 4.3 |

Findings:

- The plain flat table is the right family. On both real rigs even the single-channel table has
  no severe and no degraded pair.
- Reflectors (R1, R2) and the direct ring (X) are 20–44 % severe.
- The cross-polarised table (P) removes the remaining severe cases, but needs 17.5× the
  electrical power of the plain table (light loss in the two films).
- The fill ring (F) adds severe cases. 97 of the 105 severe pairs of F e20 all-ON are limited by
  the glare gradient that the fill LEDs create.

### 4.2 Where the severe cases sit

Severe share (%) per height and tilt stratum (`·` = none).

| design | z50 t0 | z50 t12 | z50 t24 | z100 t0 | z100 t24 | z ≥ 175 |
|---|---|---|---|---|---|---|
| P all_on | · | · | · | · | · | · |
| T1 16×3 balanced_oracle | · | · | · | · | · | · |
| T1 16×3 all_on | 37.0 | · | 0.7 | · | · | · |
| T0 / T1 8×1 all_on | 22.2 | · | 0.7 | · | · | · |
| F e20 all_on | 88.9 | 36.3 | 8.9 | · | 5.2 | · |
| R1b all_on | 44.4 | 62.2 | 56.3 | 74.1 | 55.6 | · |

Every severe pair of the table designs comes from the generic sensor at z = 50 mm, almost all at
tilt 0, on the 405 nm E-Ink target. There the outer cameras see the specular image of the lit
table. The limiting criterion is GDR (and Michelson) under all-ON, and the glare gradient once
cells near the mirror cone are switched off. The real rigs have no severe pair anywhere.

### 4.3 Sizing the flat table

A budgeted search (`table-sizing`) on the generic sensor and both real rigs, nominal targets:

- **Grid:** r_out 200 / 250 / 300 / 350 / 400 mm (r_in 125 mm), N ∈ {1, 6, 8, 12, 16} sectors, M ∈ {1, 2, 3} rings.
- **Polish:** coordinate polish of the top 3 grid points (outer radius, rotation, ring split, ring trim); 140 evaluations at 13 sample columns.
- **Finalists:** 4, re-evaluated at 17 sample columns with the `balanced_oracle` bound.

The search ran under the uncapped reference-level power model. Section 4.6 re-checks the
finalists under the cap.

**(a) Severe share by outer radius** (best N×M at each radius; `all_on` / `balanced`, %):

| r_out mm | generic | rig_3cam | rig_6cam |
|---|---|---|---|
| 200 | 0.9 / 0.4 | 0 / 0 | 0 / 0 |
| 250 | 0.7 / 0.4 | 0 / 0 | 0 / 0 |
| 300 | 0.7 / 0.4 | 0 / 0 | 0 / 0 |
| 350 | 0.5 / 0.3 | 0 / 0 | 0 / 0 |
| 400 | 0.5 / 0.4 | 0 / 0 | 0 / 0 |

- On the real rigs, 200 mm suffices: 0 % severe and 0 % degraded for every N×M, including 1×1.
- On the generic sensor, no radius reaches 0 % severe.

**(b) What N×M buys.**

- **Real rigs:** nothing. Every N×M is 0 / 0 at every radius.
- **Generic sensor, z = 50 mm, `balanced`:** no N×M removes the severe pairs. The best is 8×3 at
  350 mm with 1.3 %. 1×1 gives 4.7 % at 200 mm, 3.7 % at 250–300 mm and 2.4 % at 350–400 mm.
- **Generic sensor, over the whole volume, `balanced`:** six or more sectors halve the severe
  share at 200 mm (0.9 → 0.4 %). At 350–400 mm, three rings lower the degraded share from about
  6 % to 2.3–4 %.

Finalists (17 columns, worst target and sensor):

| design | policy | severe % | degraded % |
|---|---|---|---|
| 8×3 r400, splits 0.383 / 0.667, trims 0.85 / 1 / 1 | balanced_oracle (bound) | 0.2 | 2.2 |
| same | balanced | 0.2 | 4.7 |
| same | all_on | 0.5 | 7.0 |
| 8×3 r388 | balanced | 0.3 | 5.3 |
| T0 1×1 r350 | all_on | 0.5 | 7.1 |

**(c) Drive range over z.** For the single-channel table the median reference drive level varies
by a factor of 1.3 over the heights, both at 405 nm and at 525 nm. Over the poses of one setup
it varies by a factor of 5.3 at 405 nm and 4.5 at 525 nm. Section 4.6 gives the power under the
cap.

**(d) Ring trims, ring splits and sector rotation.** Each polish move is compared with its parent
design (coarse grid):

| move | evaluations | changed severe | changed degraded | best severe gain (pp) | best degraded gain (pp) |
|---|---|---|---|---|---|
| outer radius | 9 | 4 | 9 | +0.13 | +1.75 |
| sector rotation | 13 | 6 | 11 | +0.07 | +0.88 |
| ring split | 23 | 15 | 19 | +0.27 | +1.08 |
| ring trim | 20 | 0 | 14 | +0.07 | +0.27 |

Ring splits and outer radius matter somewhat, and sector rotation slightly. Per-ring trim never
changed the severe share, so the recommended table has none.

### 4.4 Sensitivity

Finalist grid, reference-level power model (no cap); severe / degraded %, worst over the targets
named and all sensors. Section 4.6 repeats the target columns under the cap.

| design | policy | nominal | σ_AG 5° @405 | σ_AG 5° @525 | σ_AG 25° @405 | ρ_w 0.15 | ρ_w 0.25 | r_in 105 mm | mask pose error ±2 mm / ±1° |
|---|---|---|---|---|---|---|---|---|---|
| T0 r350 | all_on | 0.5 / 7.1 | 3.8 / 12.3 | 0.4 / 0.5 | 0.4 / 3.9 | 4.4 / 13.5 | 0.4 / 2.5 | 0.4 / 1.8 | — |
| 8×3 r400 | all_on | 0.5 / 7.0 | 3.8 / 11.5 | 0.4 / 0.5 | 0.4 / 4.0 | 4.5 / 14.0 | 0.4 / 2.5 | 0.4 / 1.8 | — |
| 8×3 r400 | balanced | 0.2 / 4.7 | 0.3 / 3.0 | 0.0 / 0.3 | 0.2 / 4.1 | 2.5 / 12.3 | 0.2 / 2.0 | 0.4 / 1.8 | 0.4 / 5.3 |
| T0 r200 | all_on | 1.2 / 5.0 | 7.7 / 47.7 | 0.4 / 1.6 | 0.0 / 2.0 | 4.6 / 11.9 | 0.4 / 1.9 | 0.4 / 2.0 | — |

- The case for selective masking is robustness. With low-scatter E-Ink (σ_AG 5°, 405 nm), the
  masked 8×3 table has 0.3 % severe pairs against 3.8 % for all-ON. With ρ_w(405) = 0.15 it has
  2.5 % against 4.4 %. Both all-ON failure modes are at z = 50 mm on the generic sensor.
- The mask survives a pose error of ±2 mm / ±1° in its input: 0.3–0.4 % severe, against 0.2 %
  with the exact pose.
- A 105 mm inner radius improves every design to about 0.4 / 1.8 %. However, it sits inside the
  118 mm sensor-holder radius in plan view, and its mechanical feasibility was not checked beyond
  the work-volume gate.
- At 200 mm the all-ON table degrades badly with low-scatter E-Ink (7.7 % severe, 47.7 %
  degraded).

### 4.5 Detector check

Rendered images, production detectors, paired-seed protocol; informative views at z = 50, 100,
175 and 300 mm (408 per design and policy).

| design | policy | ok % | degraded % | severe % |
|---|---|---|---|---|
| P 16×3 r400 cross-polarised | all_on | 94.6 | 3.9 | 1.5 |
| T0 1×1 r200 | all_on / balanced | 95.1 | 3.4 | 1.5 |
| T0 1×1 r350 | all_on / balanced | 95.1 | 3.4 | 1.5 |
| 8×3 r400 (search finalist) | all_on | 95.8 | 2.5 | 1.7 |
| 8×3 r400 (search finalist) | balanced | 95.6 | 2.9 | 1.5 |

- Severe views occur only at z = 50 mm (4.3–6.5 %) and z = 100 mm (1.4–2.7 %). At 300 mm there
  are none.
- Median excess RMS is ≤ 0.001 px for every design.
- The detectors do not separate the designs, P included. All are within about 1 pp.
- What remains at z = 50 mm is the steep-view decode failures of the generic sensor's outer
  cameras, which no illumination change removes.

### 4.6 Power under the rated-load cap

Station check at 17 sample columns under the rated-load cap of 0.1 W/cm² (Section 2.4). It
covers the recommended table (`REC`), the top search finalist (8×3 r400, ring splits at the same
fractions, trims 0.85 / 1 / 1), and the single-channel tables at 350 and 200 mm. The columns are
the nominal targets on the three sensors and the sensitivity targets on the generic sensor
(severe / degraded %).

| design | policy | nominal | nominal, real rigs | σ_AG 5° @405 | σ_AG 5° @525 | ρ_w 0.15 @405 |
|---|---|---|---|---|---|---|
| REC 8×3 r350 | all_on | 0.5 / 6.9 | 0.0 / 0.0 | 3.8 / 12.3 | 0.4 / 0.5 | 4.4 / 13.3 |
| REC 8×3 r350 | balanced | 0.5 / 6.9 | 0.0 / 0.0 | 3.8 / 12.3 | 0.0 / 1.7 | 4.4 / 13.3 |
| REC 8×3 r350 | balanced_oracle (bound) | 0.4 / 2.4 | 0.0 / 0.0 | 2.4 / 10.8 | 0.0 / 1.1 | 1.8 / 8.9 |
| 8×3 r400 finalist | all_on | 0.5 / 7.0 | 0.0 / 0.0 | 3.8 / 11.5 | 0.4 / 0.5 | 4.5 / 14.0 |
| 8×3 r400 finalist | balanced | 0.5 / 7.0 | 0.0 / 0.0 | 3.4 / 12.1 | 0.0 / 0.5 | 4.5 / 14.0 |
| 8×3 r400 finalist | balanced_oracle (bound) | 0.4 / 2.3 | 0.0 / 0.0 | 2.8 / 10.6 | 0.0 / 0.0 | 2.0 / 9.5 |
| T0 1×1 r350 | all_on (= every policy) | 0.5 / 7.1 | 0.0 / 0.0 | 3.8 / 12.3 | 0.4 / 0.5 | 4.4 / 13.5 |
| T0 1×1 r200 | all_on (= every policy) | 1.2 / 5.0 | 0.0 / 0.0 | 7.7 / 47.7 | 0.4 / 1.6 | 4.6 / 11.9 |

Electrical power at the operating level. The values are for nominal targets, every sensor and
every reachable pose. "Hottest cell" is the cell with the highest draw in a pose. The median and
peak are taken over the poses. "Limited" is the share of poses that run at the cap. "Worst fill"
is the lowest ratio of achieved to target well fill.

| design | policy | λ nm | hottest cell median / peak W | total median / peak W | limited % | worst fill |
|---|---|---|---|---|---|---|
| REC 8×3 r350 | all_on | 405 | 1.9 / 10.9 | 34.7 / 199.6 | 0.0 | 1.00 |
| REC 8×3 r350 | all_on | 525 | 1.0 / 4.6 | 17.7 / 83.1 | 0.0 | 1.00 |
| REC 8×3 r350 | balanced | 405 | 2.0 / 18.4 | 35.9 / 229.1 | 2.3 | 0.50 |
| REC 8×3 r350 | balanced | 525 | 1.0 / 18.4 | 17.9 / 145.2 | 0.7 | 0.49 |
| 8×3 r400 finalist | all_on | 405 | 1.7 / 10.1 | 38.9 / 229.7 | 0.0 | 1.00 |
| 8×3 r400 finalist | all_on | 525 | 0.9 / 4.2 | 19.9 / 95.6 | 0.0 | 1.00 |
| 8×3 r400 finalist | balanced | 405 | 1.8 / 19.3 | 40.6 / 281.4 | 2.4 | 0.49 |
| 8×3 r400 finalist | balanced | 525 | 0.9 / 16.5 | 20.0 / 132.8 | 0.3 | 0.86 |
| T0 1×1 r350 | all_on | 405 | 34.7 / 201.1 | 34.7 / 201.1 | 0.0 | 1.00 |
| T0 1×1 r350 | all_on | 525 | 17.7 / 83.7 | 17.7 / 83.7 | 0.0 | 1.00 |
| T0 1×1 r200 | all_on | 405 | 15.2 / 68.4 | 15.2 / 68.4 | 0.0 | 1.00 |
| T0 1×1 r200 | all_on | 525 | 7.9 / 28.5 | 7.9 / 28.5 | 0.0 | 1.00 |

Findings:

- **All-ON is never limited.** The all-ON table needs at most 199.6 W at 405 nm, a mean load of
  0.059 W/cm² over its 3358 cm². The equal-radiance trims make that load uniform, so no cell
  reaches the cap.
- **Under the cap, `balanced` keeps almost none of its uncapped gain.**
  - A mask that switches cells off must drive the remaining cells harder. At z = 50 mm, the
    poses where masking would help need more than the rated load.
  - Without the cap (Section 4.4) the r400 finalist with `balanced` was 0.2 / 4.7 % nominal and
    0.3 / 3.0 % with σ_AG 5° at 405 nm. Under the cap it is 0.5 / 7.0 % and 3.4 / 12.1 %.
  - On the recommended table `balanced` equals all-ON on every column except σ_AG 5° at 525 nm.
    There it moves the 0.4 % severe pairs to degraded.
- **The bound is still well below all-ON.** `balanced_oracle` is 0.4 / 2.4 % nominal and 1.8 / 8.9 % with
  ρ_w 0.15. A better mask *selector* than the geometric candidates could therefore recover part
  of the gain within the cap. The geometric candidates switch off too much area.
- **At 0.3 W/cm²**, a pulsed-operation rating checked on the generic sensor only, `balanced`
  recovers part of its gain:

  | design | policy | σ_AG 5° @405 | ρ_w 0.15 @405 |
  |---|---|---|---|
  | REC 8×3 r350 | balanced | 1.7 / 12.1 | 3.7 / 14.4 |
  | 8×3 r400 finalist | balanced | 1.7 / 11.6 | 3.3 / 15.1 |

  All-ON is unchanged at this cap. The masked hottest cell then peaks at 55 W.
- **The real rigs are 0 / 0 % for every design and policy, with or without the cap.**
- When the cap does not bind, the KPIs are identical to the uncapped model. This holds for every
  all-ON row above.

## 5. Recommendation

Build a plain flat diffuse table and run it all-ON, with a single electrical behaviour (one
common drive level). Wire it as 8 sectors × 3 rings so that the `balanced` mask stays available
as insurance.

The core crate provides it as `recommended_station()` (with `recommended_flat_table()` for the
design alone). It is the first study candidate, with id `recommended_table_8x3_r350`.
`table-sizing` writes it to `recommended_design.json` together with its evaluation and power.

**Geometry and wiring**

| item | value |
|---|---|
| emitting annulus | r_in 125 mm, r_out 350 mm, flush with the station plane (z = 0), 3358 cm² |
| channels | 8 sectors of 45° × 3 rings = 24 |
| ring boundaries | 211 mm and 275 mm (the split fractions 0.383 / 0.667 of the r400 finalist) |
| cell area, inner / middle / outer ring | 113 / 122 / 184 cm² |
| ring trims (drive per channel relative to the outer ring) | 0.616 / 0.664 / 1 |
| baseline policy | `all_on`: every channel at the common level times its trim |
| optional policy | `balanced`: per-pose choice among all-ON and geometric masks at 5 / 10 / 15 / 20°, refine off, at least 25 % of cells ON |
| sized for | cylinder r 150 mm, z 50–300 mm; the default pose sampler; the nominal targets |

The trims are equal-radiance trims: each channel's drive is proportional to its cell area. All
cells then have the same exitance at a common level, and all-ON is optically the single-channel
table `T0`. The station check confirms this: REC all-ON matches T0 r350 in every column of
Section 4.6, within 0.2 pp.

**Electrical power at the operating level** (all-ON, nominal targets, every sensor and pose,
rated cap 0.1 W/cm²):

| λ nm | hottest cell median / peak W | total median / peak W | median level z 50 / 100 / 175 / 250 / 300 mm | range over z |
|---|---|---|---|---|
| 405 | 1.9 / 10.9 | 34.7 / 199.6 | 0.62 / 0.54 / 0.44 / 0.42 / 0.43 | 1.48 |
| 525 | 1.0 / 4.6 | 17.7 / 83.1 | 0.29 / 0.24 / 0.18 / 0.17 / 0.18 | 1.67 |

- The level is in units of the study's nominal 1 W optical per channel at trim 1.
- The median drive needs about 1.5–1.7× range over the heights. Over the poses of one setup it
  needs up to 5.3× at 405 nm and 4.5× at 525 nm (Section 4.3 (c)). The exposure covers the rest:
  every camera fills within 20 ms.
- At the cap the outer, middle and inner cells take 18.4, 12.2 and 11.3 W, 336 W in total. The
  all-ON peak at 405 nm uses 59 % of that.

**r_out 350 mm instead of 400 mm.** Under the capped model, 8×3 at 350 mm performs like the 8×3
r400 finalist:

- For the implementable policies, severe shares are equal on every column except σ_AG 5° at
  405 nm under `balanced`, where r350 is 3.8 % against 3.4 %.
- Degraded shares are within 1.2 pp, in both directions.
- The `balanced_oracle` bound is 0.4 / 2.4 % against 0.4 / 2.3 % nominal. Its severe share is
  lower for r350 with σ_AG 5° (2.4 against 2.8 %) and with ρ_w 0.15 (1.8 against 2.0 %).
- The r350 table needs 13 % less peak total power at 405 nm (199.6 W against 229.7 W). It is also
  100 mm smaller in diameter.

The r350 table is therefore kept.

**What the insurance is worth.**

- On the real rigs, nothing is needed: every policy is 0 / 0 %.
- On the generic sensor under the 0.1 W/cm² continuous rating, `balanced` does not improve on
  all-ON.
- It helps only if the drivers and the board can take about 3× the rated load in pulsed
  operation (Section 4.6, 0.3 W/cm²): 3.8 → 1.7 % severe with low-scatter E-Ink.
- The cost of keeping the option is the 24 separately switchable channels. The trims can be set
  in the driver or by LED count per cell.

Not recommended:

- a smaller table (r200 is 7.7 / 47.7 % with low-scatter E-Ink);
- geometric masks used on their own;
- the fill ring;
- the bowl and cone reflectors;
- the cross-polarised table. It is the only design with 0 % severe on the generic sensor, but it
  needs 17.5× the power, and the detectors do not separate it from the plain table (Section 4.5).

## 6. What the handoff got wrong

1. **The 5 % GDR limit is unrelated to detector outcome.** The handoff required a worst-row
   glare-to-diffuse ratio below 0.05 on every camera. No design reaches that on any pose. The
   median all-ON GDR is 0.23 on E-Ink and 0.074 on RingGrid, and for a lit annulus this follows
   from geometry. In the detector experiment the outcome does not degrade until GDR ≈ 1.8, where
   19 % of views fail. Severe failures are driven by low light (CNR, camera uniformity), not by
   GDR. The handoff criterion is kept only as a reference column (`handoff_strict`).
2. **Fixed-margin switching is worse than all-ON.** Switching off every cell inside a fixed
   mirror-cone margin (the handoff's specular-notch control) removes the glare where it is
   harmless and creates dark, non-uniform illumination and steep glare gradients elsewhere.
   - Proxies: on the 16×3 table, `geo_m5 … geo_m20` are 13–15 % severe against 0.7 % for all-ON;
     on the 8×1 table, 49 %.
   - Detectors: at z = 50 mm, 9.4–10.9 % of views are severe under the geometric masks against
     6.0 % under all-ON. At 100 mm the figures are 7.7–8.1 % against 2.7 %.
   - The geometric mask is useful only as a *candidate* that a per-pose selector (`balanced`)
     takes when it helps.
3. **The bowl reflector collides and glares at z = 50 mm.** The earlier finalist envelope
   (r 157–295 mm, rise 75 mm, baffle top 71 mm) intrudes up to 47 mm into the swept target
   housing at z = 50 mm, tilt 24°.
   - The published geometry (`R1a`) loses 23–33 poses per E-Ink target.
   - Scaled down until it clears (`R1b`, 34 % of the height), it is still 23 % severe: 44–74 % at
     z = 50 and 100 mm. The reflector is the brightest thing in the outer cameras' mirror
     directions there.

## 7. Limitations

- **All target, film and polariser values are `Assumed`:**
  - E-Ink BRDF: σ_AG, ρ_w, PET Fresnel F0 ≈ 0.049;
  - RingGrid print and laminate: white 0.72 / 0.80, black 0.05, 30° lobe;
  - polariser transmission and extinction ratio;
  - LED wall-plug and cavity efficiencies;
  - the rated cell load (0.1 W/cm²);
  - the bandpass filter transmission.

  Measure them before building (the measurement protocol is in the handbook).
- **The generic sensor is a worst case.** Its outer pupils at 115 mm look steeply across the
  table. All remaining severe cases of the table designs come from it. A real rig with pupils near
  the axis behaves like `rig_3cam` / `rig_6cam`.
- **P and F were judged partly by proxies.** The severity-model calibration used the nominal
  designs. P is in the detector check of Section 4.5; F has no detector check.
- **The `rig_3cam` image size is estimated** by the importer from the calibration export.
- **Dark current and ambient light are neglected** (millisecond exposures, dark enclosure).
  Saturation is not a KPI because the exposure is controlled.
- **The lower exposure bound is not enforced.** The 0.2 ms lower bound would only bind if the
  brightest and darkest camera of a pose differed by more than 100× in required exposure.
- **The severity model is a coarse screen** (Section 2.2): about half of the severe detector
  failures are not predicted, and many predicted-severe views are fine.
- **Only the mask input sees the target pose error.** The pose-error study perturbs the pose the
  mask is computed from (±2 mm / ±1°). The KPIs are always evaluated at the true pose.

## 8. Reproduction

Rig exports are passed as files. They are not part of the repository. Note that the earlier
`annular_study_report.md` quotes absolute local file paths from the machine it was produced on.
They are not needed for reproduction. Pass your own exports as below.

```bash
# Family study on the generic sensor and both rigs, with the detector experiment (≈ 1 h).
cargo run --release -p calib-light-cli -- volume-study \
  --candidates extended --sample-grid 17 --verify-detectors --figures-top 3 \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> --out-dir out/family

# Sizing search, finalists, station check, sensitivity and detector check (≈ 2 h).
cargo run --release -p calib-light-cli -- table-sizing \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> \
  --max-evals 140 --search-grid 13 --finalist-grid 17 \
  --sensitivity --verify-detectors --out-dir out/sizing

# Station check only, re-using the search of the previous command (≈ 15 min).
cargo run --release -p calib-light-cli -- table-sizing \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> \
  --search out/sizing/search.json --finalist-grid 17 --out-dir out/station_check

# Figures of the recommended station and T0 on the generic sensor.
cargo run --release -p calib-light-cli -- volume-study --dump-default-spec --out-dir out/figs
#   keep the candidates `recommended_table_8x3_r350` and `T0_table_n1_m1_o350` in
#   out/figs/default_spec.json, save it as out/figs/figs_spec.json, then:
cargo run --release -p calib-light-cli -- volume-study \
  --spec out/figs/figs_spec.json --sample-grid 17 --figures-top 4 --out-dir out/figs
```

`table-sizing` writes:

- `search.json`;
- `sizing.md` (tables (a)–(d), the station check, the sensitivity and detector sections);
- `recommended_design.json` (the station, its evaluation and power);
- `sensitivity_pose_error.json`;
- `detector_report.json` and `detector_observations.csv`.

`volume-study` writes:

- `study_report.json`, `ranking.csv`, `poses.csv` and `pose_cameras.csv`;
- `summary.md`;
- `figures/`.

## 9. Figures

All figures use the generic sensor and the nominal E-Ink target at 405 nm, with the recommended
table all-ON.

**Volumetric field.** Each panel shows:

- the axial XZ section of irradiance and of the glare ratio S/D;
- horizontal irradiance slices at five heights;
- the generic sensor's field of view, outlined.

At z = 50 mm the centre above the 125 mm hole is dark (slice uniformity 0.15) and the glare ratio
peaks (95th percentile 2.5). From z ≈ 175 mm up the slices are uniform to 0.81–0.98.

![Volumetric field, recommended table](assets/volume_study/volume_recommended_eink_405.png)

![Volumetric field, T0 r350](assets/volume_study/volume_t0_eink_405.png)

**Per-pose maps.** Each figure shows target irradiance E, GDR and effective contrast C_eff over
the target for one pose:

- z = 50 mm, tilt 0°: the worst case, with GDR 2.6 and uniformity U 0.16;
- z = 50 mm, tilt 24°;
- z = 300 mm, tilt 24°: GDR 0.49 and U 0.79.

![z = 50 mm, tilt 0](assets/volume_study/recommended_all_on_z050_t0.svg)

![z = 50 mm, tilt 24°](assets/volume_study/recommended_all_on_z050_t24.svg)

![z = 300 mm, tilt 24°](assets/volume_study/recommended_all_on_z300_t24.svg)
