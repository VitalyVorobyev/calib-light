# Station illumination: flat table, sector masks and the severity model

*Implementation: `crates/calib-light-core/src/sector_mask.rs`, `annular_geom.rs`, `study_volume.rs`, `study_kpi.rs`, `study_camera_kpi.rs`, `patch_quadrature.rs`, `transport.rs`, `station_study.rs`, `flat_table_search.rs`; CLI `crates/calib-light-cli/src/volume_study.rs`, `table_sizing.rs`*

---

This chapter covers the indirect calibration station: a flat, sectorized Lambertian light table with a central hole, a multi-camera sensor that views the target through that hole, and a glossy or printed planar target that a cobot moves through a working volume above the table. It derives the irradiance a flat annulus delivers, explains why the lowest working height is limited by the hole, gives the exact per-cell test that decides which table cells must be switched off to keep mirror glare out of every camera, and describes the per-camera KPIs and the fitted severity model that rank designs and control policies.

## 1. Geometry and frames

### Station frame

Everything in a station study is expressed in the **station frame** (metres, degrees where a field name says `_deg`):

- The station $Z$ axis is the axis of the table. It points away from the sensor, toward the working volume ("up" in `study_volume.rs` and `study_sensor.rs`). The sensor looks along $+Z$ and its pupils lie near $z = 0$, inside the central hole.
- Azimuth is measured from $+X$ toward $+Y$.
- Cameras use the OpenCV convention ($+X$ right, $+Y$ down, $+Z$ forward). A camera's placement in the station frame is `station_se3_camera` = $T_{\text{station}\leftarrow\text{camera}}$.
- The target's active area is a `width × height` rectangle centred on the origin of the target $XY$ plane. Its front (reflective) face normal is $(0, 0, -1)$ in the target frame, so an untilted target faces the sensor. `station_se3_target` = $T_{\text{station}\leftarrow\text{target}}$ maps target points into the station frame. Frames and names follow [Conventions](conventions.md).

### The flat sector table

`StationCandidateFamily::FlatSectorTable` (`annular_geom.rs`) is an annulus in the plane $z = z_m$ that emits toward $+Z$. It is split into `n_sectors` azimuthal sectors and `n_rings` radial rings, and each cell is a separate switchable channel. `StationCandidateFamily::flat_table_layout()` validates and clamps the family into a `FlatTableLayout`, whose conventions are binding:

- sector $k$ spans azimuth $[\,\text{rot} + k\Delta,\ \text{rot} + (k+1)\Delta\,)$ with $\Delta = 2\pi / n_{\text{sectors}}$ (`n_sectors` is clamped to `1..=64`);
- ring $m$ spans radius $[r_m, r_{m+1})$, with $r_0$ the inner radius and $r_{n_\text{rings}}$ the outer radius (`n_rings` is clamped to `1..=16`). Interior boundaries come from `ring_split_radii_m` only if they are valid; otherwise the rings have equal width (`ring_boundaries_m`);
- the channel index is ring-major, $j = \text{ring}\cdot n_{\text{sectors}} + \text{sector}$ (`flat_table_channel_index`), and the channel id is `"s{sector}_r{ring}"` (`flat_table_channel_id`);
- the optional **rim** (`rim_height_m > 0`) is a band that rises from the table's outer edge at `rim_tilt_deg` (clamped to `10..=90`). It is channel ring `n_rings` and is sectorized like the table (`RimBand`, `FlatTableLayout::n_channel_rings`);
- an optional **fill ring** (`FillRingSpec`) of aimed LEDs just outside the sensor head adds channels after the cell channels.

Each cell is an ideal Lambertian emitter of uniform radiance. A channel whose LED optical power at unit drive is $P$ (with the ring trim already applied) and whose diffuser transmission is $T$ emits

$$
M = \frac{T\,P}{A_{\text{cell}}}, \qquad L = \frac{M}{\pi} \quad [\text{W}/(\text{m}^2\,\text{sr})].
$$

`StationCandidateFamily::sector_table_layout()` converts the same family into the plane-only `SectorTableLayout` that the mask controller uses. The rim is not part of it. Cell $(\text{sector}, \text{ring})$ covers exactly the same annular sector in both views, and `SectorTableLayout::cell_index` equals `flat_table_channel_index`.

`AnnularStationDesign` (`annular_geom.rs`) wraps the family with its material, LED array, quadrature and the central **holder**, a solid cylinder of radius `holder_radius_m` (default 0.118 m) between `holder_z_min_m` and `holder_z_max_m`. The holder is added to the station's occluders.

### Working volume, pose sampler and mechanical gate

`study_volume.rs` defines where the target can be:

- **`WorkVolumeShape`**: an axis-aligned `Box`, an upright `Cylinder` or an upright `Frustum` about the station axis. The default is a cylinder with $r \le 0.150$ m and $0.050 \le z \le 0.300$ m. A target pose is admissible only if the centre and all four active-area corners lie inside the volume.
- **`PoseSamplerSpec`**: a deterministic stratified sampler. Each stratum combines a height level (default 0.05, 0.10, 0.175, 0.25 and 0.30 m), a tilt of the front normal away from $-Z$ (0°, 12° or 24°), a tilt azimuth (0°, 11.25°, 15°, 22.5° or 30°, which are sector boundaries or half-sector angles of 16, 12, 8 and 6 sectors), a lateral offset fraction of the available slack (0 or 1), an offset direction relative to the tilt azimuth (0° or 180°) and a yaw. Duplicate strata (any azimuth at zero tilt, any direction at zero offset) are generated only once. The sampler raises or lowers the centre by the smallest amount that fits every corner vertically. It then moves the centre laterally by `offset_fraction × slack`, where the slack is found by bisection. Strata that cannot fit are reported as `PoseReject`s with reason `TooTallForVolume` or `DoesNotFitLaterally`. A seeded hash of the pose id assigns each pose to the train or held-out split.
- **Mechanical gate**: `StationHeightProfile::from_design` collects the upper envelope $h(r)$ of the station structure (emitting patches, holder and baffle occluders, and LED bodies for point-emitter families). `mechanical_gate` samples the target's front face on a $9\times 9$ grid over its housing outline (`ED103TC2_HOUSING_M` for the E-Ink panel). A pose collides when some sample lies below $h(r) + \text{clearance}$. The gate reports `Clear` or `ReducedVolume`, and the candidate is then evaluated on the poses it can reach.

The nominal targets (`nominal_targets`, `StudyTargetVariant`) are the glossy ED103TC2 E-Ink panel (`StudyTargetVariant::eink`, active area 209.66 × 157.25 mm, PuzzleBoard pattern) and a printed, laminated coded RingGrid board of the same active size (`StudyTargetVariant::ringgrid`). Each is studied at 405 nm and at 525 nm.

---

## 2. Physics

### 2a. Irradiance of a Lambertian annulus on its axis

The irradiance from a Lambertian surface of uniform radiance $L$ at a receiver point $\mathbf{q}$ with unit normal $\hat{\mathbf{n}}_r$ is

$$
E(\mathbf{q}) = L \int_A \frac{\cos\theta_e \cos\theta_r}{d^2}\, dA,
$$

where $d$ is the distance from the surface element to $\mathbf{q}$, and $\theta_e$, $\theta_r$ are the angles of the connecting line to the emitter and receiver normals. Take a horizontal receiver at height $h$ above the table plane, facing the table. Then $\cos\theta_e = \cos\theta_r = h/d$ and

$$
E(\mathbf{q}) = L\,h^2 \int_A \frac{dA}{d^4}.
$$

**Disc.** For a disc of radius $R$ centred under an on-axis receiver, use polar coordinates $(\rho, \varphi)$ on the disc, so that $d^2 = \rho^2 + h^2$ and $dA = \rho\,d\rho\,d\varphi$:

$$
E_{\text{disc}}(R, h) = 2\pi L h^2 \int_0^R \frac{\rho\,d\rho}{(\rho^2 + h^2)^2}
= 2\pi L h^2 \left[ -\frac{1}{2(\rho^2 + h^2)} \right]_0^R
= \pi L \,\frac{R^2}{R^2 + h^2}.
$$

The factor $F(R, h) = R^2/(R^2 + h^2) = \sin^2\theta_R$ is the view factor from a differential element to a parallel, coaxial disc, where $\theta_R$ is the half-angle the disc subtends. With $M = \pi L$ this is the familiar $E = M\,F$.

**Annulus.** An annulus with inner radius $a$ and outer radius $b$ is the outer disc minus the hole, so by superposition

$$
\boxed{\;E_{\text{ann}}(h) = \pi L \left( \frac{b^2}{b^2 + h^2} - \frac{a^2}{a^2 + h^2} \right).\;}
$$

`tests/flat_table_acceptance.rs::on_axis_irradiance_matches_closed_form_annulus` checks the transport against exactly this expression at $h$ = 0.05, 0.15 and 0.30 m, within 1 %.

**Off axis.** The code has no closed form off the axis and does not use one. Each table cell is a `SurfacePatch` with an exact `AnnularSectorExtent`, and the transport integrates it numerically with the adaptive emission quadrature of `patch_quadrature.rs`. In the far field a patch is a single node at its area-weighted representative point. When the receiver is close (element size / distance above `NearFieldRefinement::FLAT_TABLE_MAX_SIZE_OVER_DISTANCE` = 0.1 for flat tables), or when a glossy receiver's specular lobe (`SpecularLobe`) is narrower than the element, the patch is split recursively and anisotropically in its exact $(r, \varphi)$ parameterization. Each leaf becomes an `EmissionNode` that carries its area share of the patch flux. The same nodes, together with the patch-to-target visibility, feed the response rows of `build_station_transport`, the camera-independent irradiance rows (`evaluate_unit_irradiance_rows`) and the per-camera radiance maps that the image renderer interpolates (`illumination_map.rs`, `evaluate_channel_illumination_map`). Off-axis and tilted receivers are checked against the analytic polygon irradiance (`etendue_radiometry::polygon_irradiance`) in `near_field_off_axis_and_tilted_receivers_match_analytic_polygons`.

### 2b. Why the lowest height is limited by the sensor hole

Write the on-axis result as the full hemisphere minus two deficits:

$$
\frac{E_{\text{ann}}}{\pi L} = 1 - \underbrace{\frac{h^2}{b^2 + h^2}}_{\text{beyond the outer edge}} - \underbrace{\frac{a^2}{a^2 + h^2}}_{\text{the hole}}.
$$

The hole term is $\sin^2$ of the half-angle $\arctan(a/h)$ that the hole subtends. At small $h$ this angle approaches 90°, so the hole takes away most of the projected solid angle. The outer term is already small at that height, and a larger $b$ can only shrink a deficit that is small to begin with. The worked example uses the recommended table, $a = 125$ mm and $b = 350$ mm:

| $h$ (mm) | $b^2/(b^2+h^2)$ | $a^2/(a^2+h^2)$ | $E_{\text{ann}}/(\pi L)$ | limit $b\to\infty$: $1 - a^2/(a^2+h^2)$ |
|---:|---:|---:|---:|---:|
| 50  | 0.980 | 0.862 | **0.118** | 0.138 |
| 175 | 0.800 | 0.338 | **0.462** | 0.662 |
| 300 | 0.576 | 0.148 | **0.429** | 0.852 |

At $h = 50$ mm the hole removes 0.862 of the hemisphere's $\pi L$ and the outer edge removes only 0.020. Even an infinite table would raise the on-axis irradiance only from $0.118\,\pi L$ to $0.138\,\pi L$. In the outer factor $b^2/(b^2 + h^2)$ the outer radius is already saturated: it is 0.941 at $b = 4h = 200$ mm and 0.980 at $b = 7h = 350$ mm. Below the hole limit, only a smaller inner radius helps. With $a = 105$ mm the on-axis value at 50 mm becomes $0.165\,\pi L$, and with $a = 95$ mm it becomes $0.197\,\pi L$. The table-sizing sensitivity run evaluates the 105 mm case.

At the top of the volume the situation reverses. At $h = 300$ mm the hole costs only 0.148, while the finite outer edge costs 0.424, so $E$ is limited by $b$. The on-axis irradiance does not change monotonically with height. Setting $dE/dh = 0$ gives $b(a^2 + h^2) = a(b^2 + h^2)$, so

$$
h^\star = \sqrt{a\,b} \approx 209\ \text{mm}, \qquad \frac{E_{\text{ann}}(h^\star)}{\pi L} = \frac{b - a}{b + a} \approx 0.474.
$$

The hole also limits **uniformity across the target** at low heights. Its centre sits above the dark hole, while its corners (at radius $\approx 131$ mm for the ED103TC2 active area) sit above the lit annulus. For a centred, untilted, horizontal target facing the table, a midpoint-rule integration of the same kernel $L h^2 \int dA / d^4$ (no occluders) gives the following values, all in units of $\pi L$:

| $h$ (mm) | centre | $x = 105$ mm (long half-width) | corner | $E_{\min}/E_{\max}$ |
|---:|---:|---:|---:|---:|
| 50  | 0.118 | 0.393 | 0.627 | 0.19 |
| 175 | 0.462 | 0.531 | 0.557 | 0.83 |
| 300 | 0.429 | 0.427 | 0.423 | 0.99 |

At 50 mm, therefore, the hole sets both the absolute level at the centre (and with it the exposure and CNR of the darkest white sample) and a centre-to-corner ratio of about 1 : 5. The outer radius can change neither of them much.

### 2c. Mirror cones and the exact per-cell test

**Mirror direction.** Let $\mathbf{q}$ be a target sample in the station frame, $\hat{\mathbf{n}}$ the target's front normal in the station frame (the image of $(0,0,-1)$), and $\hat{\mathbf{v}}$ the unit vector from $\mathbf{q}$ toward a camera's entrance pupil. The camera sees in $\mathbf{q}$ a mirror image of whatever lies along

$$
\hat{\mathbf{r}} = 2(\hat{\mathbf{n}}\cdot\hat{\mathbf{v}})\,\hat{\mathbf{n}} - \hat{\mathbf{v}},
$$

which is the direction from which light must arrive at $\mathbf{q}$ to be mirrored into the pupil. A pair (camera, $\mathbf{q}$) **constrains** the mask only if three conditions hold: the sample lies strictly above the table plane, it lies inside the camera's field of view (`MaskFov`), and the front face faces the pupil ($\hat{\mathbf{n}}\cdot\hat{\mathbf{v}} > 0$).

**Cell test.** For a cell $C$, taken as the *closed* annular sector, the controller computes the exact minimum angle

$$
\theta_{\min}(C) = \min_{\mathbf{p}\in C} \angle\!\left(\hat{\mathbf{r}},\ \mathbf{p} - \mathbf{q}\right),
$$

and the cell is **OFF iff** $\theta_{\min}(C) \le \text{margin}$ for some constraining pair. In other words, no lit cell may intersect any specular cone with apex $\mathbf{q}$, axis $\hat{\mathbf{r}}$ and half-angle `margin_deg`. The per-cell minimum over all pairs is reported as `min_angular_clearance_deg`. A cell that no pair constrains gets `UNCONSTRAINED_CLEARANCE_DEG` = 180°.

**Boundary-candidate argument.** No rays are sampled. Central projection from $\mathbf{q}$ maps the table plane one-to-one and continuously (homeomorphically) onto an open hemisphere of directions. On the sphere, the angular distance to $\hat{\mathbf{r}}$ has no local minimum other than $\hat{\mathbf{r}}$ itself. Two cases follow:

- if the ray $\mathbf{q} + s\hat{\mathbf{r}}$, $s > 0$, hits the cell, then $\theta_{\min} = 0$;
- otherwise the minimum lies on the cell boundary, at one of the following candidates:
  1. **the four corners** $(r_m, \varphi_k)$, each shared by up to four closed cells;
  2. **one stationary point on each radial edge.** Along the boundary ray $t\,\hat{\mathbf{u}}$ (unit $\hat{\mathbf{u}}$ in the table plane) with $\mathbf{w}(t) = \mathbf{w}_0 + t\hat{\mathbf{u}}$ and $\mathbf{w}_0 = (-q_x, -q_y, z_m - q_z)$, the condition $\frac{d}{dt}\big[\hat{\mathbf{r}}\cdot\mathbf{w}/\lVert\mathbf{w}\rVert\big] = 0$ is linear in $t$:
     $$
     t^\star = \frac{(\hat{\mathbf{r}}\cdot\mathbf{w}_0)(\mathbf{w}_0\cdot\hat{\mathbf{u}}) - (\hat{\mathbf{r}}\cdot\hat{\mathbf{u}})\lVert\mathbf{w}_0\rVert^2}{(\hat{\mathbf{r}}\cdot\hat{\mathbf{u}})(\mathbf{w}_0\cdot\hat{\mathbf{u}}) - \hat{\mathbf{r}}\cdot\mathbf{w}_0}.
     $$
     If the denominator vanishes, the cosine is monotone along the edge and the corners are enough.
  3. **the stationary points on each arc.** On the circle $\mathbf{p}(\varphi) = (\rho\cos\varphi, \rho\sin\varphi, z_m)$, both the numerator $\hat{\mathbf{r}}\cdot\mathbf{w}$ and $\lVert\mathbf{w}\rVert^2$ are trigonometric polynomials of degree 1 in $\varphi$. The numerator of the derivative of $\cos\angle$ is therefore a trigonometric polynomial of degree 2. The substitution $t = \tan(\psi/2)$, after a rotation that places $\psi = \pi$ on the largest of eight samples, turns it into a real quartic. Its real roots are isolated exactly by recursive derivative bracketing (the critical points of the quartic split the line into monotone pieces) and refined with safeguarded Newton iterations. The quartic's critical points are added as candidates as well, which covers near-double roots.

The stationary points depend only on the circle or boundary ray, not on the cell. They are computed once per (camera, $\mathbf{q}$) and then assigned to the cells that own them. The cost is $O(\text{cameras}\times\text{points}\times(n_\text{rings}+1)\times n_\text{sectors})$, with no heap allocation in the inner loop. `min_angle_to_cells_deg(table, apex, axis)` exposes this per-cell primitive for UI hover queries and verification.

**Fallback.** If the lit fraction of the emitting *area* falls below `min_on_fraction`, OFF cells are switched back on in order of decreasing clearance (ties go to the lower cell index) until the fraction is met. When this happens, `fallback_applied` is set.

**Rim and fill cells.** `compute_sector_mask` handles only the cells in the table plane. For a full design, `geometric_channel_mask(design, frame, grid, params)` (`study_kpi.rs`) first runs `compute_sector_mask` on the bridged `sector_table_layout()`; its area fallback covers only the table cells. It then appends the rim channels: each rim sector is sampled on a $5\times 3$ (azimuth × slant) grid, and the angle from every sample to each specular footprint's axis is reduced by $\arctan(\tfrac{1}{2}\text{spacing}/d)$, which makes the test conservative. A rim cell is OFF if any reduced angle is $\le$ margin. Fill-ring LEDs are switched off when a footprint axis passes within the margin plus the emitter's angular radius.

---

## 3. The `compute_sector_mask` API

The controller depends only on `Pose3` and `CoreError`. It has no transport, radiometry or response-model dependency, so it can be moved into production calibration software unchanged. All types are re-exported from the crate root.

```rust
pub fn compute_sector_mask(
    target: &MaskTarget,
    cameras: &[MaskCamera],
    table: &SectorTableLayout,
    params: &SectorMaskParams,
) -> Result<SectorMask, CoreError>;
```

**Inputs**

| Type | Fields | Notes |
|---|---|---|
| `SectorTableLayout` | `inner_radius_m`, `outer_radius_m`, `z_m`, `n_sectors`, `n_rings`, `ring_split_radii_m`, `rotate_rz_deg` | Usually taken from `design.family.sector_table_layout()`. Helpers: `n_cells`, `cell_index`, `cell_sector_ring`, `cell_of_point`, `cell_area_m2`, `ring_boundaries_m`. |
| `MaskTarget` | `station_se3_target: Pose3`, `width_m`, `height_m`, `grid: [nx, ny]` | Sample points are the uniform grid together with $\{-\tfrac12, 0, +\tfrac12\}\cdot$extent on each axis, so corners, edge midpoints and the centre are always included. The default is the ED103TC2 active area with `[5, 5]`, which gives 25 points. |
| `MaskCamera` | `id`, `pupil_station_m: [f64; 3]`, `fov: MaskFov` | `MaskCamera::new(id, pupil)` has an unbounded field of view. `.with_fov(..)` replaces it. `MaskCamera::from_camera_spec(&spec, &world_se3_rig)` adapts a simulator `CameraSpec`, using the bounding box of the unprojected image border (distortion and Scheimpflug included, conservative). |
| `MaskFov` | `Unbounded` \| `Frustum { station_se3_camera, tan_x_bounds, tan_y_bounds }` | A point is visible iff, in the camera frame, $z > 0$, $x/z \in$ `tan_x_bounds` and $y/z \in$ `tan_y_bounds`. `MaskFov::symmetric_deg(pose, hx_deg, hy_deg)` builds a symmetric frustum. |
| `SectorMaskParams` | `margin_deg` (default 15), `min_on_fraction` (default 0.25), `outline_samples` (default 64) | `outline_samples` affects only the displayed footprint polylines. The ON/OFF decision is exact. |

**Output: `SectorMask`** (per-cell vectors in cell-index order)

- `on: Vec<bool>`: `true` means the cell is lit;
- `on_fraction`: lit fraction of the emitting area, after the fallback; `n_off`;
- `fallback_applied`: whether a cell inside a specular cone was switched back on;
- `n_visible_samples`: the number of constraining (camera, sample) pairs;
- `min_angular_clearance_deg`: per cell, the exact clearance $\min\theta_{\min}$ in degrees;
- `footprints: Vec<SpecularFootprint>`: one per constraining pair, with apex, mirror direction, `table_hit_m` and an `outline_m` polyline of the cone/plane section (for display);
- helpers: `as_bits()` (`Some(u64)` for at most 64 cells), `SectorMask::on_from_bits(bits, n_cells)` and `as_drives(level)`.

**Errors.** All errors are `CoreError::InvalidConfig`. The function returns one when:

- the layout is invalid: not $0 \le$ inner $<$ outer, a non-finite `z_m` or rotation, zero sectors or rings, or more than 65 536 cells;
- the target pose is non-finite or has a zero quaternion, the width or height is not positive, or the grid has more than 256 samples per axis;
- a camera pupil is non-finite, or a frustum has a bad pose or bounds that do not satisfy min < max;
- `margin_deg` is outside $[0, 90]$, `min_on_fraction` is outside $[0, 1]$, or `outline_samples` is above 4096.

An invalid `ring_split_radii_m` is *not* an error: the rings fall back to equal width.

**Per-pose use in calibration software.** The calibration software knows the target pose from the robot and the hand–eye calibration, and the camera pupils (and, optionally, the frusta) from the rig calibration, all in the station frame. For each pose it computes the mask and drives the channels:

```rust
use calib_light_core::{
    AnnularStationDesign, CoreError, MaskCamera, MaskFov, MaskTarget, Pose3, SectorMaskParams,
    compute_sector_mask, flat_table_channel_id,
};

/// One camera of the production rig, expressed in the station frame.
pub struct RigCamera {
    pub id: String,
    /// Entrance-pupil centre (m).
    pub pupil_station_m: [f64; 3],
    /// `T_station_from_camera` (OpenCV) and horizontal / vertical half fields of view (deg).
    pub frustum: Option<(Pose3, f64, f64)>,
}

/// Channel id and drive of every table cell for one target pose.
pub fn table_drives_for_pose(
    design: &AnnularStationDesign,
    station_se3_target: Pose3,
    active_area_m: [f64; 2],
    rig: &[RigCamera],
    level: f64,
) -> Result<Vec<(String, f64)>, CoreError> {
    // Plane-cell view of the design; `None` unless it is a flat sector table.
    let table = design.family.sector_table_layout().ok_or_else(|| {
        CoreError::InvalidConfig(format!("design `{}` is not a flat sector table", design.id))
    })?;

    let target = MaskTarget {
        station_se3_target,
        width_m: active_area_m[0],
        height_m: active_area_m[1],
        grid: [5, 5],
    };
    let cameras: Vec<MaskCamera> = rig
        .iter()
        .map(|c| {
            let camera = MaskCamera::new(c.id.clone(), c.pupil_station_m);
            match c.frustum {
                Some((station_se3_camera, hx_deg, hy_deg)) => camera.with_fov(
                    MaskFov::symmetric_deg(station_se3_camera, hx_deg, hy_deg),
                ),
                // Unbounded field of view: conservative, may switch off more cells.
                None => camera,
            }
        })
        .collect();
    let params = SectorMaskParams {
        outline_samples: 0, // footprint outlines are for display only
        ..SectorMaskParams::default() // margin 15 deg, ON-area floor 0.25
    };

    let mask = compute_sector_mask(&target, &cameras, &table, &params)?;
    if mask.fallback_applied {
        // Some lit cells lie inside a specular cone; `mask.min_angular_clearance_deg`
        // says by how much. Log it with the pose.
    }

    // Cell j = ring * n_sectors + sector; hardware channel id "s{sector}_r{ring}".
    Ok(mask
        .as_drives(level)
        .into_iter()
        .enumerate()
        .map(|(j, drive)| {
            let (sector, ring) = table.cell_sector_ring(j).expect("cell index in range");
            (flat_table_channel_id(sector, ring), drive)
        })
        .collect())
}
```

If the design has a rim or a fill ring, use `geometric_channel_mask(&design, &frame, grid, &params)` instead. It takes a `PoseFrame` (`transport.rs`: `station_se3_target`, `target_width_m`, `target_height_m` and the `MaskCamera`s) and returns one flag for each channel of the design, including the rim and fill channels.

**Recommended station.** The core crate also provides the recommended station as `recommended_station()`, which returns `RecommendedStation { design, baseline_policy, optional_policy, mask_params, sized_for }`, and `recommended_flat_table()`, which returns only the design. The design is a flat table with 8 sectors × 3 rings wired, $r_\text{in} = 125$ mm and $r_\text{out} = 350$ mm, with ring boundaries at 211 and 275 mm. Each ring is trimmed in proportion to its cell area (0.616, 0.664 and 1, from inner to outer). The cells then have equal radiance, and all-ON is optically the single-channel table. The baseline policy is all-ON, and the balanced geometric mask is the optional policy. Read the fields from the crate documentation; this chapter does not depend on them.

---

## 4. KPIs, the severity model and policies

### Response rows

`build_station_transport` (`transport.rs`) produces a `LinearResponseModel` of unit-drive photoelectron rates in $e^-/(\text{ms}\cdot\text{unit drive})$. There is one row per (rig, pose, camera, visible target sample) and one column per channel: `d_white_rate` $D_w$, `d_black_rate` $D_b$ (diffuse signal of the white and black pattern) and `s_rate` $S$ (specular glare). A policy chooses a binary mask $m$ for each pose, and the KPIs use the row sums $D_w = \sum_{j\in m} D_{w,j}$ and so on. All ON channels share one global drive level $g$. That level fixes absolute signal and power but cancels in every ratio.

### Per-camera KPIs (`study_camera_kpi.rs`)

The camera is the unit of exposure. For each (pose, camera), `camera_kpis` sets an exposure factor that places the camera's brightest visible white sample at the well-fill fraction $f$ (`StudyPowerModel::well_fill_fraction`, default 0.70) of full well $N_{\text{FW}}$:

$$
k = \frac{f\,N_{\text{FW}}}{\max_{\text{rows}}(D_w + S)} .
$$

Over the camera's visible samples it then reports:

| KPI | Definition | Direction |
|---|---|---|
| CNR (`min_cnr`) | $\min \dfrac{k(D_w - D_b)}{\sqrt{k(D_w + S) + \sigma_\text{read}^2}}$ | higher is better |
| glare-gradient proxy | $\max_{\text{neighbour pairs}} \dfrac{\lvert S_a - S_b\rvert}{\lVert\mathbf{x}_a - \mathbf{x}_b\rVert}\cdot\dfrac{p}{\tfrac12\big[(D_w - D_b)_a + (D_w - D_b)_b\big]}$, with $p$ the feature pitch | lower is better |
| GDR | $\max S / D_w$ | lower is better |
| Michelson contrast | $\min \dfrac{D_w - D_b}{D_w + D_b + 2S}$ | higher is better |
| camera white uniformity $U$ | $\min(D_w + S) / \max(D_w + S)$ | higher is better |

Dark current and ambient light are neglected (millisecond exposures in a dark enclosure). With `ExposureMode::Shared`, a single exposure (the smallest factor $k$ over the pose's cameras) is used for every camera. The default is `PerCamera`.

### Severity classes (`SeverityThresholds`)

Each (pose, camera) is **severe** if it violates any `severe` limit, otherwise **degraded** if it violates any `degraded` limit, otherwise **ok**. Violation is measured by a normalized margin: value / limit for lower bounds and limit / value for upper bounds. The class applies when the worst margin is below 1. The defaults are:

| Proxy | severe | degraded |
|---|---:|---:|
| CNR $\ge$ | 31.6 | 41.2 |
| glare gradient $\le$ | 1.21 | 0.725 |
| GDR $\le$ | 1.77 | 1.51 |
| Michelson $\ge$ | 0.19 | 0.221 |
| camera $U$ $\ge$ | 0.056 | 0.10 |

These limits were not chosen by hand. They were fitted with `calib-light-eval::verify_study_poses` / `calibrate_severity_thresholds` on the nominal calibration experiment, which used real detectors on rendered images and compared each view with the same view under clean light. The experiment rendered 11 520 views, of which 8 160 were informative. The detector outcome was severe in 1.9 % of them and degraded or worse in 10.4 %. Each severe limit marks the proxy tail in which at least 15 % of views fail the detector. Each degraded limit marks the tail in which at least 30 % are degraded or worse. Together, the severe limits flag 53 % of the severe views at 14 % precision, seven times the base rate. CNR and camera uniformity account for almost all of that. The glare proxies (GDR, gradient and Michelson) add only the few views in which glare exceeds the white diffuse signal.

A pose is summarized by `PoseSeverity` (the number of severe and degraded cameras and the worst margins). `PoseSeverity::objective_cmp` orders masks by these keys: fewer severe cameras; then, only while some camera is severe, the larger severe margin; then fewer degraded cameras; then the larger degraded margin. Candidates are ranked by their share of severe (pose, camera) pairs, then by the worst severe margin, then by their share of degraded pairs (`severity_cmp`).

`StudyThresholds` also keeps the earlier handoff thresholds (worst-row GDR < 0.05, irradiance uniformity $E_{\min}/E_{\max} \ge 0.70$ and a contrast floor for each target) as a reference verdict (`PoseKpi::feasible`). They are not the acceptance criterion.

### Policies (`StudyPolicy`, `study_kpi.rs`)

| Policy | Label | What it does | Implementable single-shot |
|---|---|---|---|
| `AllOn` | `all_on` | every channel ON | yes |
| `GeometricMask(SectorMaskParams)` | `geo_m{margin}` | `geometric_channel_mask` from the pose, the rig cameras and the layout (flat tables only) | yes |
| `OracleMask { max_gdr, min_on_fraction }` | `oracle_g{max_gdr}` | greedy ON→OFF descent on the pose's own response rows until the worst GDR is below `max_gdr` | no, it is a **bound** |
| `BalancedMask { margins_deg, refine, min_on_fraction }` | `balanced` / `balanced_oracle` | evaluates all-ON and the geometric masks at each margin of the ladder (`MASK_MARGINS_DEG` = 5°, 10°, 15°, 20°) and keeps the best severity objective; with `refine`, follows that with a greedy descent on the objective | `balanced`: yes; `balanced_oracle`: bound |
| `PerCameraMask { margins_deg, min_on_fraction }` | `per_camera_ub` | a refined balanced mask chosen separately for each camera from that camera's footprints alone | no, it is a **bound** (one shot per camera) |

`balanced_mask` puts all-ON first in its candidate list and keeps the earliest candidate on ties, so all-ON wins every tie. The refinement accepts only steps that strictly improve the objective. **Hence a `BalancedMask` result is never worse than all-ON** (nor worse than any mask in the ladder) under the severity objective. The floor `min_on_fraction` is a fraction of the emitting cell area (`OnFloor`), the same measure as the geometric fallback. `oracle_mask` has a comparable guarantee: its worst GDR is never above the all-ON value, nor above $\max(\text{worst GDR of any admissible seed}, \text{max\_gdr})$.

### Power

`StudyPowerModel` turns the global drive level $g$ into per-channel and total electrical power. A surface cell $j$ with LED optical power $P_j$ per unit drive and diffuser transmission $T$ draws

$$
P^{\text{el}}_j(g) = g\,c_j,\qquad c_j = \frac{T\,P_j}{\eta_\text{cav}\,\eta_\text{wp}(\lambda)},
$$

where $\eta_\text{cav}$ is the cavity and diffuser efficiency and $\eta_\text{wp}$ the LED wall-plug efficiency at the study wavelength. An LED channel draws $g P_j / \eta_\text{wp}$.

**Operating point.** The product $g\,t$ of drive and exposure that camera $c$ needs to reach the well fill is its exposure factor $k_c$ (above). With the longest admissible exposure $t_{\max}$ (`exposure_bounds_ms[1]`, default 20 ms), every camera of the pose reaches the fill at

$$
g_\text{req} = \frac{\max_c k_c}{t_{\max}}.
$$

The rated loads cap the drive at

$$
g_\text{cap} = \min\Big(\min_{j\,\text{ON}} \frac{q\,A_j}{c_j},\ \frac{P_\text{tot}}{\sum_{j\,\text{ON}} c_j}\Big),
$$

with $q$ the rated load per emitting area (`rated_cell_load_w_m2`, default 1000 W/m² = 0.1 W/cm², `Assumed`), $A_j$ the cell area and $P_\text{tot}$ an optional total rating (`rated_total_electrical_w`). The pose runs at $g_\text{op} = \min(g_\text{req}, g_\text{cap})$. If $g_\text{cap} < g_\text{req}$ the pose is **exposure-limited**. Each camera then reaches only $\min(k_c,\ g_\text{op} t_{\max})$, so its white signal stays below the well fill by the factor $\min(1, g_\text{op} t_{\max} / k_c)$ and its CNR drops. The ratio KPIs (GDR, gradient, Michelson, uniformity) are unaffected.

Because $g_\text{cap}$ does not grow when cells are switched off, a mask that turns most of the table off reaches the cap sooner. `balanced_mask` scores every candidate mask at its own operating point, so it never picks a mask whose glare benefit would be paid for with an under-exposed camera. The comparison with all-ON is made under the same caps, so the guarantee above still holds.

`PoseKpi` reports `required_level`, `operating_level`, `exposure_limited`, `min_fill_ratio`, and the hottest-cell and total power at the operating level (`operating_max_channel_electrical_w`, `operating_total_electrical_w`). It also keeps the reference-level fields (`global_level`, the level at which the brightest camera fills at the reference exposure, and the power at that level).

Treat all efficiency and rating values as `Assumed` until they are measured.

---

## 5. Running the study

### `calib-light volume-study`

This command runs `run_station_study` over every candidate × target × sensor × policy, optionally checks the result with the real detectors, and writes the report. Its arguments (`VolumeStudyArgs`):

| Argument | Meaning |
|---|---|
| `--spec <json>` | a `StationStudySpec` (default: the nominal study on the generic sensor) |
| `--dump-default-spec` | write `default_spec.json` to `--out-dir` and exit |
| `--rigs a,b` | real rigs to add: preset ids, `SceneConfig` JSONs or `vision-calibration` exports |
| `--candidates nominal\|sweep\|all\|extended` | rebuild the candidate list from a predefined set |
| `--sensitivity` | add the E-Ink sensitivity targets ($\sigma_{AG}$ 5°/25°, $\rho_w(405)$ 0.15/0.25) |
| `--optimize`, `--max-evals N` (default 80) | also run the budgeted flat-table search |
| `--seed N` | seed of the train / held-out split |
| `--figures-top N` (default 3) | number of ranking rows that get heatmaps and volume figures |
| `--exposure per-camera\|shared` | exposure mode used for the severity model's CNR |
| `--sample-grid N` | target sample-grid columns (rows follow the aspect ratio) |
| `--verify-detectors`, `--verify-selection <json>` | render and run the real detectors on stratified views and fit the severity model |
| `--grid-convergence` | run the sample-grid convergence check (grids 5…21) instead of the study |
| `--out-dir <dir>` | output directory (required) |

```bash
cargo run --release -p calib-light-cli -- volume-study \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> \
  --out-dir out/volume_study

cargo run --release -p calib-light-cli -- volume-study \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> \
  --candidates extended --sensitivity --verify-detectors \
  --out-dir out/volume_study_verified
```

The command writes `study_report.json`, `ranking.csv`, `poses.csv` (one line per candidate, policy, target, sensor and reachable pose), `pose_cameras.csv`, `figures/*.svg|png` (pose heatmaps and volume illustrations of the top rows) and `summary.md`. Depending on the flags it also writes `detector_report.json` and `detector_observations.csv` (`--verify-detectors`), `flat_table_search.json` (`--optimize`), `default_spec.json` (`--dump-default-spec`) or `grid_convergence.md` (`--grid-convergence`).

### `calib-light table-sizing`

This command runs a budgeted sizing search of the flat table under the severity objective (`optimize_flat_table_with_progress`). It then re-evaluates the finalists on a finer grid, recommends the simplest design that is as good as the best within tolerance, and can optionally run a sensitivity study and a detector check. Its arguments (`TableSizingArgs`):

| Argument | Default | Meaning |
|---|---|---|
| `--spec <json>` | nominal study | `StationStudySpec`; its candidates are ignored |
| `--rigs a,b` | none | real rigs to add |
| `--radii-mm` | 200,250,300,350,400 | outer radii of the grid |
| `--sectors` | 1,6,8,12,16 | sector counts |
| `--rings` | 1,2,3 | ring counts |
| `--inner-mm` | 125 | table inner radius |
| `--top-k` | 3 | grid points polished |
| `--max-evals` | 160 | evaluation budget of the grid and polish stages |
| `--search-grid` | 9 | sample-grid columns of the grid and polish stages |
| `--finalist-grid` | 17 | sample-grid columns of the finalists, sensitivity and detector check |
| `--finalists` | 3 | finalists (plus the simplest design as good as the best) |
| `--search <search.json>` | none | reuse an earlier search with the same spec and rigs |
| `--sensitivity` | off | E-Ink $\sigma_{AG}$ and $\rho_w(405)$, inner radius 105 mm, mask pose error ±2 mm / ±1° |
| `--verify-detectors` | off | render and detect the recommended design, the top alternative, `T0` and `P` |
| `--out-dir <dir>` | required | output directory |

```bash
cargo run --release -p calib-light-cli -- table-sizing \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> \
  --radii-mm 250,300,350,400 --sectors 6,8,12 --rings 1,2,3 \
  --search-grid 9 --finalist-grid 17 \
  --sensitivity --verify-detectors \
  --out-dir out/table_sizing

# Re-use the search and only redo the finalist stages:
cargo run --release -p calib-light-cli -- table-sizing \
  --rigs <rig_3cam_export.json>,<rig_6cam_export.json> \
  --search out/table_sizing/search.json --sensitivity \
  --out-dir out/table_sizing_rerun
```

The command writes `search.json` (unless `--search` was given), `recommended_design.json` (the design with its parameters, policy, mask parameters, volume, sampler, targets, sensors, severity model, evaluation and top alternative) and `sizing.md`. With `--sensitivity` it also writes `sensitivity_pose_error.json`, and with `--verify-detectors` it also writes `detector_report.json` and `detector_observations.csv`.

### `calib-light station-design`

The static station of the real cell is designed by a second, smaller model (`crates/calib-light-core/src/station_design/`, `crates/calib-light-eval/src/station_design_eval.rs`): analytic emitters (a revolved diffuser or reflector surface with soft edges, optionally cut into a fixed pattern of sectors; a ring of LEDs), the display panel with its cover, crossed polarisers, and the mirror image of the station traced per target point for each camera. Each `(sensor, pattern, pose, camera)` view is rendered and given to the ring-grid detector, next to the same view under clean light with the same noise, at one fixed exposure per sensor.

Every sensor is judged only inside its own **working range**: the heights of the target centre above the plane of its entrance pupils, the height its cameras are focused at, tilts up to 24° at three azimuths and the lateral offsets that keep the active area inside a cylinder of radius 150 mm, weighted down toward the ends of the range. A sensor's loss is its weighted severe share plus a quarter of its weighted degraded share; a station is ranked by its worst sensor. The default sensors are the six-camera laser ring (75 … 175 mm), the three-camera rig (155 … 200 mm) and a nominal long-range six-camera ring (175 … 275 mm, etendue's `ring6_laser_long`). The command writes the tables of [`docs/station_design_report.md`](https://github.com/VitalyVorobyev/calib-light/blob/main/docs/station_design_report.md) and exports a station as a document for an independent renderer (`docs/assets/station_design/`).

| Argument | Meaning |
|---|---|
| `--sensors <json>` | sensors and their working ranges (`{"sensors": [{"id", "kind", "working_range": {"z_min_m", "z_max_m", "focus_m", "z_levels", "max_tilt_deg", "border_fraction"}}]}`; default: the three above, [`docs/assets/station_design/sensors.json`](https://github.com/VitalyVorobyev/calib-light/blob/main/docs/assets/station_design/sensors.json)) |
| `--range <id>=<min_mm>:<max_mm>[@<focus_mm>]` | override one sensor's working range |
| `--rig <id>=<json>` | calibration export of a sensor's rig (default: its nominal rig) |
| `--stations a,b` | station ids (default: every candidate); `--variants` adds the 525 nm and film variants |
| `--panels a,b` | panel variants: `clear`, `anti_glare`, `clear_air_gap`, `clear_white15`, `clear_white25` |
| `--poses ranges\|real` | each sensor's working range, or the envelopes of the real procedures cut to it |
| `--sector-patterns N` | also cut fixed per-sensor patterns of `N` sectors from the best all-on table |
| `--target-exposure-ms T` | exposure of the first sensor's target frame; the station's drive follows from it |
| `--export a,b`, `--export-dir <dir>` | write station documents |
| `--out-dir <dir>` | evaluations (re-used when present), `sensors.json`, `summary.md`, documents (required) |

```bash
cargo run --release -p calib-light-cli -- station-design \
  --rig rig6=<rig_6cam_export.json> --rig rig3=<rig_3cam_export.json> \
  --stations table_r90_350_z0_soft,ring_r200_n24 --sector-patterns 16 \
  --export table_r90_350_z0_soft --out-dir out/station_design
```

### Station explorer (web app)

Start the server and open the app (see `README.md`):

```bash
# development: API on 127.0.0.1:3030, Vite dev server on 127.0.0.1:5173
cargo run -p calib-light-server
cd web && bun install && bun run dev

# single server: serves the built SPA on 127.0.0.1:3030
cd web && bun install && bun run build && cd ..
cargo run --release -p calib-light-server -- --static-dir web/dist
```

Select **Station** in the workspace navigation rail. The explorer calls `/api/station/study/defaults`, `/api/station/pose-eval` and the asynchronous `/api/station/study/*` and `/api/station/flat-table-search/*` jobs (`crates/calib-light-server/src/station_study_api.rs`). It has three parts:

- **Left rail** (Simple / Expert):
  - **Design**: Table / Reflector / Reference candidates, table geometry, illumination policy (All ON, Mask, Balanced, Oracle and Per camera, with the last two marked as bounds), target and sensor.
  - **Pose**: height $z$, tilt, tilt azimuth, lateral offset, offset direction and yaw.
  - **Volume**: cylinder or frustum working volume, plus the Quick / Standard / Dense pose-sampler density.
  - **Study**: launches the volume study and the flat-table search.
- **Main view**: a **Top** view or a **3D** view of the station and target, with layer toggles for specular footprints, mirror hits, the target sample grid, the working volume and (in 3D) volume-field slices, and a camera legend.
- **Right panel**: the pose verdict (channels ON, electrical power, resolved policy), A/B pins for comparing designs, and three tabs:
  - **This pose**: target maps (Irradiance, Diffuse, Specular, Glare/Diffuse, Contrast; samples the camera does not see are hatched) and the per-camera KPI table (CNR, gradient, GDR, Michelson, $U$, seen fraction, darkest white electrons, with the limiting value underlined).
  - **Volume**: the ranking (fewest severe pairs first), severity by stratum (select a cell to jump to its worst pose) and KPIs against height.
  - **Search**: flat-table search results; select a row to load it into the Design tab.

  The `[` and `]` keys cycle through the cameras.

**References:** [NI lighting guide (vendor note)](references.md#ni-lighting); [Edmund Optics dome lights (vendor note)](references.md#edmund-dome).
