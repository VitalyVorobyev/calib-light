# Conventions

*Implementation: `crates/calib-light-physics/src/geometry.rs` (`Pose3`), `crates/calib-light-physics/src/camera.rs` (`CameraSpec`, `CameraRig`), `crates/calib-light-core/src/target_frame.rs` (target frame and its conversion), `crates/calib-light-core/src/pattern.rs` (target feature positions)*

---

This page is the single reference for the frames, names, units and wire formats CalibLight uses. Every other chapter, the JSON documents, the HTTP API and the CLI follow it. Where CalibLight differs from its neighbours, [calibration-rs](https://github.com/VitalyVorobyev/calibration-rs) and [etendue](https://github.com/VitalyVorobyev/etendue), the difference and the conversion are stated here.

## Transform naming

A rigid transform is named `a_se3_b`: it maps coordinates in frame `b` to coordinates in frame `a`,

$$
\mathbf{p}_a = T_{a \leftarrow b}\,\mathbf{p}_b, \qquad \texttt{a\_se3\_b} \equiv T_{a \leftarrow b}.
$$

Read right to left, `a_se3_b` is also *the pose of frame `b` expressed in frame `a`*: its translation is the origin of `b` in `a`-coordinates and its rotation columns are `b`'s axes in `a`. Names compose by cancelling the inner frame, `a_se3_c = a_se3_b * b_se3_c`, and invert by swapping the frames, `b_se3_a = a_se3_b⁻¹`. This is the convention of calibration-rs (its ADR 0009) and etendue.

The transforms that appear in documents and APIs:

| Name | Maps | Where |
|---|---|---|
| `world_se3_rig` | rig → world (the rig's pose in the world) | `CameraRig::world_se3_rig` |
| `cam_se3_rig` | rig → camera (OpenCV extrinsics) | `CameraSpec::cam_se3_rig` |
| `world_se3_cam`, `cam_se3_world` | camera ↔ world | `CameraSpec::world_se3_cam(world_se3_rig)`, `cam_se3_world(world_se3_rig)`; `cameras_3d[].world_se3_cam` in `/api/irradiance` responses |
| `world_se3_target` | target → world (the target's pose) | `SceneConfig::active_pose`, `PoseSweepConfig` poses |
| `station_se3_rig`, `station_se3_camera`, `station_se3_target` | rig, camera, target → station | station studies (see [Station illumination](station-illumination.md)) |
| `rig_se3_target`, `cam_se3_target` | target → rig, target → camera | read from `vision-calibration` exports by `import-rig` |

Short local names in the code (`iso_st_rig`, `w_c`) follow the same order: the first frame is the destination.

> **Renamed field.** `CameraRig`'s rig pose used to be called `rig_se3_world`, although its value was always rig → world. Scene files that carry `rig_se3_world` are still read and are written with `world_se3_rig` (see [Versions and renamed names](#versions-and-renamed-names)). The value and its meaning did not change.

## Wire format of a pose

A pose is serialized as a `Pose3`, which is identical to nalgebra's `Isometry3` serde form and to calibration-rs's `Iso3`:

```json
{ "rotation": [qx, qy, qz, qw], "translation": [tx, ty, tz] }
```

The quaternion is a Hamilton unit quaternion with the scalar **last**; it is re-normalized when read. The translation is in metres. The Euler angles of a pose-sweep grid (`PoseSweepConfig::Grid`: `rx_deg`, `ry_deg`, `rz_deg`) are converted with nalgebra's `UnitQuaternion::from_euler_angles(roll, pitch, yaw)`, i.e. $R = R_z(\text{yaw})\,R_y(\text{pitch})\,R_x(\text{roll})$.

## Frames

### World

Right-handed, metres, $+Z$ up (the 3D views use `@vitavision/three`'s Z-up scene). A bench scene places an upward-looking sensor near the origin, looking roughly along $+Z$.

### Rig

The rigid chassis that carries the cameras and any rig-mounted LEDs. `CameraRig::world_se3_rig` places it in the world. A rig imported from `vision-calibration` is in the calibration's rig frame (usually camera 0), and the importer sets `world_se3_rig` to the identity.

### Camera

OpenCV: $+X$ right, $+Y$ down, $+Z$ forward along the optical axis, origin at the projection centre. `CameraSpec::cam_se3_rig` is the camera's extrinsic transform exactly as calibration-rs exports it. The entrance pupil sits `entrance_pupil_offset_z_m` along $+Z$ from the projection centre. Pixel coordinates are `(u, v)`, `u` to the right and `v` down, with $(u, v) = (f_x s_x + c_x,\ f_y s_y + c_y)$ where $s$ is the normalized coordinate after distortion and the Scheimpflug tilt.

**Focus and pupils.** For focus and blur the camera is etendue-optics' (ADR 0006). The centre of projection is the lens's entrance pupil, and `focus_distance_m` is measured from it along $+Z$ to the in-focus point on the axis (`FocusReference::EntrancePupil`). `pupil_magnification` ($m_p$, default 1) places the entrance pupil relative to the lens; with $m_p = 1$ the pupils are at the lens and the focus distance is the thin lens's object distance. `sensor_tilt` is the calibrated (calibration-rs model) tilt. The physical tilt that places the plane of best focus is the crate's `physical_tilt_from_model(τ′, m_p)`, and the two are equal when $m_p = 1$. `entrance_pupil_offset_z_m` only places the aperture used by the glare and visibility checks; it does not move the centre of projection.

### Target

A planar target lies in its own $z = 0$ plane and is **centred** on its pattern:

- $+X$ is print-right and $+Y$ is **print-down** (the row direction of the pattern), so $+Z = X \times Y$ points *into* the print;
- the front (patterned, reflective) face therefore faces **$-Z$**: its outward normal is $\hat{\mathbf{n}}_T = (0, 0, -1)$ (`target_frame::TARGET_FRONT_NORMAL`);
- the origin is the centre of the feature lattice: for a PuzzleBoard the centre of the `rows × cols` cell grid, for a RingGrid the centre of the bounding box of the ring centres. A `vision-calibration` export whose board origin is a corner is shifted by `target_origin_offset_m`.

With these choices, a target at `cam_se3_target = (I, [0, 0, d])` sits at distance $d$ in front of a camera, faces it, and reads un-mirrored: the board's $+X/+Y$ coincide with the camera's $+X/+Y$. A feature's ground-truth position is `position_target_m = [x, y, 0]` in this frame.

### Station

Station studies work in a **station frame** whose $+Z$ is the axis of the light table, pointing from the sensor toward the working volume. Cameras are placed in it by `station_se3_camera` (or by a rig and `station_se3_rig`), targets by `station_se3_target`. The station frame is a world frame in the sense above; it is detailed in [Station illumination](station-illumination.md).

## How the frames map to calibration-rs and etendue

| Convention | CalibLight | calibration-rs | etendue |
|---|---|---|---|
| Transform names | `a_se3_b` maps b → a | same (ADR 0009) | same |
| Pose wire format | `{"rotation":[qx,qy,qz,qw],"translation":[…]}` | same (`Iso3`) | same |
| Camera frame | OpenCV | OpenCV | OpenCV |
| World | $+Z$ up | no fixed axis convention | $+Z$ up |
| Target orientation | $+Y$ print-down, front faces $-Z$ | the detected points' frame: $+Y$ print-down (calib-targets board space), so the visible face is $-Z$ | $+Y$ print-**up**, front faces $+Z$ |
| Target origin | centre of the feature lattice | the detector's board origin (calib-targets board space, not centred) | centre of the printed board |
| Units | SI (m, rad, W); suffixed fields otherwise | m, rad | m, rad |

CalibLight's target frame and etendue's (also lab-ui's `TargetBoard`) differ by a half-turn about the target $X$ axis, $R_x(\pi)$:

$$
\mathbf{p}_{\text{etendue}} = R_x(\pi)\,\mathbf{p}_{\text{CalibLight}} = (x,\,-y,\,-z), \qquad
T_{a \leftarrow \text{target}_{\text{etendue}}} = T_{a \leftarrow \text{target}} \, R_x(\pi).
$$

Use `calib_light_core::target_frame` to convert, never an ad-hoc sign flip:

- `ecosystem_target_se3_target()` is the transform $R_x(\pi)$ (its own inverse);
- `target_point_to_ecosystem` / `target_point_from_ecosystem` convert a target-frame point;
- `pose_to_ecosystem(a_se3_target)` returns `a_se3_ecosystem_target`, and `pose_from_ecosystem` is its inverse.

The conversion does not move the origin. etendue centres the target on the printed board, CalibLight on the feature lattice; when the board has asymmetric margins, add that offset separately.

calibration-rs itself only sees the target points it is given. A `vision-calibration` export from real detections is expressed in the calib-targets board frame ($+Y$ print-down), which has the same orientation as CalibLight's, so `import-rig` uses its `rig_se3_target` / `cam_se3_target` poses without rotation; a corner origin is handled by `target_origin_offset_m`.

## Units and field suffixes

Computation is in SI: metres, radians, seconds, watts, $\text{W/m}^2$ (irradiance), $\text{W/(m}^2\,\text{sr)}$ (radiance), electrons. A field that uses another unit says so in its name: `_mm`, `_um`, `_nm` (wavelength), `_deg`, `_ms` (exposure), `_px`, `_dn`. A field without a suffix is SI. Uncertain physical parameters are `Tagged<T>` with a provenance of `Measured`, `Datasheet` or `Assumed` (see [Optimization, Provenance & Verification](optimization-and-provenance.md)).

## Serialized documents

`SceneConfig` (`*.scene.json`), the station and study requests and the HTTP API use serde with `snake_case` field and variant names. They follow calibration-rs's serde contract, which is the reference wherever the projects differ.

### Enum tags

An enum is internally tagged (`#[serde(tag = "…", rename_all = "snake_case")]`), and the tag key says what kind of enum it is, as in calibration-rs:

| Tag key | Used for | calibration-rs | CalibLight |
|---|---|---|---|
| `type` | camera-model parameters | `ProjectionParams`, `DistortionParams`, `SensorParams` | `DistortionModel`, `SensorTilt` |
| `kind` | document and API enums | `TargetSpec`, `UncertaintyUnavailable`, `Progress`, … | everything else: `TargetPattern`, `BeamProfile`, `MountFrame`, `OpticalModifier`, `PoseSweepConfig`, the station and study enums, … |
| `mode`, `status` | a field that is a mode or a status | e.g. `HandeyeMountSpec` (`mode`), `Uncertainty` (`status`) | `NearFieldRefinement`, `SpecularRefinement` (`mode`) |

etendue currently deviates: most of its document enums tag on `type`.

The camera-model enums carry calibration-rs's names too: `DistortionModel` is `{"type": "none"}` or `{"type": "brown_conrady5", "k1", "k2", "k3", "p1", "p2", "iters"}`, `SensorTilt` is `{"type": "identity"}` or `{"type": "scheimpflug", "tilt_x", "tilt_y"}` (radians; OpenCV's `tau_x`/`tau_y` are read too). A calibration-rs camera's `distortion` and `sensor` blocks can be pasted into a `CameraSpec` (`sensor` is read as `sensor_tilt`). What remains different from a calibration-rs camera block: the intrinsics are flat fields `fx`, `fy`, `cx`, `cy` (calibration-rs nests them in `intrinsics` and has `skew`); there is no `projection` (always pinhole); only `none` and `brown_conrady5` distortions and `identity` and `scheimpflug` sensors exist; and `iters` is the iteration count of CalibLight's own damped Newton undistortion, clamped to 5–30 (calibration-rs reads `0` as 20).

### Versions and renamed names

`SceneConfig` carries `schema_version`. A new field always has a default and is skipped when empty, so older files keep loading. A renamed name is still read and only the new one is written; an older scene is upgraded as it loads, so saving it again writes the current form and version.

| Scene version | Change | Old name, still read |
|---|---|---|
| 3 | `DofModelConfig::detector_ratio` (the detector constant `k_d`); new optional `CameraSpec::pupil_magnification` (default 1) | `coc_blur_scale` |
| 2 | `CameraRig::world_se3_rig` | `rig_se3_world` |
| 2 | `DistortionModel` tag `type` | `kind` |
| 2 | `SensorTilt` tag `type`; `tilt_x`, `tilt_y` | `kind`; `tilt_x_rad`, `tilt_y_rad` |
| 2 | `MountFrame` tag `kind` | `frame` |
| 1 | first versioned scene | |

serde has no alias for an internal tag key, so a renamed tag is read through `calib_light_physics::serde_compat` (the enum declares `#[serde(remote = "Self")]`; the shared helper renames the legacy key before the derived deserializer runs). The Studio applies the same upgrade to scenes it reads from its stored presets and from files (`web/src/api/legacy.ts`). The web Studio's TypeScript types (`web/src/types/api.ts`) mirror the serde names exactly.

Hand-written inputs are not `deny_unknown_fields` (calibration-rs makes its hand-written dataset specs strict): unknown keys are ignored, so a misspelled optional key silently takes its default.
