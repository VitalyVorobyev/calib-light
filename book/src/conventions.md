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

> **Renamed field.** `CameraRig`'s rig pose used to be called `rig_se3_world`, although its value was always rig → world. Scene files that carry `rig_se3_world` are still read (the old name is a serde alias) and are written with `world_se3_rig`. The value and its meaning did not change.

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

`SceneConfig` (`*.scene.json`, versioned by `schema_version`), the station and study requests and the HTTP API use serde with `snake_case` field names. Internally tagged enums carry their variant in a `kind` field (a few use another key, such as `MountFrame`'s `frame`; calibration-rs and etendue use `type`). A new field always has a default, so older files keep loading, and a renamed field keeps its old name as a read alias (as `rig_se3_world` above). The web Studio's TypeScript types (`web/src/types/api.ts`) mirror the serde names exactly.
