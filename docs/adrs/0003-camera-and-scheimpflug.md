# ADR 0003: Multi-Camera Rig & Scheimpflug Tilted-Sensor Model

- **Status**: Accepted
- **Date**: 2026-12-01

## Context

Real calibration setups span single upward-looking cameras, stereo pairs, tri-camera rigs, and multi-camera laser-triangulation rigs with tilted **Scheimpflug** sensors (e.g., $\tau_x = 0^\circ$, $\tau_y = 14.83^\circ$). Lighting designs must be evaluated across every camera in the rig simultaneously, and the geometry must match existing calibration exports from `vision-calibration`.

## Decision

1. **Rig-centric transforms**: Model a `CameraRig` with `rig_se3_world` and a vector of `CameraSpec` entries each storing `cam_se3_rig` ($T_{C \leftarrow R}$), matching `vision-calibration` export schemas (`rig_extrinsics_export`, `rig_handeye_export`, `rig_laserline_device_export`).
2. **OpenCV Scheimpflug homography**: Implement `SensorTilt::Scheimpflug { tilt_x_rad, tilt_y_rad }` using the exact OpenCV `tilt_projection_matrix(tau_x, tau_y) = proj_z * Ry(tau_y) * Rx(tau_x)` and its analytical inverse so both forward projection (ground-truth features) and pixel back-projection (synthetic image ray-plane intersection) are exact and mutually consistent to machine precision.
3. **Brown-Conrady 5 distortion**: Support radial $(k_1, k_2, k_3)$ and tangential $(p_1, p_2)$ distortion with damped Newton undistortion for pixel ray casting.

## Consequences

- **Positive**: Imported calibrated rigs project and unproject identically to `vision-calibration`; Scheimpflug keystoning and off-axis $\cos^4\theta$ falloff are captured accurately in both synthetic images and 3D frusta.
- **Negative**: Forward synthetic rendering traces one primary ray (or supersample grid) per pixel with Newton undistortion, which is slightly slower than planar homography rasterization (mitigated by `rayon` parallelism).

## Amendment (2026-12-12): transform names follow `a_se3_b`

The rig pose of decision 1 was named `rig_se3_world` although it maps Rig coordinates to World ($T_{W \leftarrow R}$). Under the `a_se3_b` rule shared with calibration-rs (ADR 0009) and etendue, `a_se3_b` maps `b` to `a`, so the field is renamed `world_se3_rig`. The value is unchanged; scene files that carry `rig_se3_world` are still read (serde alias) and are written with the new name. `cam_se3_rig` already followed the rule. The book's Conventions chapter is the reference for frames and names.

## Amendment (2026-12-12): camera parameters serialize like calibration-rs's

`DistortionModel` and `SensorTilt` serialize like calibration-rs's `DistortionParams` and `SensorParams`: tagged on `type` (was `kind`), and the Scheimpflug tilts of decision 2 are `tilt_x`/`tilt_y` in radians (were `tilt_x_rad`/`tilt_y_rad`; OpenCV's `tau_x`/`tau_y` are read too). A calibration-rs camera's `distortion` and `sensor` blocks therefore paste into a `CameraSpec`. Scene schema version 2; version-1 files are still read and are written in the new form. The book's Conventions chapter lists the renamed names and what still differs from a calibration-rs camera block.
