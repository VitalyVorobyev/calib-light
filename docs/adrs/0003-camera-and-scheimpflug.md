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
