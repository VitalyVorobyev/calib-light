# Coordinate Frames & Rigid Mounts

*Implementation: `crates/calib-light-core/src/geometry.rs`, `crates/calib-light-core/src/source.rs`*

---

## Frame Conventions

CalibLight strictly follows **OpenCV right-handed camera conventions** (`+X` right, `+Y` down, `+Z` forward along the optical axis) paired with `nalgebra::Isometry3<f64>`:

1. **World Frame ($\text{W}$)**: Fixed bench coordinate system (`+Z` typically upward from the bench toward the cobot, or matching the rig base frame).
2. **Rig Frame ($\text{R}$)**: Rigid chassis carrying all cameras and rig-mounted LEDs, positioned in World by `rig_se3_world` ($T_{W \leftarrow R}$).
3. **Camera Frame ($\text{C}_i$)**: Each camera's optical center, positioned relative to the Rig by OpenCV extrinsics `cam_se3_rig` ($T_{C_i \leftarrow R}$), directly matching `vision-calibration` JSON exports. World-to-camera and camera-to-world transforms are:

$$
T_{C_i \leftarrow W} = T_{C_i \leftarrow R} \, T_{W \leftarrow R}^{-1}, \qquad
T_{W \leftarrow C_i} = T_{W \leftarrow R} \, T_{C_i \leftarrow R}^{-1}.
$$

4. **Target Frame ($\text{T}$)**: Centered on the planar calibration board (`[-W/2, W/2] x [-H/2, H/2]`). By convention, the target's active patterned face points along **$(0, 0, -1)_T$** so that when a target is placed at `[0, 0, +Z]` with identity rotation above a camera at `[0, 0, 0]` looking along `+Z`, the patterned face directly faces the camera:

$$
\mathbf{n}_W = R_{W \leftarrow T} \begin{bmatrix} 0 \\ 0 \\ -1 \end{bmatrix}.
$$

All 3D pose inputs are serialized as unit quaternions `[qx, qy, qz, qw]` and metric translations `[x, y, z]` (`Pose3`), preserving exact roundtrips with `vision-calibration`.

---

## Rigid Light-Source Mounting (`MountFrame`)

Illumination rigs differ across benches: LEDs may be fixed to the optical table (`World`), bolted to a camera enclosure (`Rig`), co-axial on a lens barrel (`Camera { camera_id }`), or attached to the robot end-effector (`Target`).

`resolve_world_sources()` computes every enabled emitter's world position and unit optical axis strictly according to its `MountFrame`:

$$
T_{\text{src}} = \begin{cases}
I_4, & \text{World} \\
T_{W \leftarrow R}, & \text{Rig} \\
T_{W \leftarrow R} \, T_{C_k \leftarrow R}^{-1}, & \text{Camera}(k) \\
T_{W \leftarrow T}, & \text{Target}
\end{cases}
$$

Only `MountFrame::Target` emitters move when the cobot articulates `active_pose` or evaluates a multi-pose sweep. Verified by unit test `fixed_leds_stay_stationary_while_target_mounted_leds_move` in `crates/calib-light-core/src/lib.rs`.

---

## Pose Sweep Envelopes

Instead of designing LEDs for one nominal distance $Z_0$, CalibLight expands either a 6-axis separable Cartesian grid (`PoseSweepConfig::Grid` over $X, Y, Z, R_x, R_y, R_z$) or an imported `vision-calibration` trajectory (`PoseSweepConfig::Explicit`).

All pose-sweep metrics and A/B comparisons evaluate across **all cameras $\times$ all sweep poses** and report worst-case and mean KPIs so dead zones, extreme-tilt glare spikes, or defocus drops at the boundary of the calibration volume cannot hide behind on-axis averages.
