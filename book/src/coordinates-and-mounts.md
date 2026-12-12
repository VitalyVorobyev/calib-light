# Coordinate Frames & Rigid Mounts

*Implementation: `crates/calib-light-physics/src/geometry.rs` (`Pose3`, pose sweeps), `crates/calib-light-physics/src/camera.rs` (`CameraRig`, `CameraSpec`), `crates/calib-light-physics/src/source.rs` (`MountFrame`, source resolution)*

---

## Frames in Brief

The frames, the `a_se3_b` naming rule, the pose wire format and the comparison with calibration-rs and etendue are defined once, in [Conventions](conventions.md). In short:

1. **World ($\text{W}$)**: right-handed, metres, $+Z$ up.
2. **Rig ($\text{R}$)**: the chassis carrying the cameras and rig-mounted LEDs, placed in the world by `world_se3_rig` ($T_{W \leftarrow R}$).
3. **Camera ($\text{C}_i$)**: OpenCV ($+X$ right, $+Y$ down, $+Z$ forward), placed on the rig by `cam_se3_rig` ($T_{C_i \leftarrow R}$), as `vision-calibration` exports it. Hence

$$
T_{C_i \leftarrow W} = T_{C_i \leftarrow R} \, T_{W \leftarrow R}^{-1}, \qquad
T_{W \leftarrow C_i} = T_{W \leftarrow R} \, T_{C_i \leftarrow R}^{-1}.
$$

4. **Target ($\text{T}$)**: the planar board in its $z = 0$ plane, centred on its feature lattice, $+X$ print-right, $+Y$ print-down; the patterned face points along **$(0, 0, -1)_T$**, so a target at `[0, 0, +Z]` with identity rotation in front of a camera at the origin looking along $+Z$ faces the camera and reads un-mirrored:

$$
\mathbf{n}_W = R_{W \leftarrow T} \begin{bmatrix} 0 \\ 0 \\ -1 \end{bmatrix}.
$$

This target frame is a half-turn $R_x(\pi)$ from etendue's and lab-ui's (front face $+Z$, print-down $-Y$); [Conventions](conventions.md#how-the-frames-map-to-calibration-rs-and-etendue) gives the conversion.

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
