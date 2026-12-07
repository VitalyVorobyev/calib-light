use nalgebra::{Isometry3, Matrix3, Point3, Quaternion, Translation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};

/// 3D rigid-body transform serialized compatibly with `vision-calibration` `Iso3`.
///
/// Rotation is stored as `[qx, qy, qz, qw]` and translation as `[tx, ty, tz]` in meters.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose3 {
    pub rotation: [f64; 4],
    pub translation: [f64; 3],
}

impl Default for Pose3 {
    fn default() -> Self {
        Self::identity()
    }
}

impl Pose3 {
    /// Identity transform.
    pub fn identity() -> Self {
        Self {
            rotation: [0.0, 0.0, 0.0, 1.0],
            translation: [0.0, 0.0, 0.0],
        }
    }

    /// Construct from `nalgebra::Isometry3<f64>`.
    pub fn from_isometry(iso: &Isometry3<f64>) -> Self {
        let q = iso.rotation.coords;
        let t = iso.translation.vector;
        Self {
            rotation: [q.x, q.y, q.z, q.w],
            translation: [t.x, t.y, t.z],
        }
    }

    /// Convert to `nalgebra::Isometry3<f64>`, re-normalizing the quaternion.
    pub fn to_isometry(&self) -> Isometry3<f64> {
        let q = Quaternion::new(
            self.rotation[3],
            self.rotation[0],
            self.rotation[1],
            self.rotation[2],
        );
        let uq = if q.norm_squared() > 1e-24 {
            UnitQuaternion::from_quaternion(q)
        } else {
            UnitQuaternion::identity()
        };
        let t = Translation3::new(
            self.translation[0],
            self.translation[1],
            self.translation[2],
        );
        Isometry3::from_parts(t, uq)
    }

    /// Construct from intrinsic/extrinsic XYZ Euler angles in degrees (`roll, pitch, yaw`) and translation in meters.
    pub fn from_xyz_deg_translation(rx_deg: f64, ry_deg: f64, rz_deg: f64, t_m: [f64; 3]) -> Self {
        let uq = UnitQuaternion::from_euler_angles(
            rx_deg.to_radians(),
            ry_deg.to_radians(),
            rz_deg.to_radians(),
        );
        Self::from_isometry(&Isometry3::from_parts(
            Translation3::new(t_m[0], t_m[1], t_m[2]),
            uq,
        ))
    }

    /// Build a camera/sensor pose `T_world_from_local` whose `+Z` axis points toward `look_at`,
    /// with local `+Y` aligned as closely as possible to `up_hint` (OpenCV `+Z` forward, `+Y` down).
    pub fn look_at_opencv(origin: [f64; 3], target: [f64; 3], down_hint: [f64; 3]) -> Self {
        let pos = Point3::from(origin);
        let tgt = Point3::from(target);
        let z_axis = (tgt - pos).normalize();
        let hint = Vector3::from(down_hint);
        let mut x_axis = hint.cross(&z_axis);
        if x_axis.norm_squared() < 1e-12 {
            x_axis = Vector3::x();
        } else {
            x_axis = x_axis.normalize();
        }
        let y_axis = z_axis.cross(&x_axis).normalize();
        let rot_mat = Matrix3::from_columns(&[x_axis, y_axis, z_axis]);
        let uq = UnitQuaternion::from_matrix(&rot_mat);
        Self::from_isometry(&Isometry3::from_parts(
            Translation3::new(origin[0], origin[1], origin[2]),
            uq,
        ))
    }

    /// Transform a 3D point from local frame to parent frame.
    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        let out = self.to_isometry().transform_point(&Point3::from(p));
        [out.x, out.y, out.z]
    }

    /// Rotate a 3D direction vector from local frame to parent frame.
    pub fn transform_vector(&self, v: [f64; 3]) -> [f64; 3] {
        let out = self.to_isometry().transform_vector(&Vector3::from(v));
        [out.x, out.y, out.z]
    }

    /// Inverse rigid transform.
    pub fn inverse(&self) -> Self {
        Self::from_isometry(&self.to_isometry().inverse())
    }

    /// Compose `self * rhs`.
    pub fn mul(&self, rhs: &Self) -> Self {
        Self::from_isometry(&(self.to_isometry() * rhs.to_isometry()))
    }
}

/// Named target pose (`world_se3_target`, mapping Target points to World).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NamedPose {
    pub name: String,
    pub pose: Pose3,
}

/// Inclusive 1D linear grid axis specification.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SweepAxis {
    pub min: f64,
    pub max: f64,
    pub steps: usize,
}

impl SweepAxis {
    /// Construct a constant single-value axis.
    pub fn fixed(val: f64) -> Self {
        Self {
            min: val,
            max: val,
            steps: 1,
        }
    }

    /// Sample values along the axis.
    pub fn values(&self) -> Vec<f64> {
        let n = self.steps.max(1);
        if n == 1 || (self.max - self.min).abs() < 1e-15 {
            return vec![self.min];
        }
        (0..n)
            .map(|i| self.min + (self.max - self.min) * (i as f64) / ((n - 1) as f64))
            .collect()
    }
}

/// Configuration of a calibration pose sweep.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PoseSweepConfig {
    /// Cartesian grid around nominal target pose axes (`world_se3_target`).
    Grid {
        x_m: SweepAxis,
        y_m: SweepAxis,
        z_m: SweepAxis,
        rx_deg: SweepAxis,
        ry_deg: SweepAxis,
        rz_deg: SweepAxis,
    },
    /// Explicit list of named poses (e.g. cobot waypoints or imported poses).
    Explicit { poses: Vec<NamedPose> },
}

impl PoseSweepConfig {
    /// Expand into concrete named poses in World coordinates (`world_se3_target`).
    pub fn expand(&self) -> Vec<NamedPose> {
        match self {
            PoseSweepConfig::Explicit { poses } => poses.clone(),
            PoseSweepConfig::Grid {
                x_m,
                y_m,
                z_m,
                rx_deg,
                ry_deg,
                rz_deg,
            } => {
                let mut out = Vec::new();
                for &z in &z_m.values() {
                    for &x in &x_m.values() {
                        for &y in &y_m.values() {
                            for &rx in &rx_deg.values() {
                                for &ry in &ry_deg.values() {
                                    for &rz in &rz_deg.values() {
                                        let name = format!(
                                            "z={:.0}mm x={:.0}mm y={:.0}mm r=({:.0},{:.0},{:.0})°",
                                            z * 1000.0,
                                            x * 1000.0,
                                            y * 1000.0,
                                            rx,
                                            ry,
                                            rz
                                        );
                                        out.push(NamedPose {
                                            name,
                                            pose: Pose3::from_xyz_deg_translation(
                                                rx,
                                                ry,
                                                rz,
                                                [x, y, z],
                                            ),
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
                out
            }
        }
    }
}
