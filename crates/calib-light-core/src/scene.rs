use serde::{Deserialize, Serialize};

use crate::camera::CameraRig;
use crate::geometry::{Pose3, PoseSweepConfig};
use crate::material::TargetMaterial;
use crate::pattern::TargetPattern;
use crate::source::LightingLayout;

/// Current scene schema version.
pub const SCENE_SCHEMA_VERSION: u32 = 1;

/// Planar target specification.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetSpec {
    pub width_m: f64,
    pub height_m: f64,
    pub material: TargetMaterial,
    pub pattern: TargetPattern,
}

/// Complete serializable CalibLight simulation scene.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SceneConfig {
    #[serde(default = "default_schema_version")]
    pub schema_version: u32,
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub rig: CameraRig,
    pub target: TargetSpec,
    pub lighting: LightingLayout,
    /// Active target pose (`world_se3_target`) inspected in 3D view & single-frame render.
    pub active_pose: Pose3,
    /// Multi-pose calibration evaluation sweep.
    pub pose_sweep: PoseSweepConfig,
}

fn default_schema_version() -> u32 {
    SCENE_SCHEMA_VERSION
}

impl SceneConfig {
    /// Physical outer dimensions `(width_m, height_m)` of the planar target.
    pub fn target_dimensions_m(&self) -> (f64, f64) {
        (
            self.target.width_m.max(0.005),
            self.target.height_m.max(0.005),
        )
    }
}
