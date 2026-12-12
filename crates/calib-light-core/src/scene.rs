use serde::{Deserialize, Serialize};

use crate::camera::CameraRig;
use crate::geometry::{Pose3, PoseSweepConfig};
use crate::material::TargetMaterial;
use crate::pattern::TargetPattern;
use crate::source::LightingLayout;

/// Current scene schema version.
///
/// - `2`: serialized names follow calibration-rs: `CameraRig::world_se3_rig` (was
///   `rig_se3_world`), `DistortionModel` and `SensorTilt` tagged on `type` (was `kind`),
///   `SensorTilt::Scheimpflug` tilts `tilt_x`/`tilt_y` (were `tilt_x_rad`/`tilt_y_rad`),
///   `MountFrame` tagged on `kind` (was `frame`). Version-1 files load unchanged: every old name
///   is still read (serde aliases and `calib_light_physics::serde_compat`), and a version-1 file
///   saved again is written in version-2 form. Nothing else differs.
/// - `3`: optics come from etendue-optics (ADR 0006): `DofModelConfig::detector_ratio` (was
///   `coc_blur_scale`; the detector constant `k_d`), and the optional
///   `CameraSpec::pupil_magnification` (default 1). Older files load unchanged.
/// - `1`: the first versioned scene.
pub const SCENE_SCHEMA_VERSION: u32 = 3;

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
    /// Always [`SCENE_SCHEMA_VERSION`] once read: an older file is upgraded as it loads (its old
    /// names are read), so the scene is written back in the current form and version.
    #[serde(
        default = "default_schema_version",
        deserialize_with = "upgrade_schema_version"
    )]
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

/// Reads a scene's version; versions older than [`SCENE_SCHEMA_VERSION`] are upgraded to it.
fn upgrade_schema_version<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<u32, D::Error> {
    let version = u32::deserialize(deserializer)?;
    Ok(version.max(SCENE_SCHEMA_VERSION))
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

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use super::*;
    use crate::presets::{get_preset, list_presets};

    /// Rewrites a current scene in version-1 form: the old tag keys, field names and version, and
    /// without the fields added since.
    fn to_version_1(value: &mut Value) {
        match value {
            Value::Object(map) => {
                for (key, child) in map.iter_mut() {
                    if let Value::Object(inner) = child {
                        let rename =
                            |inner: &mut serde_json::Map<String, Value>, a: &str, b: &str| {
                                if let Some(v) = inner.remove(a) {
                                    inner.insert(b.to_owned(), v);
                                }
                            };
                        match key.as_str() {
                            "mount" => rename(inner, "kind", "frame"),
                            "distortion" => rename(inner, "type", "kind"),
                            "dof_model" => rename(inner, "detector_ratio", "coc_blur_scale"),
                            "sensor_tilt" => {
                                rename(inner, "type", "kind");
                                rename(inner, "tilt_x", "tilt_x_rad");
                                rename(inner, "tilt_y", "tilt_y_rad");
                            }
                            _ => {}
                        }
                    }
                    to_version_1(child);
                }
                if let Some(v) = map.remove("world_se3_rig") {
                    map.insert("rig_se3_world".to_owned(), v);
                }
                map.remove("pupil_magnification");
                if map.contains_key("schema_version") {
                    map.insert("schema_version".to_owned(), json!(1));
                }
            }
            Value::Array(items) => items.iter_mut().for_each(to_version_1),
            _ => {}
        }
    }

    #[test]
    fn a_version_1_scene_loads_and_is_written_back_in_current_form() {
        for preset in list_presets() {
            let scene = get_preset(&preset.id).expect("preset");
            let current = serde_json::to_value(&scene).expect("serializes");
            let mut legacy = current.clone();
            to_version_1(&mut legacy);
            let text = legacy.to_string();
            assert!(text.contains("\"frame\":") && text.contains("rig_se3_world"));
            let read: SceneConfig = serde_json::from_value(legacy).expect("version 1 reads");
            assert_eq!(read, scene, "{}", preset.id);
            assert_eq!(read.schema_version, SCENE_SCHEMA_VERSION);
            assert_eq!(serde_json::to_value(&read).expect("serializes"), current);
        }
    }
}
