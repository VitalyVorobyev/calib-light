//! The levels of a station document's light over each rig's working range: the station-design
//! study's light map ([`station_view_map`]) of every camera at every height and tilt, at the
//! rig's target-frame exposure. What a station's light gives the detector (paper level,
//! contrast, the cover's mirror image), not the share of markers found: that needs the blur of
//! the real lenses and the cell predictor's etendue inputs.

use nalgebra::{Isometry3, Translation3, Vector3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::export::StationDocument;
use super::light_map::{LightMapOptions, station_view_map};
use super::panel::feature_radius_m;
use super::poses::WorkingRange;
use super::rigs::DesignRig;
use super::sensors::StudySensors;
use crate::geometry::Pose3;
use crate::study_volume::PoseStratum;

/// Node spacing (m) of the light maps behind the levels: coarser than the study's 0.6 mm, which
/// moves no level by more than a few per cent and keeps a document's levels to seconds.
pub const LEVELS_NODE_STEP_M: f64 = 0.002;

/// One camera's levels at one pose; well fractions are electrons over the full well at the
/// rig's exposure.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraLevels {
    pub camera: String,
    /// Share of the active area inside the image.
    pub seen_share: f64,
    /// Median white and black ink (diffuse, without the veil).
    pub white_well: f64,
    pub black_well: f64,
    /// The 99.5th percentile of white ink plus the veil: at or above 1 the view clips.
    pub peak_well: f64,
    /// Median and 95th percentile of the veil over the white level.
    pub veil_ratio_median: f64,
    pub veil_ratio_p95: f64,
    /// Share of the seen area where the veil steps by more than a quarter of the ink's
    /// modulation across one marker (a mirror edge on the pattern).
    pub mirror_edge_share: f64,
}

/// The levels of one pose over the cameras that see the target.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseLevels {
    pub pose_id: String,
    pub station_se3_target: Pose3,
    pub z_m: f64,
    pub tilt_deg: f64,
    pub tilt_azimuth_deg: f64,
    pub cameras_seeing: usize,
    /// Medians over the seeing cameras of white, black, the Michelson contrast with the median
    /// veil, and the median veil ratio; the largest veil p95, peak and mirror-edge share.
    pub white_well: f64,
    pub black_well: f64,
    pub michelson: f64,
    pub veil_ratio_median: f64,
    pub veil_ratio_p95: f64,
    pub peak_well: f64,
    pub mirror_edge_share: f64,
    pub cameras: Vec<CameraLevels>,
}

/// One rig's levels over its working range.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigLevels {
    pub rig: String,
    pub working_range: WorkingRange,
    pub exposure_ms: f64,
    pub poses: Vec<PoseLevels>,
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    }
}

/// The working range of `rig`: the sensor of the same id in `sensors`, else the first of the
/// same kind.
fn range_of<'a>(rig: &DesignRig, sensors: &'a StudySensors) -> Option<&'a WorkingRange> {
    sensors
        .get(&rig.id)
        .or_else(|| sensors.sensors.iter().find(|s| s.kind == rig.kind))
        .map(|s| &s.working_range)
}

/// A centred pose at height `z_m`, tilted `tilt_deg` toward azimuth 0 (the study's convention).
fn pose_at(rig: &str, z_m: f64, tilt_deg: f64) -> (String, Pose3) {
    let stratum = PoseStratum {
        z_level_m: z_m,
        tilt_deg,
        tilt_azimuth_deg: 0.0,
        lateral_offset_fraction: 0.0,
        lateral_offset_direction_deg: 0.0,
        yaw_deg: 0.0,
    };
    let iso = Isometry3::from_parts(
        Translation3::from(Vector3::new(0.0, 0.0, z_m)),
        stratum.rotation(),
    );
    (
        format!("{rig}_z{:03.0}_t{tilt_deg:.0}", z_m * 1e3),
        Pose3::from_isometry(&iso),
    )
}

fn camera_levels(
    doc: &StationDocument,
    rig: &DesignRig,
    pose: &Pose3,
    exposure_ms: f64,
    feature_radius: f64,
    opts: &LightMapOptions,
) -> Vec<CameraLevels> {
    rig.rig
        .cameras
        .iter()
        .filter_map(|camera| {
            let map = station_view_map(&doc.station, &doc.panel, pose, &rig.rig, camera, opts);
            let lv = map.levels(feature_radius);
            if lv.n_nodes == 0 {
                return None;
            }
            let well = exposure_ms / camera.full_well_e.value.max(1.0);
            Some(CameraLevels {
                camera: camera.id.clone(),
                seen_share: lv.n_nodes as f64 / (map.map.nx * map.map.ny) as f64,
                white_well: lv.white_median_e_per_ms * well,
                black_well: lv.black_median_e_per_ms * well,
                peak_well: lv.peak_e_per_ms * well,
                veil_ratio_median: lv.veil_ratio_median,
                veil_ratio_p95: lv.veil_ratio_p95,
                mirror_edge_share: lv.mirror_edge_share,
            })
        })
        .collect()
}

fn aggregate(
    pose_id: String,
    pose: Pose3,
    z_m: f64,
    tilt: f64,
    cams: Vec<CameraLevels>,
) -> PoseLevels {
    let col = |f: &dyn Fn(&CameraLevels) -> f64| cams.iter().map(f).collect::<Vec<f64>>();
    let max = |f: &dyn Fn(&CameraLevels) -> f64| cams.iter().map(f).fold(0.0, f64::max);
    let michelson = col(&|c| {
        let veil = c.veil_ratio_median * c.white_well;
        let sum = c.white_well + c.black_well + 2.0 * veil;
        if sum > 0.0 {
            (c.white_well - c.black_well) / sum
        } else {
            0.0
        }
    });
    PoseLevels {
        pose_id,
        station_se3_target: pose,
        z_m,
        tilt_deg: tilt,
        tilt_azimuth_deg: 0.0,
        cameras_seeing: cams.len(),
        white_well: median(col(&|c| c.white_well)),
        black_well: median(col(&|c| c.black_well)),
        michelson: median(michelson),
        veil_ratio_median: median(col(&|c| c.veil_ratio_median)),
        veil_ratio_p95: max(&|c| c.veil_ratio_p95),
        peak_well: max(&|c| c.peak_well),
        mirror_edge_share: max(&|c| c.mirror_edge_share),
        cameras: cams,
    }
}

/// The levels of `doc`'s light for every rig that has a target-frame exposure and a working
/// range in `sensors`: centred poses at the range's heights, level, at half the largest tilt and
/// at the largest.
pub fn document_levels(doc: &StationDocument, sensors: &StudySensors) -> Vec<RigLevels> {
    let opts = LightMapOptions {
        node_step_m: LEVELS_NODE_STEP_M,
        ..LightMapOptions::default()
    };
    doc.rigs
        .iter()
        .filter_map(|rig| {
            let exposure_ms = doc
                .exposures
                .iter()
                .find(|e| e.rig == rig.id && e.frame == "target")?
                .exposure_ms;
            let range = range_of(rig, sensors)?.clone();
            let feature = rig
                .patterns
                .first()
                .map_or(0.0024, |p| feature_radius_m(&p.pattern));
            let grid: Vec<(f64, f64)> = range
                .heights_m()
                .into_iter()
                .flat_map(|z| range.tilts_deg().map(|t| (z, t)))
                .collect();
            let poses = grid
                .into_par_iter()
                .map(|(z, t)| {
                    let (id, pose) = pose_at(&rig.id, z, t);
                    let cams = camera_levels(doc, rig, &pose, exposure_ms, feature, &opts);
                    aggregate(id, pose, z, t, cams)
                })
                .collect();
            Some(RigLevels {
                rig: rig.id.clone(),
                working_range: range,
                exposure_ms,
                poses,
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::rigs::{RigKind, nominal_rig};
    use crate::station_design::{DisplayPanel, FrameExposure, StationDesign, station_document};

    #[test]
    fn a_soft_table_lights_every_pose_of_the_six_camera_range() {
        let mut station = StationDesign::diffuser_table_tapered(0.09, 0.35, 0.0, [0.1, 0.1]);
        station.drive = 10.0;
        let doc = station_document(
            &station,
            &DisplayPanel::inkpad_lite_nominal(),
            &[nominal_rig(RigKind::SixCamera)],
            &[],
            vec![FrameExposure {
                rig: "rig6".into(),
                frame: "target".into(),
                exposure_ms: 20.0,
                gain: 1.0,
            }],
            Vec::new(),
        );
        let levels = document_levels(&doc, &StudySensors::three_sensors());
        assert_eq!(levels.len(), 1);
        let rig = &levels[0];
        assert_eq!(rig.poses.len(), 5 * 3);
        for p in &rig.poses {
            assert!(p.cameras_seeing > 0, "{}", p.pose_id);
            assert!(p.white_well > p.black_well && p.black_well > 0.0);
            assert!((0.0..=1.0).contains(&p.michelson));
        }
        let level: Vec<&PoseLevels> = rig.poses.iter().filter(|p| p.tilt_deg == 0.0).collect();
        assert_eq!(level.len(), 5);
        assert!(level[0].pose_id.starts_with("rig6_z075_t0"));
    }
}
