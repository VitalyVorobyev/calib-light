//! Where the display's cover mirrors the station plane into the cameras: the footprint a table
//! must cover, and a fixed sector pattern that leaves the most-mirrored sectors dark.

use etendue_radiometry::Plane;
use nalgebra::{Point3, Vector3};

use super::panel::DisplayPanel;
use super::poses::DesignPose;
use super::profile::AzimuthSectors;
use super::rigs::DesignRig;
use crate::error::CoreError;
use crate::sector_mask::{
    MaskCamera, MaskTarget, SectorMaskParams, SectorTableLayout, compute_sector_mask,
};
use crate::target_frame::TARGET_FRONT_NORMAL;

/// Radii (m) at which the mirror rays of `rig`'s cameras meet the plane `z = 0`, for an `n × n`
/// grid of points over `panel`'s active area at `pose` that the camera sees. Each ray is mirrored
/// where it meets the cover's outer face (`etendue-radiometry`'s `Plane`, the cover's thickness in
/// front of the ink). A ray that leaves upward or never comes down is skipped.
///
/// # Errors
/// A camera whose field of view cannot be bounded.
pub fn mirror_hit_radii_m(
    rig: &DesignRig,
    pose: &DesignPose,
    panel: &DisplayPanel,
    n: usize,
) -> Result<Vec<f64>, CoreError> {
    let active_m = panel.active_m;
    let iso = pose.station_se3_target.to_isometry();
    let normal = (iso.rotation * Vector3::from(TARGET_FRONT_NORMAL)).normalize();
    let thickness = panel.cover.as_ref().map_or(0.0, |c| c.thickness_m.value);
    // The front faces the target frame's −Z: the cover's face lies at z = −thickness.
    let face = Plane::of_frame(&iso, -thickness);
    let n = n.max(2);
    let mut out = Vec::new();
    for spec in &rig.rig.cameras {
        let camera = MaskCamera::from_camera_spec(spec, &rig.rig.world_se3_rig)?;
        let pupil = Point3::from(camera.pupil_station_m);
        for i in 0..n {
            for j in 0..n {
                let local = Point3::new(
                    active_m[0] * (i as f64 / (n - 1) as f64 - 0.5),
                    active_m[1] * (j as f64 / (n - 1) as f64 - 0.5),
                    0.0,
                );
                let q = iso * local;
                if !camera.fov.contains([q.x, q.y, q.z]) {
                    continue;
                }
                let incoming = (q - pupil).normalize();
                // The front face must face the camera.
                if incoming.dot(&normal) >= 0.0 {
                    continue;
                }
                let reflected = incoming - 2.0 * incoming.dot(&normal) * normal;
                if reflected.z >= -1e-9 {
                    continue;
                }
                let q = face.hit(&pupil, &incoming).unwrap_or(q);
                let t = -q.z / reflected.z;
                let hit = q + reflected * t;
                out.push(hit.x.hypot(hit.y));
            }
        }
    }
    Ok(out)
}

/// A fixed pattern of `n_sectors` sectors on a flat table `r_m` for one sensor: the geometric
/// mask of the volume study (cells within `margin_deg` of a mirror ray switched off,
/// [`compute_sector_mask`]) for every pose, and off in the pattern the `n_off` sectors that the
/// masks switch off in the largest share of the poses' weight (ties: the lower index). At least
/// one sector stays on.
///
/// # Errors
/// An invalid layout or camera.
pub fn fixed_sector_pattern(
    r_m: [f64; 2],
    n_sectors: usize,
    rig: &DesignRig,
    poses: &[DesignPose],
    active_m: [f64; 2],
    margin_deg: f64,
    n_off: usize,
) -> Result<AzimuthSectors, CoreError> {
    let layout = SectorTableLayout {
        inner_radius_m: r_m[0],
        outer_radius_m: r_m[1],
        z_m: 0.0,
        n_sectors,
        n_rings: 1,
        ring_split_radii_m: Vec::new(),
        rotate_rz_deg: 0.0,
    };
    let params = SectorMaskParams {
        margin_deg,
        min_on_fraction: 0.0,
        ..SectorMaskParams::default()
    };
    let cameras: Vec<MaskCamera> = rig
        .rig
        .cameras
        .iter()
        .map(|c| MaskCamera::from_camera_spec(c, &rig.rig.world_se3_rig))
        .collect::<Result<_, _>>()?;
    let mut off_weight = vec![0.0; n_sectors];
    for pose in poses {
        let target = MaskTarget {
            station_se3_target: pose.station_se3_target,
            width_m: active_m[0],
            height_m: active_m[1],
            grid: [5, 5],
        };
        let mask = compute_sector_mask(&target, &cameras, &layout, &params)?;
        for (k, on) in mask.on.iter().enumerate() {
            if !on {
                off_weight[k] += pose.weight;
            }
        }
    }
    let mut order: Vec<usize> = (0..n_sectors).collect();
    order.sort_by(|a, b| off_weight[*b].total_cmp(&off_weight[*a]).then(a.cmp(b)));
    let mut on = vec![true; n_sectors];
    for &k in order.iter().take(n_off.min(n_sectors.saturating_sub(1))) {
        on[k] = false;
    }
    Ok(AzimuthSectors {
        on,
        phase_deg: layout.rotate_rz_deg,
        edge_taper_deg: 0.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::{RigKind, WorkingRange, nominal_rig, range_poses};

    #[test]
    fn a_level_target_mirrors_each_camera_across_the_axis() {
        let rig = nominal_rig(RigKind::SixCamera);
        let active = [0.139425, 0.2028];
        let poses = range_poses("rig6", &WorkingRange::new(0.15, 0.15, 0.14, 1), active).unwrap();
        let level = poses
            .iter()
            .find(|p| p.tilt_deg == 0.0 && p.lateral_m == 0.0)
            .unwrap();
        let panel = crate::station_design::DisplayPanel::inkpad_lite_nominal();
        let radii = mirror_hit_radii_m(&rig, level, &panel, 11).unwrap();
        assert!(!radii.is_empty());
        // The mirror image of the point under the axis is the pupil's reflection: the ray from a
        // pupil at 66 mm to the axis comes down 66 mm beyond it.
        let min = radii.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(min < 0.066 + 0.03, "{min}");
        // A tilt sends the mirror rays further out.
        let tilted = poses
            .iter()
            .find(|p| p.tilt_deg == 24.0 && p.lateral_m == 0.0)
            .unwrap();
        let max = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
        let tilted_radii = mirror_hit_radii_m(&rig, tilted, &panel, 11).unwrap();
        assert!(max(&tilted_radii) > max(&radii));
    }

    #[test]
    fn a_fixed_pattern_switches_off_the_most_mirrored_sectors() {
        let rig = nominal_rig(RigKind::SixCamera);
        let active = [0.139425, 0.2028];
        let poses = range_poses("rig6", &WorkingRange::new(0.1, 0.15, 0.14, 2), active).unwrap();
        let n_on = |s: &AzimuthSectors| s.on.iter().filter(|o| **o).count();
        let pattern = |n_off| {
            fixed_sector_pattern([0.09, 0.35], 16, &rig, &poses, active, 15.0, n_off).unwrap()
        };
        let (two, four) = (pattern(2), pattern(4));
        assert_eq!(two.on.len(), 16);
        assert_eq!((n_on(&two), n_on(&four)), (14, 12));
        // The sectors off with two are off with four.
        assert!(two.on.iter().zip(&four.on).all(|(a, b)| *a || !*b));
        assert_eq!(n_on(&pattern(99)), 1);
    }
}
