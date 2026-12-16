//! Markdown tables of the `station-design` command.

use std::fmt::Write as _;

use anyhow::Result;
use calib_light_core::station_design::{
    DisplayPanel, LaserFrameSpec, LightMapOptions, RigKind, StationFamily, WorkingRange,
    laser_frame_levels, mirror_hit_radii_m, range_poses, station_irradiance,
};
use calib_light_eval::station_design_eval::{ViewClass, ViewOutcome};
use calib_light_eval::station_design_summary::{DEGRADED_WEIGHT, OutcomeSummary, summarize};
use nalgebra::{Point3, Vector3};

use crate::station_design::{StationResult, Study};
use crate::station_design_sectors::SectorStudy;

fn family_label(family: StationFamily) -> &'static str {
    match family {
        StationFamily::DiffuserTable => "diffuser table",
        StationFamily::DiffuserCanopy => "table + wall",
        StationFamily::IndirectReflector => "reflector",
        StationFamily::DirectRing => "direct ring",
    }
}

fn kind_label(kind: RigKind) -> &'static str {
    match kind {
        RigKind::SixCamera => "six-camera laser ring",
        RigKind::ThreeCamera => "three-camera rig",
        RigKind::LongSixCamera => "long-range six-camera ring (nominal)",
    }
}

fn pct(x: f64) -> String {
    format!("{:.1}", 100.0 * x)
}

fn loss_cell(loss: Option<f64>) -> String {
    loss.map_or("–".into(), |l| format!("{l:.1}"))
}

/// `loss (severe / degraded)` of a summary, in percent.
fn score_cell(s: &OutcomeSummary) -> String {
    if s.n_informative == 0 {
        return "–".into();
    }
    format!(
        "{:.1} ({} / {})",
        100.0 * (s.severe_share + DEGRADED_WEIGHT * s.degraded_share),
        pct(s.severe_share),
        pct(s.degraded_share)
    )
}

/// Results on panel `label`, best joint loss first.
fn ranked<'a>(results: &'a [StationResult], label: &str) -> Vec<&'a StationResult> {
    let mut out: Vec<&StationResult> = results.iter().filter(|r| r.panel_label == label).collect();
    out.sort_by(|a, b| {
        a.joint_loss()
            .total_cmp(&b.joint_loss())
            .then_with(|| a.station.id.cmp(&b.station.id))
    });
    out
}

/// The sensors, their ranges and how many of their views the detector can use under clean light.
fn sensors_md(study: &Study, result: &StationResult) -> String {
    let mut md = String::from(
        "| sensor | kind | working range mm | focus mm | heights mm | tilts ° | views | informative views |\n|---|---|---|---|---|---|---|---|\n",
    );
    for (sensor, rig) in study.sensors.sensors.iter().zip(&study.rigs) {
        let range = &sensor.working_range;
        let views: Vec<&ViewOutcome> = result
            .evaluation
            .views
            .iter()
            .filter(|v| v.rig_id == rig.id)
            .collect();
        let informative = views
            .iter()
            .filter(|v| v.class != ViewClass::Uninformative)
            .count();
        let heights: Vec<String> = range
            .heights_m()
            .iter()
            .map(|z| format!("{:.0}", 1e3 * z))
            .collect();
        let tilts: Vec<String> = range
            .tilts_deg()
            .iter()
            .map(|t| format!("{t:.0}"))
            .collect();
        let _ = writeln!(
            md,
            "| {} | {} | {:.0} … {:.0} | {:.0} | {} | {} | {} | {} |",
            sensor.id,
            kind_label(sensor.kind),
            1e3 * range.z_min_m,
            1e3 * range.z_max_m,
            1e3 * range.focus_m,
            heights.join(", "),
            tilts.join(", "),
            views.len(),
            informative,
        );
    }
    md
}

fn percentile(sorted: &[f64], q: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((q * (sorted.len() - 1) as f64).round() as usize).min(sorted.len() - 1)]
}

/// Radii (mm) at which the cover mirrors each sensor's views onto the table plane: level targets
/// and targets tilted 20°, over each sensor's range (an 11 × 11 grid on the active area).
fn footprint_md(study: &Study, panel: &DisplayPanel) -> Result<String> {
    let mut md = String::from(
        "| sensor | level: smallest | level: median | level: largest | 20°: median | 20°: 95 % | 20°: largest |\n|---|---|---|---|---|---|---|\n",
    );
    let mut overall: f64 = 0.0;
    for (sensor, rig) in study.sensors.sensors.iter().zip(&study.rigs) {
        let range = WorkingRange {
            max_tilt_deg: 20.0,
            ..sensor.working_range.clone()
        };
        let poses = range_poses(&sensor.id, &range, panel.active_m)?;
        let mut level = Vec::new();
        let mut tilted = Vec::new();
        for pose in &poses {
            let radii = mirror_hit_radii_m(rig, pose, panel.active_m, 11)?;
            if pose.tilt_deg == 0.0 {
                level.extend(radii);
            } else if (pose.tilt_deg - 20.0).abs() < 1e-9 {
                tilted.extend(radii);
            }
        }
        level.sort_by(f64::total_cmp);
        tilted.sort_by(f64::total_cmp);
        overall = overall.max(tilted.last().copied().unwrap_or(0.0));
        let _ = writeln!(
            md,
            "| {} | {:.0} | {:.0} | {:.0} | {:.0} | {:.0} | {:.0} |",
            sensor.id,
            1e3 * percentile(&level, 0.0),
            1e3 * percentile(&level, 0.5),
            1e3 * percentile(&level, 1.0),
            1e3 * percentile(&tilted, 0.5),
            1e3 * percentile(&tilted, 0.95),
            1e3 * percentile(&tilted, 1.0),
        );
    }
    let _ = writeln!(
        md,
        "\nLargest radius over every sensor at 20°: {:.0} mm.",
        1e3 * overall
    );
    Ok(md)
}

/// The joint ranking: every sensor's loss and the worst.
fn ranking_md(study: &Study, results: &[StationResult], label: &str, t: f64) -> String {
    let ids = study.sensor_ids();
    let mut md = String::from("| rank | station | family |");
    for id in &ids {
        let _ = write!(md, " {id}: loss (severe / degraded) % |");
    }
    md.push_str(" joint loss % (worst sensor) | gates | electrical W |\n|---|---|---|");
    md.push_str(&"---|".repeat(ids.len() + 3));
    md.push('\n');
    let reference = study.reference_sensor();
    for (rank, r) in ranked(results, label).into_iter().enumerate() {
        let _ = write!(
            md,
            "| {} | `{}` | {} |",
            rank + 1,
            r.station.id,
            family_label(r.station.family)
        );
        for s in &r.scores {
            let _ = write!(md, " {} |", score_cell(&s.summary));
        }
        let _ = writeln!(
            md,
            " {} | {} | {:.0} |",
            r.joint
                .as_ref()
                .map_or("–".into(), |(l, s)| format!("{l:.1} ({s})")),
            if r.gates.pass() { "pass" } else { "FAIL" },
            r.driven(reference, t).electrical_power_w(),
        );
    }
    md
}

/// Kept features, wrong identities and uniformity per sensor.
fn detail_md(study: &Study, results: &[StationResult], label: &str) -> String {
    let ids = study.sensor_ids();
    let mut md = String::from("| station |");
    for id in &ids {
        let _ = write!(
            md,
            " {id}: kept % mean (min) | {id}: wrong ids | {id}: dimmest white % of well |"
        );
    }
    md.push_str("\n|---|");
    md.push_str(&"---|".repeat(3 * ids.len()));
    md.push('\n');
    for r in ranked(results, label) {
        let _ = write!(md, "| `{}` |", r.station.id);
        for s in &r.scores {
            let s = &s.summary;
            if s.n_informative == 0 {
                md.push_str(" – | – | – |");
            } else {
                let _ = write!(
                    md,
                    " {} ({}) | {} | {} |",
                    pct(s.retained_mean),
                    pct(s.retained_min),
                    s.gross,
                    pct(s.white_well_min)
                );
            }
        }
        md.push('\n');
    }
    md
}

/// Gates, every sensor's exposure and the power.
fn gates_md(study: &Study, results: &[StationResult], label: &str, t: f64) -> String {
    let reference = study.reference_sensor();
    let mut md = String::from("| station | clearance mm | emitter to field of view ° | gates |");
    for rig in &study.rigs {
        let _ = write!(md, " {} target frame ms |", rig.id);
    }
    md.push_str(" LED optical W | electrical W | W/cm² |\n|---|---|---|---|");
    md.push_str(&"---|".repeat(study.rigs.len() + 3));
    md.push('\n');
    for r in ranked(results, label) {
        let station = r.driven(reference, t);
        let drive = station.drive;
        let area_cm2 = 1e4 * station.emitting_area_m2();
        let _ = write!(
            md,
            "| `{}` | {:.0} | {} | {} |",
            r.station.id,
            1e3 * r.gates.clearance_m,
            r.gates
                .direct_margin_deg
                .map_or("none faces a pupil".into(), |m| format!("{m:.0}")),
            if r.gates.pass() { "pass" } else { "FAIL" },
        );
        for rig in &study.rigs {
            let e = if drive > 0.0 {
                r.unit_exposure_ms(&rig.id) / drive
            } else {
                0.0
            };
            let _ = write!(md, " {e:.1} |");
        }
        let _ = writeln!(
            md,
            " {:.1} | {:.0} | {} |",
            station.led_optical_power_w(),
            station.electrical_power_w(),
            if area_cm2 > 0.0 {
                format!("{:.3}", station.electrical_power_w() / area_cm2)
            } else {
                "–".into()
            },
        );
    }
    md
}

/// Outcome of sensor `rig` per stratum (`key` picks the stratum of a view, in `levels`):
/// `severe % / kept %`.
fn strata_md(
    results: &[StationResult],
    label: &str,
    rig: &str,
    heading: &str,
    levels: &[f64],
    key: impl Fn(&ViewOutcome) -> f64,
) -> String {
    let mut md = String::from("| station |");
    for l in levels {
        let _ = write!(md, " {heading} {l:.0} |");
    }
    md.push_str("\n|---|");
    md.push_str(&"---|".repeat(levels.len()));
    md.push('\n');
    for r in ranked(results, label) {
        let _ = write!(md, "| `{}` |", r.station.id);
        for &l in levels {
            let s = summarize(&r.evaluation, |v| {
                v.rig_id == rig && (key(v) - l).abs() < 0.5
            });
            if s.n_informative == 0 {
                md.push_str(" – |");
            } else {
                let _ = write!(md, " {} / {} |", pct(s.severe_share), pct(s.retained_mean));
            }
        }
        md.push('\n');
    }
    md
}

/// Distinct values (rounded) of `key` over the views of sensor `rig`.
fn levels_of(result: &StationResult, rig: &str, key: impl Fn(&ViewOutcome) -> f64) -> Vec<f64> {
    let mut out: Vec<f64> = result
        .evaluation
        .views
        .iter()
        .filter(|v| v.rig_id == rig)
        .map(|v| key(v).round())
        .collect();
    out.sort_by(f64::total_cmp);
    out.dedup();
    out
}

/// Share of each sensor's views per height in which the detector works under clean light: what
/// no station can change.
fn informative_md(study: &Study, result: &StationResult) -> String {
    let mut md = String::new();
    for rig in &study.rigs {
        let heights = levels_of(result, &rig.id, |v| 1e3 * v.z_m);
        let _ = write!(md, "| {}, pattern |", rig.id);
        for h in &heights {
            let _ = write!(md, " z {h:.0} |");
        }
        md.push_str("\n|---|");
        md.push_str(&"---|".repeat(heights.len()));
        md.push('\n');
        for pattern in &rig.patterns {
            let _ = write!(md, "| {} |", pattern.id);
            for &h in &heights {
                let views: Vec<&ViewOutcome> = result
                    .evaluation
                    .views
                    .iter()
                    .filter(|v| {
                        v.rig_id == rig.id
                            && v.pattern_id == pattern.id
                            && (1e3 * v.z_m - h).abs() < 0.5
                    })
                    .collect();
                let ok = views
                    .iter()
                    .filter(|v| v.class != ViewClass::Uninformative)
                    .count();
                let _ = write!(md, " {} of {} |", ok, views.len());
            }
            md.push('\n');
        }
        md.push('\n');
    }
    md
}

/// The sector-pattern study.
fn sectors_md(sectors: &SectorStudy) -> String {
    let mut md = format!(
        "Patterns of {} sectors cut from `{}` (the best all-on flat table); the best all-on \
         station is `{}` with a joint loss of {:.1} %.\n\n| sensor | pattern | sectors on | edges \
         | loss (severe / degraded) % |\n|---|---|---|---|---|\n",
        sectors.n_sectors, sectors.base_id, sectors.best_static_id, sectors.best_static_joint_pct
    );
    for p in &sectors.patterns {
        let _ = writeln!(
            md,
            "| {} | `{}` (off where masked in ≥ {:.0} % of the weight) | {} | {} | {} |",
            p.sensor,
            p.station_id,
            100.0 * p.threshold,
            p.n_on,
            if p.edge_taper_deg > 0.0 {
                format!("soft ({:.2}°)", p.edge_taper_deg)
            } else {
                "hard".into()
            },
            score_cell(&p.summary),
        );
    }
    md.push_str(
        "\n| sensor | all-on table loss % | best pattern loss % | choice |\n|---|---|---|---|\n",
    );
    for c in &sectors.choices {
        let pattern = c.best_pattern.as_ref().and_then(|p| p.loss_pct);
        let _ = writeln!(
            md,
            "| {} | {} | {} | {} |",
            c.sensor,
            loss_cell(c.static_loss_pct),
            loss_cell(pattern),
            match (c.static_loss_pct, pattern) {
                (Some(a), Some(b)) if b < a => "pattern",
                _ => "all on",
            }
        );
    }
    let _ = writeln!(
        md,
        "\nJoint loss with a fixed pattern per sensor: {}; best all-on station: {:.1}; gain {}.",
        loss_cell(sectors.joint_with_patterns_pct),
        sectors.best_static_joint_pct,
        sectors
            .joint_with_patterns_pct
            .map_or("–".into(), |j| format!(
                "{:.1} points",
                sectors.best_static_joint_pct - j
            )),
    );
    md
}

/// Laser-frame rows of `result` for the six-camera ring's median view, at target frames of 1,
/// `target_exposure_ms` and 20 ms of that ring (once each), and the same as sentences for a
/// station document.
pub fn laser_rows(
    result: &StationResult,
    study: &Study,
    panel: &DisplayPanel,
    laser: &LaserFrameSpec,
    target_exposure_ms: f64,
) -> Result<(String, Vec<String>)> {
    let none = (String::new(), Vec::new());
    let Some(index) = study.rigs.iter().position(|r| r.kind == RigKind::SixCamera) else {
        return Ok(none);
    };
    let rig = &study.rigs[index];
    let mut views: Vec<&ViewOutcome> = result
        .evaluation
        .views
        .iter()
        .filter(|v| v.rig_id == rig.id && v.levels.n_nodes > 0)
        .collect();
    if views.is_empty() {
        return Ok(none);
    }
    views.sort_by(|a, b| {
        a.levels
            .white_median_e_per_ms
            .total_cmp(&b.levels.white_median_e_per_ms)
    });
    let view = views[views.len() / 2];
    let poses = study.sensor_poses(index, panel)?;
    let Some(pose) = poses.iter().find(|p| p.id == view.pose_id) else {
        return Ok(none);
    };
    let iso = pose.station_se3_target.to_isometry();
    let normal = iso.rotation * Vector3::new(0.0, 0.0, -1.0);
    let full_well = rig.rig.cameras[0].full_well_e.value;
    let dn = |electrons: f64| 255.0 * electrons * laser.gain / full_well;
    let mut md = String::new();
    let mut notes = Vec::new();
    let mut exposures = vec![1.0, target_exposure_ms, 20.0];
    exposures.dedup();
    for t in exposures {
        let station = result.driven(&rig.id, t);
        let e = station_irradiance(&station, &Point3::from(iso.translation.vector), &normal);
        let white = view.levels.white_median_e_per_ms * station.drive;
        let black = view.levels.black_median_e_per_ms * station.drive;
        let glare = view.levels.veil_ratio_median * white;
        // White ink's reflectance factor cancels between station and stripe; 0.088 is the
        // nominal panel's. With crossed films the station's light crosses both, the laser's
        // (depolarised by the ink) the analyser only.
        let factor = 0.088;
        let films = station.film_pair().map_or(1.0, |pair| {
            0.5 * (pair.analyzer.0 + pair.analyzer.1)
                / pair.diffuse_transmission(LightMapOptions::default().depolarization)
        });
        let gain = if e > 0.0 {
            films * white * std::f64::consts::PI / (factor * e)
        } else {
            0.0
        };
        let levels = laser_frame_levels(
            laser,
            gain,
            factor,
            factor * black / white.max(1e-12),
            white,
            black,
            glare,
            full_well,
        );
        let _ = writeln!(
            md,
            "| `{}` | {t:.0} | {:.0} | {:.0} | {:.1} | {:.0} | {:.1} | {:.3} |",
            result.station.id,
            station.electrical_power_w(),
            levels.stripe_white_e,
            dn(levels.stripe_white_e),
            levels.background_white_e,
            dn(levels.background_white_e),
            levels.pattern_to_stripe,
        );
        notes.push(format!(
            "Laser frame of {} ({:.0} µs, gain {:.0}) with the station on at the drive of a \
             {t:.0} ms target frame: background on white ink {:.0} e⁻ ({:.1} % of the well after \
             gain), stripe peak on white ink {:.0} e⁻ for an assumed {:.0} mW, {:.0}° fan, \
             {:.1} mm line; white-to-black background step {:.3} of the stripe peak.",
            rig.id,
            1e3 * laser.exposure_ms,
            laser.gain,
            levels.background_white_e,
            100.0 * levels.background_well_fraction,
            levels.stripe_white_e,
            1e3 * laser.power_w,
            laser.fan_angle_deg,
            1e3 * laser.line_width_m,
            levels.pattern_to_stripe,
        ));
    }
    Ok((md, notes))
}

/// The whole summary.
pub fn summary_md(
    study: &Study,
    panel: &DisplayPanel,
    results: &[StationResult],
    sectors: Option<&SectorStudy>,
    laser: &LaserFrameSpec,
    target_exposure_ms: f64,
) -> Result<String> {
    let mut md = String::from("# Station design: summary\n\n");
    if results.is_empty() {
        return Ok(md);
    }
    let first = results[0].panel_label.clone();
    let t = target_exposure_ms;
    let _ = writeln!(
        md,
        "Every sensor is judged only inside its own working range (heights of the target centre \
         above the plane of the entrance pupils). A sensor's loss is its weighted severe share \
         plus {DEGRADED_WEIGHT} of its weighted degraded share, over the views in which the \
         detector works under clean light; a station's joint loss is its worst sensor's. \
         Detector results are on synthetic renders.\n\n## Sensors\n\n{}\n## Where the cover \
         mirrors the table\n\nRadius (mm) at which the mirror rays of each sensor's views meet \
         the pupil plane.\n\n{}",
        sensors_md(study, &results[0]),
        footprint_md(study, panel)?,
    );
    let mut labels: Vec<&str> = results.iter().map(|r| r.panel_label.as_str()).collect();
    labels.dedup();
    for label in &labels {
        let _ = writeln!(
            md,
            "## One station × the sensors, panel `{label}`\n\n{}\n### Kept features, wrong \
             identities, uniformity\n\n{}",
            ranking_md(study, results, label, t),
            detail_md(study, results, label),
        );
    }
    let _ = writeln!(
        md,
        "## Gates, exposure and power ({} target frame at {t:.0} ms)\n\n{}",
        study.reference_sensor(),
        gates_md(study, results, &first, t)
    );
    if let Some(sectors) = sectors {
        let _ = writeln!(md, "## Fixed sector patterns\n\n{}", sectors_md(sectors));
    }
    for rig in &study.rigs {
        let heights = levels_of(&results[0], &rig.id, |v| 1e3 * v.z_m);
        let tilts = levels_of(&results[0], &rig.id, |v| v.tilt_deg);
        let _ = writeln!(
            md,
            "## {} by height, panel `{first}` (severe % / kept %)\n\n{}",
            rig.id,
            strata_md(results, &first, &rig.id, "z", &heights, |v| 1e3 * v.z_m)
        );
        let _ = writeln!(
            md,
            "## {} by tilt, panel `{first}` (severe % / kept %)\n\n{}",
            rig.id,
            strata_md(results, &first, &rig.id, "tilt", &tilts, |v| v.tilt_deg)
        );
    }
    let _ = writeln!(
        md,
        "## Views in which the detector works under clean light\n\n{}",
        informative_md(study, &results[0])
    );
    md.push_str(
        "## Laser frames with the station on\n\n| station | target frame ms | electrical W | stripe peak on white e⁻ | 8-bit DN | background on white e⁻ | 8-bit DN | white-to-black step / stripe |\n|---|---|---|---|---|---|---|---|\n",
    );
    for r in results.iter().filter(|r| r.panel_label == first) {
        md.push_str(&laser_rows(r, study, panel, laser, t)?.0);
    }
    Ok(md)
}
