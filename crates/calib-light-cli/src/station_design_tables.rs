//! Markdown tables of the `station-design` command.

use std::fmt::Write as _;

use calib_light_core::station_design::{
    DesignRig, LaserFrameSpec, LightMapOptions, PoseGroup, StationFamily, laser_frame_levels,
    real_envelope_rig6, station_irradiance,
};
use calib_light_eval::station_design_eval::{ViewClass, ViewOutcome};
use calib_light_eval::station_design_summary::{OutcomeSummary, summarize};
use nalgebra::{Point3, Vector3};

use crate::station_design::StationResult;

fn family_label(family: StationFamily) -> &'static str {
    match family {
        StationFamily::DiffuserTable => "diffuser table",
        StationFamily::DiffuserCanopy => "table + wall",
        StationFamily::IndirectReflector => "indirect cone",
        StationFamily::DirectRing => "direct ring",
    }
}

fn pct(x: f64) -> String {
    format!("{:.1}", 100.0 * x)
}

/// `severe / degraded | kept mean (min)` of a summary; `–` without informative views.
fn outcome_cells(s: &OutcomeSummary) -> String {
    if s.n_informative == 0 {
        return "– | –".into();
    }
    format!(
        "{} / {} | {} ({})",
        pct(s.severe_share),
        pct(s.degraded_share),
        pct(s.retained_mean),
        pct(s.retained_min)
    )
}

fn in_group(rig: &str, group: PoseGroup) -> impl Fn(&ViewOutcome) -> bool + '_ {
    move |v| v.rig_id == rig && v.group == group
}

/// Gates, exposure and power of every station on the first panel it was evaluated on.
fn gates_md(results: &[StationResult], target_exposure_ms: f64) -> String {
    let mut md = String::from(
        "| station | family | clearance mm | emitter to field of view ° | gates | rig3 exposure ms | LED optical W | electrical W | W/cm² |\n|---|---|---|---|---|---|---|---|---|\n",
    );
    let first = &results[0].panel_label;
    for r in results.iter().filter(|r| r.panel_label == *first) {
        let station = r.driven(target_exposure_ms);
        let drive = station.drive;
        let area_cm2 = 1e4 * station.emitting_area_m2();
        let _ = writeln!(
            md,
            "| `{}` | {} | {:.0} | {} | {} | {:.1} | {:.1} | {:.0} | {} |",
            r.station.id,
            family_label(r.station.family),
            1e3 * r.gates.clearance_m,
            r.gates
                .direct_margin_deg
                .map_or("none faces a pupil".into(), |m| format!("{m:.0}")),
            if r.gates.pass() { "pass" } else { "FAIL" },
            if drive > 0.0 {
                r.unit_exposure_ms("rig3") / drive
            } else {
                0.0
            },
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

/// Detector outcome of every station on panel `label`.
fn outcomes_md(results: &[StationResult], label: &str) -> String {
    let mut md = String::from(
        "| station | rig6 procedure: severe / degraded % | kept % mean (min) | rig3 procedure: severe / degraded % | kept % mean (min) | rig6 volume: severe / degraded % | kept % mean (min) | rig3 volume: severe / degraded % | kept % mean (min) | wrong ids | pattern on a mirror edge % | glare / white | dimmest white, % of well |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    for r in results.iter().filter(|r| r.panel_label == label) {
        let e = &r.evaluation;
        let all = summarize(e, |_| true);
        let _ = writeln!(
            md,
            "| `{}` | {} | {} | {} | {} | {} | {:.1} | {:.2} | {} |",
            r.station.id,
            outcome_cells(&summarize(e, in_group("rig6", PoseGroup::RealRig6))),
            outcome_cells(&summarize(e, in_group("rig3", PoseGroup::RealRig3))),
            outcome_cells(&summarize(e, in_group("rig6", PoseGroup::Volume))),
            outcome_cells(&summarize(e, in_group("rig3", PoseGroup::Volume))),
            all.gross,
            100.0 * all.mirror_edge_share,
            all.veil_ratio,
            pct(all.white_well_min),
        );
    }
    md
}

/// Volume outcome of rig `rig` per stratum (`key` picks the stratum of a view, in `levels`).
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
    for r in results.iter().filter(|r| r.panel_label == label) {
        let _ = write!(md, "| `{}` |", r.station.id);
        for &l in levels {
            let s = summarize(&r.evaluation, |v| {
                v.rig_id == rig && v.group == PoseGroup::Volume && (key(v) - l).abs() < 0.5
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

/// Share of the volume views per height where the detector works under clean light, per rig:
/// what no station can change.
fn informative_md(result: &StationResult, rigs: &[DesignRig]) -> String {
    let levels = [50.0, 100.0, 150.0, 200.0, 250.0, 300.0];
    let mut md = String::from("| rig, pattern |");
    for l in levels {
        let _ = write!(md, " z {l:.0} |");
    }
    md.push_str("\n|---|---|---|---|---|---|---|\n");
    for rig in rigs {
        for pattern in &rig.patterns {
            let _ = write!(md, "| {}, {} |", rig.id, pattern.id);
            for l in levels {
                let views: Vec<&ViewOutcome> = result
                    .evaluation
                    .views
                    .iter()
                    .filter(|v| {
                        v.rig_id == rig.id
                            && v.pattern_id == pattern.id
                            && v.group == PoseGroup::Volume
                            && (1e3 * z_level(v) - l).abs() < 0.5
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
    }
    md
}

/// Nominal height level (m) of a volume view, from its pose id (`z050_…`).
fn z_level(v: &ViewOutcome) -> f64 {
    v.pose_id
        .strip_prefix('z')
        .and_then(|s| s.get(..3))
        .and_then(|s| s.parse::<f64>().ok())
        .map_or(v.z_m, |mm| mm * 1e-3)
}

/// Laser-frame rows of `result` at target exposures of 1, `target_exposure_ms` and 20 ms (once
/// each), and
/// the same as sentences for a station document.
pub fn laser_rows(
    result: &StationResult,
    rigs: &[DesignRig],
    laser: &LaserFrameSpec,
    target_exposure_ms: f64,
) -> (String, Vec<String>) {
    let mut views: Vec<&ViewOutcome> = result
        .evaluation
        .views
        .iter()
        .filter(|v| v.rig_id == "rig6" && v.group == PoseGroup::RealRig6 && v.levels.n_nodes > 0)
        .collect();
    let Some(rig) = rigs.iter().find(|r| r.id == "rig6") else {
        return (String::new(), Vec::new());
    };
    if views.is_empty() {
        return (String::new(), Vec::new());
    }
    views.sort_by(|a, b| {
        a.levels
            .white_median_e_per_ms
            .total_cmp(&b.levels.white_median_e_per_ms)
    });
    let view = views[views.len() / 2];
    let pose = real_envelope_rig6()
        .into_iter()
        .find(|p| p.id == view.pose_id)
        .expect("a pose of the envelope");
    let iso = pose.station_se3_target.to_isometry();
    let normal = iso.rotation * Vector3::new(0.0, 0.0, -1.0);
    let full_well = rig.rig.cameras[0].full_well_e.value;
    let dn = |electrons: f64| 255.0 * electrons * laser.gain / full_well;
    let mut md = String::new();
    let mut notes = Vec::new();
    let mut exposures = vec![1.0, target_exposure_ms, 20.0];
    exposures.dedup();
    for t in exposures {
        let station = result.driven(t);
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
            "Laser frame ({:.0} µs, gain {:.0}) with the station on at the drive of a {t:.0} ms \
             target frame: background on white ink {:.0} e⁻ ({:.1} % of the well after gain), \
             stripe peak on white ink {:.0} e⁻ for an assumed {:.0} mW, {:.0}° fan, {:.1} mm \
             line; white-to-black background step {:.3} of the stripe peak.",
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
    (md, notes)
}

/// The whole summary.
pub fn summary_md(
    results: &[StationResult],
    rigs: &[DesignRig],
    laser: &LaserFrameSpec,
    target_exposure_ms: f64,
) -> String {
    let mut md = String::from("# Station design: summary\n\n");
    if results.is_empty() {
        return md;
    }
    let _ = writeln!(
        md,
        "Shares are of the views in which the detector works under clean light, weighted by the \
         pose weights. Detector results are on synthetic renders.\n\n## Gates and power (six-camera \
         target frame at {target_exposure_ms:.0} ms)\n\n{}",
        gates_md(results, target_exposure_ms)
    );
    let mut labels: Vec<&str> = results.iter().map(|r| r.panel_label.as_str()).collect();
    labels.dedup();
    for label in &labels {
        let _ = writeln!(
            md,
            "## Detector outcome, panel `{label}`\n\n{}",
            outcomes_md(results, label)
        );
    }
    let first = labels[0];
    let heights = [50.0, 100.0, 150.0, 200.0, 250.0, 300.0];
    for rig in ["rig6", "rig3"] {
        let _ = writeln!(
            md,
            "## Volume by height, {rig}, panel `{first}` (severe % / kept %)\n\n{}",
            strata_md(results, first, rig, "z", &heights, |v| 1e3 * z_level(v))
        );
        let _ = writeln!(
            md,
            "## Volume by tilt, {rig}, panel `{first}` (severe % / kept %)\n\n{}",
            strata_md(results, first, rig, "tilt", &[0.0, 12.0, 24.0], |v| v
                .tilt_deg)
        );
    }
    let _ = writeln!(
        md,
        "## Views in which the detector works under clean light (volume)\n\n{}",
        informative_md(&results[0], rigs)
    );
    md.push_str(
        "## Laser frames with the station on\n\n| station | target frame ms | electrical W | stripe peak on white e⁻ | 8-bit DN | background on white e⁻ | 8-bit DN | white-to-black step / stripe |\n|---|---|---|---|---|---|---|---|\n",
    );
    for r in results.iter().filter(|r| r.panel_label == first) {
        md.push_str(&laser_rows(r, rigs, laser, target_exposure_ms).0);
    }
    md
}
