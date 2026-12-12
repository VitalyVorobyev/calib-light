//! Severity tables of the `volume-study` command: ranking, simplest-equivalent note, per-height
//! and per-stratum tables, per-camera CSV, proxy-versus-detector tables and the sample-grid
//! convergence check.

use std::fmt::Write as _;

use anyhow::Result;
use calib_light_core::{
    CandidateRanking, ExposureMode, PoseSamplerSpec, ProxyLimits, SIMPLEST_DEGRADED_TOL,
    SIMPLEST_SEVERE_TOL, Severity, SeverityThresholds, StationStudyReport, StationStudySpec,
    ZBreakdown, run_station_study, sample_grid_for, simplest_equivalent,
};
use calib_light_eval::{ClassFit, DetectorObservation, StudyDetectorReport};

/// Percentage with one decimal.
fn pct(v: f64) -> String {
    format!("{:.1}", 100.0 * v)
}

/// Worst severe margin for display: only meaningful below 1 (a severe case exists).
fn fmt_severe_margin(v: f64) -> String {
    if v < 1.0 {
        format!("{v:.2}")
    } else {
        "—".into()
    }
}

/// Ranking table (markdown).
pub fn ranking_md(rows: &[CandidateRanking]) -> String {
    let mut md = String::from(
        "\n| # | candidate | policy | severe % | worst severe margin | degraded % | quality | \
         handoff feasible (ref.) | limiting target / sensor | r_out mm | ch | extras | P_med W |\n\
         |---|---|---|---|---|---|---|---|---|---|---|---|---|\n",
    );
    for r in rows {
        let _ = writeln!(
            md,
            "| {} | {} | {}{} | {} | {} | {} | {:.2} | {:.3} | {} / {} | {:.0} | {} | {} | {:.1} |",
            r.rank,
            r.candidate_id,
            r.policy,
            if r.requires_per_camera_shots {
                " (UB, per-camera shots)"
            } else {
                ""
            },
            pct(r.severe_share),
            fmt_severe_margin(r.worst_severe_margin),
            pct(r.degraded_share),
            r.quality,
            r.min_feasible_share,
            r.limiting_target_id,
            r.limiting_rig_id,
            r.outer_radius_m * 1000.0,
            r.n_channels,
            if r.extras.is_empty() {
                "—".to_string()
            } else {
                r.extras.join(", ")
            },
            r.max_median_electrical_w,
        );
    }
    md
}

/// Plain statement of the simplest single-shot design that is as good as the top one.
pub fn simplest_md(ranking: &[CandidateRanking]) -> String {
    let Some(top) = ranking.iter().find(|r| !r.requires_per_camera_shots) else {
        return String::new();
    };
    let Some(simplest) = simplest_equivalent(ranking, SIMPLEST_SEVERE_TOL, SIMPLEST_DEGRADED_TOL)
    else {
        return String::new();
    };
    let describe = |r: &CandidateRanking| {
        format!(
            "`{}` / `{}` ({} ch, r_out {:.0} mm{}; severe {} %, degraded {} %)",
            r.candidate_id,
            r.policy,
            r.n_channels,
            r.outer_radius_m * 1000.0,
            if r.extras.is_empty() {
                String::new()
            } else {
                format!(", {}", r.extras.join(" + "))
            },
            pct(r.severe_share),
            pct(r.degraded_share)
        )
    };
    if simplest.rank == top.rank {
        format!(
            "\nThe top single-shot design {} is also the simplest one within {} pp severe / {} pp \
             degraded of it.\n",
            describe(top),
            pct(SIMPLEST_SEVERE_TOL),
            pct(SIMPLEST_DEGRADED_TOL)
        )
    } else {
        format!(
            "\n**A simpler design is as good:** {} is within {} pp severe / {} pp degraded of the \
             top single-shot design {}; the extra complexity of the top design does not remove \
             severe cases.\n",
            describe(simplest),
            pct(SIMPLEST_SEVERE_TOL),
            pct(SIMPLEST_DEGRADED_TOL),
            describe(top)
        )
    }
}

/// Where the severe cases sit: severe share (worst over targets and sensors) per `(z, tilt)`
/// stratum for the first `top` ranking rows.
pub fn severity_location_md(report: &StationStudyReport, top: usize) -> String {
    let mut strata: Vec<(f64, f64)> = report
        .jobs
        .iter()
        .flat_map(|j| j.policies.iter())
        .flat_map(|p| p.aggregate.severity.by_stratum.iter())
        .map(|s| (s.z_level_m, s.tilt_deg))
        .collect();
    strata.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    strata.dedup();
    let mut md = String::from(
        "\n## Where the severe cases sit\n\nSevere share (%) of the `(pose, camera)` pairs per \
         height and tilt stratum, worst over targets and sensors (`·` = none).\n\n| # | candidate \
         | policy |",
    );
    for (z, t) in &strata {
        let _ = write!(md, " z{:.0} t{:.0} |", z * 1000.0, t);
    }
    md.push_str("\n|---|---|---|");
    md.push_str(&"---|".repeat(strata.len()));
    md.push('\n');
    for r in report.ranking.iter().take(top) {
        let _ = write!(md, "| {} | {} | {} |", r.rank, r.candidate_id, r.policy);
        for &(z, t) in &strata {
            let worst = report
                .jobs
                .iter()
                .filter(|j| j.candidate_id == r.candidate_id)
                .filter_map(|j| j.policies.iter().find(|p| p.label == r.policy))
                .flat_map(|p| p.aggregate.severity.by_stratum.iter())
                .filter(|s| s.z_level_m == z && s.tilt_deg == t)
                .map(|s| s.severe_share)
                .fold(0.0, f64::max);
            if worst > 0.0 {
                let _ = write!(md, " {} |", pct(worst));
            } else {
                md.push_str(" · |");
            }
        }
        md.push('\n');
    }
    md
}

/// Per-height table: for every `(candidate, policy, z)` the worst severe / degraded share and
/// handoff feasible share over targets and sensors, the median whole-target and worst-camera
/// uniformity (median over jobs of the per-job medians), the worst CNR and the largest
/// glare-gradient proxy.
pub fn per_z_md(report: &StationStudyReport) -> String {
    let mut md = String::from(
        "\n## Per height (over targets and sensors)\n\nsevere / degraded = worst share of \
         `(pose, camera)` pairs at this height over targets and sensors; handoff = worst handoff \
         feasible share (reference); U = median of per-job median uniformity (whole-target \
         irradiance / worst camera signal); CNR = worst; grad = largest glare-gradient proxy.\n\n\
         | candidate | policy | z mm | severe % | degraded % | handoff | U target | U camera | CNR min | grad max |\n\
         |---|---|---|---|---|---|---|---|---|---|\n",
    );
    for candidate in &report.spec.candidates {
        for policy in &candidate.policies {
            let label = policy.label();
            let zs: Vec<&ZBreakdown> = report
                .jobs
                .iter()
                .filter(|j| j.candidate_id == candidate.id)
                .filter_map(|j| j.policies.iter().find(|p| p.label == label))
                .flat_map(|p| p.aggregate.per_z.iter())
                .collect();
            let mut levels: Vec<f64> = zs.iter().map(|z| z.z_level_m).collect();
            levels.sort_by(f64::total_cmp);
            levels.dedup();
            for z in levels {
                let at: Vec<_> = zs.iter().filter(|b| b.z_level_m == z).collect();
                let min = |f: fn(&ZBreakdown) -> f64| {
                    at.iter().map(|b| f(b)).fold(f64::INFINITY, f64::min)
                };
                let max = |f: fn(&ZBreakdown) -> f64| at.iter().map(|b| f(b)).fold(0.0, f64::max);
                let median = |f: fn(&ZBreakdown) -> f64| {
                    let mut v: Vec<f64> = at.iter().map(|b| f(b)).collect();
                    v.sort_by(f64::total_cmp);
                    v.get(v.len() / 2).copied().unwrap_or(0.0)
                };
                let _ = writeln!(
                    md,
                    "| {} | {} | {:.0} | {} | {} | {:.2} | {:.3} | {:.3} | {:.1} | {:.3} |",
                    candidate.id,
                    label,
                    z * 1000.0,
                    pct(max(|b| b.severe_share)),
                    pct(max(|b| b.degraded_share)),
                    min(|b| b.feasible_share),
                    median(|b| b.median_uniformity),
                    median(|b| b.median_camera_uniformity),
                    min(|b| b.min_cnr),
                    max(|b| b.max_glare_gradient),
                );
            }
        }
    }
    md
}

/// Long table: one line per `(candidate, policy, target, sensor, pose, camera)`.
pub fn pose_cameras_csv(report: &StationStudyReport) -> String {
    let mut csv = String::from(
        "candidate_id,policy,target_id,rig_id,pose_id,camera_id,n_visible,visible_fraction,\
         uniformity,max_gdr,min_c_eff,min_michelson,min_cnr,min_cnr_shared,darkest_white_e,\
         glare_gradient,exposure_ms,shared_exposure_ms,severity,severe_margin,degraded_margin,\
         limiting\n",
    );
    for job in &report.jobs {
        for policy in &job.policies {
            for k in &policy.poses {
                for c in &k.cameras {
                    let _ = writeln!(
                        csv,
                        "{},{},{},{},{},{},{},{:.4},{:.4},{:.4},{:.3},{:.4},{:.2},{:.2},{:.0},{:.4},{:.4},{:.4},{},{:.4},{:.4},{}",
                        job.candidate_id,
                        policy.label,
                        job.target_id,
                        job.rig_id,
                        k.pose_id,
                        c.camera_id,
                        c.n_visible,
                        c.visible_fraction,
                        c.uniformity,
                        c.max_gdr,
                        c.min_c_eff,
                        c.min_michelson,
                        c.min_cnr,
                        c.min_cnr_shared_exposure,
                        c.darkest_white_e,
                        c.glare_gradient,
                        c.exposure_ms,
                        c.shared_exposure_ms,
                        c.severity.label(),
                        c.severe_margin,
                        c.degraded_margin,
                        c.limiting
                    );
                }
            }
        }
    }
    csv
}

/// Detector observations as CSV.
pub fn detector_csv(report: &StudyDetectorReport) -> String {
    let mut csv = String::from(
        "candidate_id,policy,target_id,rig_id,pose_id,z_level_m,tilt_deg,camera_id,cnr,\
         glare_gradient,gdr,michelson,camera_uniformity,exposure_ms,expected,completeness,reference_completeness,bias_u_px,bias_v_px,rms_px,\
         p95_px,max_px,reference_rms_px,excess_rms_px,excess_bias_px,saturated_fraction,outcome\n",
    );
    for o in &report.observations {
        let _ = writeln!(
            csv,
            "{},{},{},{},{},{:.3},{},{},{:.2},{:.4},{:.4},{:.4},{:.4},{:.4},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.5},{}",
            o.candidate_id,
            o.policy,
            o.target_id,
            o.rig_id,
            o.pose_id,
            o.z_level_m,
            o.tilt_deg,
            o.camera_id,
            o.proxies.min_cnr,
            o.proxies.glare_gradient,
            o.proxies.max_gdr,
            o.proxies.min_michelson,
            o.proxies.uniformity,
            o.exposure_ms,
            o.expected,
            o.completeness,
            o.reference_completeness,
            o.mean_bias_px[0],
            o.mean_bias_px[1],
            o.rms_px,
            o.p95_px,
            o.max_px,
            o.reference_rms_px,
            o.excess_rms_px,
            o.excess_bias_px,
            o.saturated_fraction,
            o.outcome.label()
        );
    }
    csv
}

/// One-line description of a severity model.
pub fn severity_model_line(th: &SeverityThresholds) -> String {
    let limits = |l: &ProxyLimits| {
        let mut parts = Vec::new();
        if l.min_cnr > 0.0 {
            parts.push(format!("CNR < {:.1}", l.min_cnr));
        }
        if l.max_glare_gradient < f64::MAX {
            parts.push(format!("glare gradient > {:.3}", l.max_glare_gradient));
        }
        if l.max_gdr < f64::MAX {
            parts.push(format!("GDR > {:.3}", l.max_gdr));
        }
        if l.min_michelson > 0.0 {
            parts.push(format!("Michelson < {:.3}", l.min_michelson));
        }
        if l.min_camera_uniformity > 0.0 {
            parts.push(format!("camera U < {:.3}", l.min_camera_uniformity));
        }
        if parts.is_empty() {
            "never".to_string()
        } else {
            parts.join(" or ")
        }
    };
    format!(
        "severe if {}; degraded if {} ({} exposure)",
        limits(&th.severe),
        limits(&th.degraded),
        match th.exposure {
            ExposureMode::PerCamera => "per-camera",
            ExposureMode::Shared => "shared",
        }
    )
}

/// Proxy-versus-detector section: relations, quartile bins, calibrated model and confusions.
pub fn detector_md(report: &StudyDetectorReport, current: &SeverityThresholds) -> String {
    let fit = &report.selection.fit;
    let obs: Vec<&DetectorObservation> = report
        .observations
        .iter()
        .filter(|o| o.informative(fit.min_reference_matches))
        .collect();
    let count = |s: Severity| obs.iter().filter(|o| o.outcome == s).count();
    let classes = &report.selection.classes;
    let mut md = format!(
        "\n## Detector ground truth\n\n{} views rendered and detected ({} noise trials each, \
         paired seeds across policies), each against the same view under clean reference light \
         (uniform, glare-free, well exposed, same seeds); {} views are informative (reference \
         matches ≥ {} features; elsewhere the detector fails under clean light too). Outcome \
         classes: **severe** if completeness < {} × reference, or RMS > reference + {} px, or the \
         mean error shifts by > {} px, or nothing is matched; **degraded** if completeness < {} × \
         reference, or RMS > reference + {} px, or the mean shifts by > {} px; else ok. Observed \
         (informative): {} ok, {} degraded, {} severe.\n\n\
         Fit: per proxy and class, the most permissive limit whose bad tail has ≥ {} % severe \
         (≥ {} % degraded-or-worse) outcomes over ≥ {} views; kept if the rank correlation has \
         the expected sign.\n\n\
         | proxy | better | ρ vs excess RMS | ρ vs Δcompleteness | severe limit (tail views, rate, recall) | degraded limit (tail views, rate, recall) | verdict |\n\
         |---|---|---|---|---|---|---|\n",
        report.observations.len(),
        report.selection.noise_trials,
        obs.len(),
        fit.min_reference_matches,
        classes.severe.min_completeness_ratio,
        classes.severe.max_excess_rms_px,
        classes.severe.max_excess_bias_px,
        classes.degraded.min_completeness_ratio,
        classes.degraded.max_excess_rms_px,
        classes.degraded.max_excess_bias_px,
        count(Severity::Ok),
        count(Severity::Degraded),
        count(Severity::Severe),
        pct(fit.severe_min_rate),
        pct(fit.degraded_min_rate),
        fit.min_tail_views,
    );
    let class_fit = |f: &ClassFit| match f.threshold {
        Some(t) => format!(
            "{}{} ({}, {} %, {} %)",
            fmt_value(t),
            if f.kept { "" } else { " ✗" },
            f.n_tail,
            pct(f.tail_rate),
            pct(f.recall)
        ),
        None => "—".into(),
    };
    for r in &report.relations {
        let _ = writeln!(
            md,
            "| {} | {} | {:+.2} | {:+.2} | {} | {} | {} |",
            r.proxy,
            if r.higher_is_better {
                "higher"
            } else {
                "lower"
            },
            r.spearman_rms,
            r.spearman_completeness,
            class_fit(&r.severe),
            class_fit(&r.degraded),
            r.note
        );
    }
    md.push_str(
        "\nQuartile bins (by proxy value, worst quartile first): median excess RMS px / mean \
         completeness ratio / severe % / degraded % (value range).\n\n| proxy | Q1 | Q2 | Q3 | Q4 |\n|---|---|---|---|---|\n",
    );
    for r in &report.relations {
        let value =
            |o: &DetectorObservation| o.proxies.proxy(&r.proxy, current.exposure).unwrap_or(0.0);
        let mut sorted: Vec<&DetectorObservation> = obs.clone();
        sorted.sort_by(|a, b| value(a).total_cmp(&value(b)));
        if !r.higher_is_better {
            sorted.reverse();
        }
        let mut cells = Vec::new();
        for q in 0..4 {
            let bin = &sorted[q * sorted.len() / 4..(q + 1) * sorted.len() / 4];
            if bin.is_empty() {
                cells.push("—".to_string());
                continue;
            }
            let mut rms: Vec<f64> = bin.iter().map(|o| o.excess_rms_px).collect();
            rms.sort_by(f64::total_cmp);
            let ratio = bin
                .iter()
                .map(|o| {
                    if o.reference_completeness > 0.0 {
                        o.completeness / o.reference_completeness
                    } else {
                        1.0
                    }
                })
                .sum::<f64>()
                / bin.len() as f64;
            let share = |s: Severity| {
                bin.iter().filter(|o| o.outcome == s).count() as f64 / bin.len() as f64
            };
            cells.push(format!(
                "{:.3} / {:.2} / {} / {} ({}…{})",
                rms[rms.len() / 2],
                ratio,
                pct(share(Severity::Severe)),
                pct(share(Severity::Degraded)),
                fmt_value(value(bin[0])),
                fmt_value(value(bin[bin.len() - 1]))
            ));
        }
        let _ = writeln!(md, "| {} | {} |", r.proxy, cells.join(" | "));
    }
    let _ = writeln!(
        md,
        "\nCalibrated severity model: {}.\nSpec severity model: {}.\n\nConfusion on the \
         informative views (rows: detector outcome ok / degraded / severe; columns: predicted, \
         same order):\n\n| model | agreement | \
         severe missed | false severe | ok→(ok, deg, sev) | degraded→ | severe→ |\n|---|---|---|---|---|---|---|",
        severity_model_line(&report.calibrated),
        severity_model_line(current),
    );
    for (name, conf) in [
        ("spec", &report.current_confusion),
        ("calibrated", &report.calibrated_confusion),
    ] {
        let (missed, false_severe) = conf.severe_misses();
        let row = |i: usize| format!("{:?}", conf.counts[i]);
        let _ = writeln!(
            md,
            "| {name} | {:.2} | {missed} | {false_severe} | {} | {} | {} |",
            conf.agreement(),
            row(0),
            row(1),
            row(2)
        );
    }
    md.push_str(&per_policy_detector_md(report));
    md
}

fn fmt_value(v: f64) -> String {
    if v.abs() >= 100.0 {
        format!("{v:.0}")
    } else {
        format!("{v:.3}")
    }
}

/// Detector outcome per `(policy, z)` over the verified views.
fn per_policy_detector_md(report: &StudyDetectorReport) -> String {
    let mut md = String::from(
        "\nDetector outcome per policy and height (informative views of all verified candidates, \
         targets, sensors and cameras): outcome shares, median RMS and excess RMS (px), mean completeness.\n\n| policy | z mm | views | ok % | degraded % | severe % | RMS | excess RMS | completeness |\n|---|---|---|---|---|---|---|---|---|\n",
    );
    let min_matches = report.selection.fit.min_reference_matches;
    let informative: Vec<&DetectorObservation> = report
        .observations
        .iter()
        .filter(|o| o.informative(min_matches))
        .collect();
    let mut keys: Vec<(String, i64)> = informative
        .iter()
        .map(|o| (o.policy.clone(), (o.z_level_m * 1000.0).round() as i64))
        .collect();
    keys.sort();
    keys.dedup();
    for (policy, z) in keys {
        let bin: Vec<&DetectorObservation> = informative
            .iter()
            .copied()
            .filter(|o| o.policy == policy && (o.z_level_m * 1000.0).round() as i64 == z)
            .collect();
        let median = |f: fn(&DetectorObservation) -> f64| {
            let mut v: Vec<f64> = bin.iter().map(|o| f(o)).collect();
            v.sort_by(f64::total_cmp);
            v[v.len() / 2]
        };
        let share =
            |s: Severity| bin.iter().filter(|o| o.outcome == s).count() as f64 / bin.len() as f64;
        let _ = writeln!(
            md,
            "| {policy} | {z} | {} | {} | {} | {} | {:.3} | {:.3} | {:.3} |",
            bin.len(),
            pct(share(Severity::Ok)),
            pct(share(Severity::Degraded)),
            pct(share(Severity::Severe)),
            median(|o| o.rms_px),
            median(|o| o.excess_rms_px),
            bin.iter().map(|o| o.completeness).sum::<f64>() / bin.len() as f64
        );
    }
    md
}

/// Sample-grid convergence of the per-camera proxies: the study restricted to `candidate_ids`
/// and the stratified poses of `sampler`, at every grid of `grids`; per grid, the worst-camera
/// glare gradient, CNR and camera uniformity of every `(candidate, policy, target, sensor,
/// pose)` relative to the finest grid (median and max relative deviation).
pub fn grid_convergence_md(
    spec: &StationStudySpec,
    candidate_ids: &[&str],
    sampler: PoseSamplerSpec,
    grids: &[usize],
) -> Result<String> {
    let mut base = spec.clone();
    base.candidates
        .retain(|c| candidate_ids.iter().any(|id| c.id == *id));
    base.sampler = sampler;
    let mut runs = Vec::new();
    for &n in grids {
        let mut s = base.clone();
        for t in &mut s.targets {
            t.sample_grid = sample_grid_for(n, t.width_m, t.height_m);
        }
        let started = std::time::Instant::now();
        let report = run_station_study(&s, None, None)?;
        runs.push((n, report, started.elapsed().as_secs_f64()));
    }
    let Some((n_ref, reference, _)) = runs.last() else {
        return Ok(String::new());
    };
    let key_values = |report: &StationStudyReport| -> Vec<(String, [f64; 3])> {
        report
            .jobs
            .iter()
            .flat_map(|j| {
                j.policies.iter().flat_map(move |p| {
                    p.poses.iter().map(move |k| {
                        (
                            format!(
                                "{}|{}|{}|{}|{}",
                                j.candidate_id, p.label, j.target_id, j.rig_id, k.pose_id
                            ),
                            [k.max_glare_gradient, k.min_cnr, k.worst_camera_uniformity],
                        )
                    })
                })
            })
            .collect()
    };
    let reference = key_values(reference);
    let mut md = format!(
        "\n## Sample-grid convergence\n\nCandidates {}; reference grid {n_ref} columns. Relative \
         deviation of the worst-camera KPIs from the reference (median / max over poses, \
         policies, targets, sensors).\n\n| grid | glare gradient | CNR | camera U | runtime s |\n|---|---|---|---|---|\n",
        candidate_ids.join(", "),
    );
    for (n, report, secs) in &runs {
        let values = key_values(report);
        let mut dev = [Vec::new(), Vec::new(), Vec::new()];
        for (key, v) in &values {
            if let Some((_, r)) = reference.iter().find(|(k, _)| k == key) {
                for i in 0..3 {
                    if r[i].abs() > 1e-12 {
                        dev[i].push(((v[i] - r[i]) / r[i]).abs());
                    }
                }
            }
        }
        let cell = |d: &mut Vec<f64>| {
            if d.is_empty() {
                return "—".to_string();
            }
            d.sort_by(f64::total_cmp);
            format!("{:.3} / {:.3}", d[d.len() / 2], d[d.len() - 1])
        };
        let [mut g, mut c, mut u] = dev;
        let _ = writeln!(
            md,
            "| {n} cols | {} | {} | {} | {secs:.1} |",
            cell(&mut g),
            cell(&mut c),
            cell(&mut u)
        );
    }
    Ok(md)
}
