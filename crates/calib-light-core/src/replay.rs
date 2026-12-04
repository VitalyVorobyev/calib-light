use serde::{Deserialize, Serialize};

use crate::annular_geom::AnnularStationDesign;
use crate::control::{ControlConstraints, ControlSolution};

/// Single hardware actuation record for deterministic cobot/LED replay.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HardwareReplayRecord {
    pub pose_id: String,
    pub pose_index: usize,
    pub shot_index: usize,
    pub exposure_ms: f64,
    pub settle_ms: f64,
    pub trigger_offset_ms: f64,
    pub channel_ids: Vec<String>,
    pub continuous_drives: Vec<f64>,
    pub quantized_drives: Vec<f64>,
    pub pwm_counts: Vec<u32>,
    pub expected_optical_power_w: f64,
    pub expected_electrical_power_w: f64,
}

/// Complete versioned dry-run hardware replay table for cobot & driver validation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HardwareReplayTable {
    pub schema_version: u32,
    pub design_id: String,
    pub design_name: String,
    pub policy_label: String,
    pub pwm_bits: Option<u8>,
    pub dark_reference_exposure_ms: f64,
    pub ambient_irradiance_w_m2: f64,
    pub temperature_drift_allowance_pct: f64,
    pub is_radiometrically_calibrated: bool,
    pub provenance_note: String,
    pub records: Vec<HardwareReplayRecord>,
    pub dry_run_valid: bool,
    pub dry_run_warnings: Vec<String>,
}

/// Construct and dry-run validate a [`HardwareReplayTable`] from a solved [`ControlSolution`].
pub fn build_hardware_replay_table(
    design: &AnnularStationDesign,
    solution: &ControlSolution,
    constraints: &ControlConstraints,
    ambient_w_m2: f64,
    settle_ms: f64,
    is_calibrated: bool,
) -> HardwareReplayTable {
    let policy_label = match &solution.policy {
        crate::control::ControlPolicy::Uniform => "uniform".to_string(),
        crate::control::ControlPolicy::Static => "static".to_string(),
        crate::control::ControlPolicy::Adaptive => "adaptive".to_string(),
        crate::control::ControlPolicy::MultiShot { max_shots, .. } => {
            format!("multi_shot_{max_shots}")
        }
    };

    let mut records = Vec::new();
    let mut warnings = Vec::new();
    let mut running_t_ms = 0.0_f64;
    let max_pwm = constraints
        .pwm_bits
        .map(|b| (1_u32 << b.clamp(4, 16)) - 1)
        .unwrap_or(1000);

    for pose_cmd in &solution.per_pose_commands {
        for shot in &pose_cmd.shots {
            running_t_ms += settle_ms.max(0.0);
            if shot.exposure_ms < constraints.exposure_bounds_ms[0] - 1e-4
                || shot.exposure_ms > constraints.exposure_bounds_ms[1] + 1e-4
            {
                warnings.push(format!(
                    "{} shot {}: exposure {:.2} ms outside [{:.2}, {:.2}] ms",
                    pose_cmd.pose_id,
                    shot.shot_index,
                    shot.exposure_ms,
                    constraints.exposure_bounds_ms[0],
                    constraints.exposure_bounds_ms[1]
                ));
            }
            if shot.electrical_power_w > constraints.max_electrical_power_w + 1e-2 {
                warnings.push(format!(
                    "{} shot {}: electrical power {:.2} W exceeds cap {:.2} W",
                    pose_cmd.pose_id,
                    shot.shot_index,
                    shot.electrical_power_w,
                    constraints.max_electrical_power_w
                ));
            }
            if shot.pwm_counts.iter().any(|&c| c > max_pwm) {
                warnings.push(format!(
                    "{} shot {}: PWM count exceeds max {max_pwm}",
                    pose_cmd.pose_id, shot.shot_index
                ));
            }

            records.push(HardwareReplayRecord {
                pose_id: pose_cmd.pose_id.clone(),
                pose_index: pose_cmd.pose_index,
                shot_index: shot.shot_index,
                exposure_ms: shot.exposure_ms,
                settle_ms: settle_ms.max(0.0),
                trigger_offset_ms: running_t_ms,
                channel_ids: solution.channel_ids.clone(),
                continuous_drives: shot.continuous_drives.clone(),
                quantized_drives: shot.quantized_drives.clone(),
                pwm_counts: shot.pwm_counts.clone(),
                expected_optical_power_w: shot.optical_power_w,
                expected_electrical_power_w: shot.electrical_power_w,
            });
            running_t_ms += shot.exposure_ms;
        }
    }

    if !is_calibrated {
        warnings.push(
            "Contains Assumed radiometric parameters; perform dark/ambient/1-channel calibration before hardware actuation.".into(),
        );
    }
    if !solution.quantized_feasible {
        warnings
            .push("Post-quantization control validation reported constraint violations.".into());
    }

    let dry_run_valid = solution.quantized_feasible
        && !records.is_empty()
        && records.iter().all(|r| {
            r.exposure_ms > 0.0
                && r.expected_electrical_power_w <= constraints.max_electrical_power_w + 1e-2
                && r.pwm_counts.iter().all(|&c| c <= max_pwm)
        });

    HardwareReplayTable {
        schema_version: 1,
        design_id: design.id.clone(),
        design_name: design.name.clone(),
        policy_label,
        pwm_bits: constraints.pwm_bits,
        dark_reference_exposure_ms: records.first().map_or(1.0, |r| r.exposure_ms),
        ambient_irradiance_w_m2: ambient_w_m2,
        temperature_drift_allowance_pct: 3.0,
        is_radiometrically_calibrated: is_calibrated,
        provenance_note: if is_calibrated {
            "Measured / Datasheet calibrated station".into()
        } else {
            "Assumed engineering priors (dry-run only)".into()
        },
        records,
        dry_run_valid,
        dry_run_warnings: warnings,
    }
}
