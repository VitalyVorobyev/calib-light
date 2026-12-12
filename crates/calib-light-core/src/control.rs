use std::collections::BTreeMap;

use microlp::{ComparisonOp, OptimizationDirection, Problem, SolveOutcome};
use serde::{Deserialize, Serialize};

use crate::annular_geom::{AnnularStationDesign, build_led_channels};
use crate::error::CoreError;
use crate::sector_mask::{MaskTarget, SectorMaskParams};
use crate::study_kpi::geometric_channel_mask;
use crate::transport::LinearResponseModel;
use crate::work_volume::RigPriority;

/// Illumination control policy under comparison.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ControlPolicy {
    /// Equal baseline drive across all channels under the same per-shot power and exposure limits.
    Uniform,
    /// Single fixed channel drive vector shared across all training poses & cameras, tested unchanged on validation poses.
    #[default]
    Static,
    /// Per-pose channel drive vector jointly satisfying all participating cameras at each pose.
    Adaptive,
    /// Synchronized multi-shot capture with at most `max_shots` complementary exposures per pose.
    MultiShot {
        #[serde(default = "default_max_shots")]
        max_shots: usize,
        /// Total electrical sequence energy budget per pose in Joules (`J`).
        #[serde(default = "default_seq_energy_j")]
        max_sequence_energy_j: f64,
        /// Total sequence time budget per pose including `settle_time_ms` per shot (`ms`).
        #[serde(default = "default_seq_time_ms")]
        max_sequence_time_ms: f64,
        /// Mechanical/driver settle overhead per shot (`ms`).
        #[serde(default = "default_settle_ms")]
        settle_time_ms: f64,
    },
    /// Flat sector tables only: per pose, the binary geometric sector mask
    /// ([`crate::geometric_channel_mask`], the same code path as the volume study) at one global
    /// level — every ON cell at full drive with the exposure fitted to the well limits, dimmed only
    /// if even the shortest exposure would saturate.
    SectorMask {
        /// Specular exclusion half-angle (deg).
        #[serde(default = "default_mask_margin_deg")]
        margin_deg: f64,
        /// Minimum ON fraction of the table area.
        #[serde(default = "default_mask_min_on_fraction")]
        min_on_fraction: f64,
    },
}

impl ControlPolicy {
    /// Short stable label (`uniform`, `static`, `adaptive`, `multi_shot_{k}`,
    /// `sector_mask_m{margin}`).
    pub fn label(&self) -> String {
        match self {
            ControlPolicy::Uniform => "uniform".into(),
            ControlPolicy::Static => "static".into(),
            ControlPolicy::Adaptive => "adaptive".into(),
            ControlPolicy::MultiShot { max_shots, .. } => format!("multi_shot_{max_shots}"),
            ControlPolicy::SectorMask { margin_deg, .. } => format!("sector_mask_m{margin_deg}"),
        }
    }
}

fn default_mask_margin_deg() -> f64 {
    SectorMaskParams::default().margin_deg
}
fn default_mask_min_on_fraction() -> f64 {
    SectorMaskParams::default().min_on_fraction
}

fn default_max_shots() -> usize {
    2
}
fn default_seq_energy_j() -> f64 {
    0.25
}
fn default_seq_time_ms() -> f64 {
    35.0
}
fn default_settle_ms() -> f64 {
    2.5
}

/// Hard constraints and objective penalty for inner constrained control LP.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlConstraints {
    /// Minimum usable white diffuse electron signal as a fraction of full-well (`D_white >= frac * FW`).
    #[serde(default = "default_min_diff_frac")]
    pub min_diffuse_well_fraction: f64,
    /// Minimum required Michelson contrast `(W - B) / (W + B)` above black level.
    #[serde(default = "default_min_contrast")]
    pub min_michelson_contrast: f64,
    /// Maximum allowed specular-to-diffuse glare ratio `gamma` (`S <= gamma * D_white`).
    #[serde(default = "default_max_glare_gamma")]
    pub max_glare_ratio_gamma: f64,
    /// Maximum allowed total electron fill as a fraction of full-well (`Qmax = frac * FW`).
    #[serde(default = "default_max_well_frac")]
    pub max_well_fraction: f64,
    /// Per-shot total optical power cap (`W`).
    #[serde(default = "default_max_opt_w")]
    pub max_optical_power_w: f64,
    /// Per-shot total electrical power cap (`W`).
    #[serde(default = "default_max_elec_w")]
    pub max_electrical_power_w: f64,
    /// Allowed exposure range `[min_ms, max_ms]`.
    #[serde(default = "default_exp_bounds")]
    pub exposure_bounds_ms: [f64; 2],
    /// Linear energy/power penalty weight `lambda` in `minimize t + lambda * sum p_j u_j`.
    #[serde(default = "default_power_lambda")]
    pub power_penalty_lambda: f64,
    /// Optional PWM driver bit depth (e.g. `10` = 1024 steps) for quantization & revalidation.
    #[serde(default = "default_pwm_bits")]
    pub pwm_bits: Option<u8>,
}

fn default_min_diff_frac() -> f64 {
    0.18
}
fn default_min_contrast() -> f64 {
    0.35
}
fn default_max_glare_gamma() -> f64 {
    0.25
}
fn default_max_well_frac() -> f64 {
    0.88
}
fn default_max_opt_w() -> f64 {
    16.0
}
fn default_max_elec_w() -> f64 {
    45.0
}
fn default_exp_bounds() -> [f64; 2] {
    [0.2, 15.0]
}
fn default_power_lambda() -> f64 {
    0.05
}
fn default_pwm_bits() -> Option<u8> {
    Some(10)
}

impl Default for ControlConstraints {
    fn default() -> Self {
        Self {
            min_diffuse_well_fraction: default_min_diff_frac(),
            min_michelson_contrast: default_min_contrast(),
            max_glare_ratio_gamma: default_max_glare_gamma(),
            max_well_fraction: default_max_well_frac(),
            max_optical_power_w: default_max_opt_w(),
            max_electrical_power_w: default_max_elec_w(),
            exposure_bounds_ms: default_exp_bounds(),
            power_penalty_lambda: default_power_lambda(),
            pwm_bits: default_pwm_bits(),
        }
    }
}

/// Specific constraint violation / slack recorded when validating or diagnosing a drive command.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RowConstraintViolation {
    pub rig_id: String,
    pub pose_id: String,
    pub pose_index: usize,
    pub camera_id: String,
    pub sample_index: usize,
    pub constraint_kind: String,
    pub slack_value: f64,
}

/// Complete infeasibility or post-quantization slack diagnostic report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlValidationSummary {
    pub feasible: bool,
    pub worst_glare_e: f64,
    pub worst_glare_ratio: f64,
    pub min_contrast: f64,
    pub min_diffuse_well_fraction: f64,
    pub max_well_fraction: f64,
    pub total_optical_power_w: f64,
    pub total_electrical_power_w: f64,
    pub total_capture_time_ms: f64,
    pub total_energy_j: f64,
    pub violations: Vec<RowConstraintViolation>,
}

/// Single shot command produced by the control solver.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShotCommand {
    pub shot_index: usize,
    pub exposure_ms: f64,
    /// Continuous normalized channel drives `[0, 1]`.
    pub continuous_drives: Vec<f64>,
    /// Hardware-quantized normalized channel drives `[0, 1]` after PWM & LUT mapping.
    pub quantized_drives: Vec<f64>,
    pub pwm_counts: Vec<u32>,
    pub optical_power_w: f64,
    pub electrical_power_w: f64,
}

/// Per-pose command entry (one shot for Uniform/Static/Adaptive, up to K shots for MultiShot).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseControlEntry {
    pub pose_id: String,
    pub pose_index: usize,
    pub shots: Vec<ShotCommand>,
    /// For MultiShot, assigned shot index per row index in `LinearResponseModel`.
    #[serde(default)]
    pub row_shot_assignments: BTreeMap<usize, usize>,
}

/// Full result of solving a [`ControlPolicy`] on a [`LinearResponseModel`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlSolution {
    pub policy: ControlPolicy,
    pub feasible: bool,
    pub quantized_feasible: bool,
    pub channel_ids: Vec<String>,
    pub per_pose_commands: Vec<PoseControlEntry>,
    pub train_validation: ControlValidationSummary,
    pub heldout_validation: ControlValidationSummary,
    /// Optional worst-case degradation under held-out nearest-pose lookup / perturbation check (Adaptive).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub adaptive_lookup_max_glare_ratio: Option<f64>,
    pub solve_time_ms: u64,
}

/// Quantize continuous normalized drives `[0, 1]` to hardware PWM counts and apply bank LUTs.
///
/// The LUT of drive `j` is that of the LED bank feeding the design channel whose id equals
/// `model.channel_ids[j]` (bank 0 if the id is unknown).
pub fn quantize_drives(
    design: &AnnularStationDesign,
    model: &LinearResponseModel,
    continuous: &[f64],
    pwm_bits: Option<u8>,
) -> (Vec<f64>, Vec<u32>) {
    let steps = pwm_bits.map(|b| ((1_u32 << b.clamp(4, 16)) - 1) as f64);
    let mut q_drives = Vec::with_capacity(continuous.len());
    let mut counts = Vec::with_capacity(continuous.len());
    let banks = &design.led_array.banks;
    let n_banks = banks.len().max(1);
    let channels = build_led_channels(&design.family, &design.led_array);
    let bank_of = |j: usize| {
        model
            .channel_ids
            .get(j)
            .and_then(|id| channels.iter().find(|ch| &ch.channel_id == id))
            .map_or(0, |ch| ch.bank_idx)
    };

    for (j, &w) in continuous.iter().enumerate() {
        let clamped = w.clamp(0.0, 1.0);
        let (cmd_q, cnt) = if let Some(s) = steps {
            let c = (clamped * s).round().clamp(0.0, s);
            (c / s, c as u32)
        } else {
            (clamped, (clamped * 1000.0).round() as u32)
        };
        let b_idx = bank_of(j).min(n_banks - 1);
        let flux_q = banks.get(b_idx).map_or(cmd_q, |b| b.driver_to_flux(cmd_q));
        q_drives.push(flux_q);
        counts.push(cnt);
    }
    (q_drives, counts)
}

/// Drives and exposure of a binary `mask` on `rows` at one global level: ON channels at drive
/// `1`, exposure the longest within `exposure_bounds_ms` keeping every row's total signal (white
/// diffuse + specular + ambient + dark) at or below `max_well_fraction · FW`; if even the
/// shortest exposure saturates, the ON channels are dimmed to the common level that fits.
fn binary_mask_shot(
    model: &LinearResponseModel,
    rows: &[usize],
    mask: &[bool],
    constraints: &ControlConstraints,
) -> (Vec<f64>, f64) {
    let [t_min, t_max] = constraints.exposure_bounds_ms;
    let drives: Vec<f64> = mask.iter().map(|&on| if on { 1.0 } else { 0.0 }).collect();
    let mut t = t_max;
    for &r in rows {
        let (dw, _, s, amb, dark) = model.eval_row_electrons(r, &drives, 1.0);
        let rate = dw + s + amb + dark;
        if rate > 0.0 {
            t = t.min(constraints.max_well_fraction * model.camera_full_well_e[r] / rate);
        }
    }
    if t >= t_min {
        return (drives, t);
    }
    let mut level = 1.0_f64;
    for &r in rows {
        let (dw, _, s, amb, dark) = model.eval_row_electrons(r, &drives, t_min);
        let budget = constraints.max_well_fraction * model.camera_full_well_e[r] - amb - dark;
        if dw + s > 0.0 {
            level = level.min((budget / (dw + s)).max(0.0));
        }
    }
    (drives.iter().map(|d| d * level).collect(), t_min)
}

/// Validate a single `(drives, exposure_ms)` command on `row_indices` (or per-row assigned shots).
pub fn validate_rows_against_constraints(
    model: &LinearResponseModel,
    row_indices: &[usize],
    row_shot_map: &BTreeMap<usize, (&[f64], f64)>,
    default_cmd: (&[f64], f64),
    constraints: &ControlConstraints,
) -> ControlValidationSummary {
    let mut worst_glare_e = 0.0_f64;
    let mut worst_glare_ratio = 0.0_f64;
    let mut min_contrast = f64::INFINITY;
    let mut min_diff_wf = f64::INFINITY;
    let mut max_wf = 0.0_f64;
    let mut violations = Vec::new();

    for &r in row_indices {
        let (drives, exp_ms) = row_shot_map.get(&r).copied().unwrap_or(default_cmd);
        let (dw, db, sp, aw, dark) = model.eval_row_electrons(r, drives, exp_ms);
        let ab = model.ambient_black_rate[r] * exp_ms;
        let fw = model.camera_full_well_e[r].max(1.0);
        let w_tot = dw + sp + aw + dark;
        let b_tot = db + sp + ab + dark;
        let contrast = if w_tot + b_tot > 1e-6 {
            (w_tot - b_tot) / (w_tot + b_tot)
        } else {
            0.0
        };
        let glare_ratio = if dw > 1e-6 { sp / dw } else { 1.0 };
        let diff_wf = dw / fw;
        let tot_wf = w_tot / fw;

        worst_glare_e = worst_glare_e.max(sp);
        worst_glare_ratio = worst_glare_ratio.max(glare_ratio);
        min_contrast = min_contrast.min(contrast);
        min_diff_wf = min_diff_wf.min(diff_wf);
        max_wf = max_wf.max(tot_wf);

        let row_id = &model.rows[r];
        let tol = 1e-4;
        if diff_wf + tol < constraints.min_diffuse_well_fraction {
            violations.push(RowConstraintViolation {
                rig_id: row_id.rig_id.clone(),
                pose_id: row_id.pose_id.clone(),
                pose_index: row_id.pose_index,
                camera_id: row_id.camera_id.clone(),
                sample_index: row_id.sample_index,
                constraint_kind: "min_diffuse_signal".into(),
                slack_value: constraints.min_diffuse_well_fraction - diff_wf,
            });
        }
        if glare_ratio > constraints.max_glare_ratio_gamma + tol {
            violations.push(RowConstraintViolation {
                rig_id: row_id.rig_id.clone(),
                pose_id: row_id.pose_id.clone(),
                pose_index: row_id.pose_index,
                camera_id: row_id.camera_id.clone(),
                sample_index: row_id.sample_index,
                constraint_kind: "max_glare_ratio".into(),
                slack_value: glare_ratio - constraints.max_glare_ratio_gamma,
            });
        }
        if contrast + tol < constraints.min_michelson_contrast {
            violations.push(RowConstraintViolation {
                rig_id: row_id.rig_id.clone(),
                pose_id: row_id.pose_id.clone(),
                pose_index: row_id.pose_index,
                camera_id: row_id.camera_id.clone(),
                sample_index: row_id.sample_index,
                constraint_kind: "min_contrast".into(),
                slack_value: constraints.min_michelson_contrast - contrast,
            });
        }
        if tot_wf > constraints.max_well_fraction + tol {
            violations.push(RowConstraintViolation {
                rig_id: row_id.rig_id.clone(),
                pose_id: row_id.pose_id.clone(),
                pose_index: row_id.pose_index,
                camera_id: row_id.camera_id.clone(),
                sample_index: row_id.sample_index,
                constraint_kind: "max_full_well".into(),
                slack_value: tot_wf - constraints.max_well_fraction,
            });
        }
    }

    let (d0, exp0) = default_cmd;
    let opt_w: f64 = d0
        .iter()
        .zip(model.channel_opt_w_per_unit.iter())
        .map(|(d, p)| d * p)
        .sum();
    let elec_w: f64 = d0
        .iter()
        .zip(model.channel_elec_w_per_unit.iter())
        .map(|(d, p)| d * p)
        .sum();
    let tol_p = 1e-3;
    if opt_w > constraints.max_optical_power_w + tol_p {
        violations.push(RowConstraintViolation {
            rig_id: "station".into(),
            pose_id: "all".into(),
            pose_index: 0,
            camera_id: "all".into(),
            sample_index: 0,
            constraint_kind: "max_optical_power_w".into(),
            slack_value: opt_w - constraints.max_optical_power_w,
        });
    }
    if elec_w > constraints.max_electrical_power_w + tol_p {
        violations.push(RowConstraintViolation {
            rig_id: "station".into(),
            pose_id: "all".into(),
            pose_index: 0,
            camera_id: "all".into(),
            sample_index: 0,
            constraint_kind: "max_electrical_power_w".into(),
            slack_value: elec_w - constraints.max_electrical_power_w,
        });
    }

    ControlValidationSummary {
        feasible: violations.is_empty(),
        worst_glare_e,
        worst_glare_ratio,
        min_contrast: if min_contrast.is_finite() {
            min_contrast
        } else {
            0.0
        },
        min_diffuse_well_fraction: if min_diff_wf.is_finite() {
            min_diff_wf
        } else {
            0.0
        },
        max_well_fraction: max_wf,
        total_optical_power_w: opt_w,
        total_electrical_power_w: elec_w,
        total_capture_time_ms: exp0,
        total_energy_j: elec_w * exp0 * 1e-3,
        violations,
    }
}

/// Solve exact joint exposure + channel-drive LP on `row_indices` using `u_j = t_exp * w_j`.
/// When `uniform_only` is true, constrains all `u_j` to share one scalar drive `u_scalar`.
fn solve_joint_lp(
    model: &LinearResponseModel,
    row_indices: &[usize],
    constraints: &ControlConstraints,
    uniform_only: bool,
) -> Option<(Vec<f64>, f64)> {
    let m = model.n_channels();
    if m == 0 || row_indices.is_empty() {
        return None;
    }
    let exp_lo = constraints.exposure_bounds_ms[0].max(0.02);
    let exp_hi = constraints.exposure_bounds_ms[1].max(exp_lo);
    let mut prob = Problem::new(OptimizationDirection::Minimize);

    let v_t = prob.add_var(1.0, (0.0, 1.0e9));
    let v_texp = prob.add_var(0.0, (exp_lo, exp_hi));

    let u_vars: Vec<microlp::Variable> = if uniform_only {
        let sum_elec: f64 = model.channel_elec_w_per_unit.iter().sum();
        let u_s = prob.add_var(constraints.power_penalty_lambda * sum_elec, (0.0, exp_hi));
        vec![u_s; m]
    } else {
        (0..m)
            .map(|j| {
                prob.add_var(
                    constraints.power_penalty_lambda * model.channel_elec_w_per_unit[j],
                    (0.0, exp_hi),
                )
            })
            .collect()
    };

    if uniform_only {
        let u_s = u_vars[0];
        prob.add_constraint([(u_s, 1.0), (v_texp, -1.0)], ComparisonOp::Le, 0.0);
    } else {
        for &uj in &u_vars {
            prob.add_constraint([(uj, 1.0), (v_texp, -1.0)], ComparisonOp::Le, 0.0);
        }
    }

    // Power budgets: sum_j p_j u_j <= P_max * t_exp
    if uniform_only {
        let sum_opt: f64 = model.channel_opt_w_per_unit.iter().sum();
        let sum_elec: f64 = model.channel_elec_w_per_unit.iter().sum();
        prob.add_constraint(
            [
                (u_vars[0], sum_opt),
                (v_texp, -constraints.max_optical_power_w),
            ],
            ComparisonOp::Le,
            0.0,
        );
        prob.add_constraint(
            [
                (u_vars[0], sum_elec),
                (v_texp, -constraints.max_electrical_power_w),
            ],
            ComparisonOp::Le,
            0.0,
        );
    } else {
        let mut opt_row: Vec<(microlp::Variable, f64)> = u_vars
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.channel_opt_w_per_unit[j]))
            .collect();
        opt_row.push((v_texp, -constraints.max_optical_power_w));
        prob.add_constraint(&opt_row, ComparisonOp::Le, 0.0);

        let mut elec_row: Vec<(microlp::Variable, f64)> = u_vars
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.channel_elec_w_per_unit[j]))
            .collect();
        elec_row.push((v_texp, -constraints.max_electrical_power_w));
        prob.add_constraint(&elec_row, ComparisonOp::Le, 0.0);
    }

    let c_min = constraints.min_michelson_contrast.clamp(0.0, 0.95);
    let gamma = constraints.max_glare_ratio_gamma.max(0.0);

    for &r in row_indices {
        let fw = model.camera_full_well_e[r].max(1.0);
        let d_min = constraints.min_diffuse_well_fraction * fw;
        let q_max = constraints.max_well_fraction * fw;
        let aw = model.ambient_white_rate[r];
        let ab = model.ambient_black_rate[r];
        let dark = model.dark_rate[r];

        let acc_coeff = |coeffs: &[f64]| -> Vec<(microlp::Variable, f64)> {
            if uniform_only {
                let s: f64 = coeffs.iter().sum();
                vec![(u_vars[0], s)]
            } else {
                u_vars.iter().copied().zip(coeffs.iter().copied()).collect()
            }
        };

        // 1. (S * u)_r - t <= 0
        let mut c_epi = acc_coeff(&model.s_rate[r]);
        c_epi.push((v_t, -1.0));
        prob.add_constraint(&c_epi, ComparisonOp::Le, 0.0);

        // 2. (D_w * u)_r >= D_min
        let c_diff = acc_coeff(&model.d_white_rate[r]);
        prob.add_constraint(&c_diff, ComparisonOp::Ge, d_min);

        // 3. (S - gamma * D_w) * u_r <= 0
        let sg_coeffs: Vec<f64> = (0..m)
            .map(|j| model.s_rate[r][j] - gamma * model.d_white_rate[r][j])
            .collect();
        let c_gamma = acc_coeff(&sg_coeffs);
        prob.add_constraint(&c_gamma, ComparisonOp::Le, 0.0);

        // 4. Contrast preservation
        let con_coeffs: Vec<f64> = (0..m)
            .map(|j| {
                let dw = model.d_white_rate[r][j];
                let db = model.d_black_rate[r][j];
                let sp = model.s_rate[r][j];
                (dw - db) - c_min * (dw + db + 2.0 * sp)
            })
            .collect();
        let mut c_con = acc_coeff(&con_coeffs);
        c_con.push((v_texp, (aw - ab) - c_min * (aw + ab + 2.0 * dark)));
        prob.add_constraint(&c_con, ComparisonOp::Ge, 0.0);

        // 5. Full well headroom: (D_w + S) * u_r + (a_w + dark) * t_exp <= Q_max
        let sat_coeffs: Vec<f64> = (0..m)
            .map(|j| model.d_white_rate[r][j] + model.s_rate[r][j])
            .collect();
        let mut c_sat = acc_coeff(&sat_coeffs);
        c_sat.push((v_texp, aw + dark));
        prob.add_constraint(&c_sat, ComparisonOp::Le, q_max);
    }

    let SolveOutcome::Solution(sol) = prob.solve().ok()? else {
        return None;
    };
    let t_exp = sol[v_texp].clamp(exp_lo, exp_hi);
    let drives: Vec<f64> = if uniform_only {
        let w = (sol[u_vars[0]] / t_exp.max(1e-6)).clamp(0.0, 1.0);
        vec![w; m]
    } else {
        u_vars
            .iter()
            .map(|&u| (sol[u] / t_exp.max(1e-6)).clamp(0.0, 1.0))
            .collect()
    };
    Some((drives, t_exp))
}

/// Elastic-slack fallback LP minimizing normalized constraint violation when hard LP is infeasible.
fn solve_elastic_fallback(
    model: &LinearResponseModel,
    row_indices: &[usize],
    constraints: &ControlConstraints,
    uniform_only: bool,
) -> (Vec<f64>, f64) {
    let m = model.n_channels();
    if m == 0 || row_indices.is_empty() {
        return (vec![0.0; m], constraints.exposure_bounds_ms[0]);
    }
    let exp_lo = constraints.exposure_bounds_ms[0].max(0.02);
    let exp_hi = constraints.exposure_bounds_ms[1].max(exp_lo);

    let mut prob = Problem::new(OptimizationDirection::Minimize);
    let v_texp = prob.add_var(0.0, (exp_lo, exp_hi));
    let u_vars: Vec<microlp::Variable> = if uniform_only {
        let u_s = prob.add_var(0.001, (0.0, exp_hi));
        vec![u_s; m]
    } else {
        (0..m).map(|_| prob.add_var(0.001, (0.0, exp_hi))).collect()
    };

    if uniform_only {
        let sum_opt: f64 = model.channel_opt_w_per_unit.iter().sum();
        let sum_elec: f64 = model.channel_elec_w_per_unit.iter().sum();
        prob.add_constraint([(u_vars[0], 1.0), (v_texp, -1.0)], ComparisonOp::Le, 0.0);
        prob.add_constraint(
            [
                (u_vars[0], sum_opt),
                (v_texp, -constraints.max_optical_power_w),
            ],
            ComparisonOp::Le,
            0.0,
        );
        prob.add_constraint(
            [
                (u_vars[0], sum_elec),
                (v_texp, -constraints.max_electrical_power_w),
            ],
            ComparisonOp::Le,
            0.0,
        );
    } else {
        for &uj in &u_vars {
            prob.add_constraint([(uj, 1.0), (v_texp, -1.0)], ComparisonOp::Le, 0.0);
        }
        let mut opt_row: Vec<(microlp::Variable, f64)> = u_vars
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.channel_opt_w_per_unit[j]))
            .collect();
        opt_row.push((v_texp, -constraints.max_optical_power_w));
        prob.add_constraint(&opt_row, ComparisonOp::Le, 0.0);

        let mut elec_row: Vec<(microlp::Variable, f64)> = u_vars
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.channel_elec_w_per_unit[j]))
            .collect();
        elec_row.push((v_texp, -constraints.max_electrical_power_w));
        prob.add_constraint(&elec_row, ComparisonOp::Le, 0.0);
    }

    let c_min = constraints.min_michelson_contrast.clamp(0.0, 0.95);
    let gamma = constraints.max_glare_ratio_gamma.max(0.0);

    for &r in row_indices {
        let fw = model.camera_full_well_e[r].max(1.0);
        let d_min = constraints.min_diffuse_well_fraction * fw;
        let q_max = constraints.max_well_fraction * fw;
        let aw = model.ambient_white_rate[r];
        let ab = model.ambient_black_rate[r];
        let dark = model.dark_rate[r];

        let s_d = prob.add_var(1.0 / fw, (0.0, 1e9));
        let s_g = prob.add_var(2.0 / fw, (0.0, 1e9));
        let s_c = prob.add_var(1.0 / fw, (0.0, 1e9));
        let s_q = prob.add_var(2.0 / fw, (0.0, 1e9));

        let acc_coeff = |coeffs: &[f64]| -> Vec<(microlp::Variable, f64)> {
            if uniform_only {
                vec![(u_vars[0], coeffs.iter().sum())]
            } else {
                u_vars.iter().copied().zip(coeffs.iter().copied()).collect()
            }
        };

        let mut c1 = acc_coeff(&model.d_white_rate[r]);
        c1.push((s_d, 1.0));
        prob.add_constraint(&c1, ComparisonOp::Ge, d_min);

        let sg: Vec<f64> = (0..m)
            .map(|j| model.s_rate[r][j] - gamma * model.d_white_rate[r][j])
            .collect();
        let mut c2 = acc_coeff(&sg);
        c2.push((s_g, -1.0));
        prob.add_constraint(&c2, ComparisonOp::Le, 0.0);

        let con: Vec<f64> = (0..m)
            .map(|j| {
                let dw = model.d_white_rate[r][j];
                let db = model.d_black_rate[r][j];
                let sp = model.s_rate[r][j];
                (dw - db) - c_min * (dw + db + 2.0 * sp)
            })
            .collect();
        let mut c3 = acc_coeff(&con);
        c3.push((v_texp, (aw - ab) - c_min * (aw + ab + 2.0 * dark)));
        c3.push((s_c, 1.0));
        prob.add_constraint(&c3, ComparisonOp::Ge, 0.0);

        let sat: Vec<f64> = (0..m)
            .map(|j| model.d_white_rate[r][j] + model.s_rate[r][j])
            .collect();
        let mut c4 = acc_coeff(&sat);
        c4.push((v_texp, aw + dark));
        c4.push((s_q, -1.0));
        prob.add_constraint(&c4, ComparisonOp::Le, q_max);
    }

    if let Ok(SolveOutcome::Solution(sol)) = prob.solve() {
        let t_exp = sol[v_texp].clamp(exp_lo, exp_hi);
        let drives = if uniform_only {
            let w = (sol[u_vars[0]] / t_exp.max(1e-6)).clamp(0.0, 1.0);
            vec![w; m]
        } else {
            u_vars
                .iter()
                .map(|&u| (sol[u] / t_exp.max(1e-6)).clamp(0.0, 1.0))
                .collect()
        };
        (drives, t_exp)
    } else {
        (vec![0.5; m], exp_lo)
    }
}

/// Solve coupled multi-shot LP for `k_shots` shots on one pose's rows given `shot_of_row`.
#[allow(clippy::too_many_arguments)]
fn solve_multishot_lp(
    model: &LinearResponseModel,
    pose_rows: &[usize],
    shot_of_row: &[usize],
    k_shots: usize,
    constraints: &ControlConstraints,
    max_seq_energy_j: f64,
    max_seq_time_ms: f64,
    settle_time_ms: f64,
) -> Option<Vec<(Vec<f64>, f64)>> {
    let m = model.n_channels();
    if m == 0 || pose_rows.is_empty() || k_shots == 0 {
        return None;
    }
    let exp_lo = constraints.exposure_bounds_ms[0].max(0.02);
    let exp_hi = constraints.exposure_bounds_ms[1].max(exp_lo);
    let mut prob = Problem::new(OptimizationDirection::Minimize);

    let v_t = prob.add_var(1.0, (0.0, 1.0e9));
    let mut t_vars = Vec::with_capacity(k_shots);
    let mut u_vars = Vec::with_capacity(k_shots);

    for _ in 0..k_shots {
        let vt = prob.add_var(0.0, (exp_lo, exp_hi));
        let us: Vec<microlp::Variable> = (0..m)
            .map(|j| {
                let var = prob.add_var(
                    constraints.power_penalty_lambda * model.channel_elec_w_per_unit[j],
                    (0.0, exp_hi),
                );
                prob.add_constraint([(var, 1.0), (vt, -1.0)], ComparisonOp::Le, 0.0);
                var
            })
            .collect();

        let mut opt_row: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.channel_opt_w_per_unit[j]))
            .collect();
        opt_row.push((vt, -constraints.max_optical_power_w));
        prob.add_constraint(&opt_row, ComparisonOp::Le, 0.0);

        let mut elec_row: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.channel_elec_w_per_unit[j]))
            .collect();
        elec_row.push((vt, -constraints.max_electrical_power_w));
        prob.add_constraint(&elec_row, ComparisonOp::Le, 0.0);

        t_vars.push(vt);
        u_vars.push(us);
    }

    // Sequence time budget: sum_k t_exp_k <= max_seq_time_ms - k_shots * settle_time_ms
    let avail_exp_ms = (max_seq_time_ms - (k_shots as f64) * settle_time_ms).max(0.0);
    if avail_exp_ms < (k_shots as f64) * exp_lo - 1e-6 {
        return None;
    }
    let time_row: Vec<(microlp::Variable, f64)> = t_vars.iter().map(|&vt| (vt, 1.0)).collect();
    prob.add_constraint(&time_row, ComparisonOp::Le, avail_exp_ms);

    // Sequence energy budget: sum_k sum_j (p_elec_j * u_{k,j}) <= max_seq_energy_j * 1000 (mJ)
    let mut energy_row = Vec::with_capacity(k_shots * m);
    for us in &u_vars {
        for (j, &u) in us.iter().enumerate() {
            energy_row.push((u, model.channel_elec_w_per_unit[j]));
        }
    }
    prob.add_constraint(&energy_row, ComparisonOp::Le, max_seq_energy_j * 1000.0);

    let c_min = constraints.min_michelson_contrast.clamp(0.0, 0.95);
    let gamma = constraints.max_glare_ratio_gamma.max(0.0);

    for (idx, &r) in pose_rows.iter().enumerate() {
        let k = shot_of_row[idx].min(k_shots - 1);
        let us = &u_vars[k];
        let vt = t_vars[k];
        let fw = model.camera_full_well_e[r].max(1.0);
        let d_min = constraints.min_diffuse_well_fraction * fw;
        let q_max = constraints.max_well_fraction * fw;
        let aw = model.ambient_white_rate[r];
        let ab = model.ambient_black_rate[r];
        let dark = model.dark_rate[r];

        let mut c_epi: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.s_rate[r][j]))
            .collect();
        c_epi.push((v_t, -1.0));
        prob.add_constraint(&c_epi, ComparisonOp::Le, 0.0);

        let c_diff: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.d_white_rate[r][j]))
            .collect();
        prob.add_constraint(&c_diff, ComparisonOp::Ge, d_min);

        let c_gamma: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.s_rate[r][j] - gamma * model.d_white_rate[r][j]))
            .collect();
        prob.add_constraint(&c_gamma, ComparisonOp::Le, 0.0);

        let mut c_con: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| {
                let dw = model.d_white_rate[r][j];
                let db = model.d_black_rate[r][j];
                let sp = model.s_rate[r][j];
                (u, (dw - db) - c_min * (dw + db + 2.0 * sp))
            })
            .collect();
        c_con.push((vt, (aw - ab) - c_min * (aw + ab + 2.0 * dark)));
        prob.add_constraint(&c_con, ComparisonOp::Ge, 0.0);

        let mut c_sat: Vec<(microlp::Variable, f64)> = us
            .iter()
            .enumerate()
            .map(|(j, &u)| (u, model.d_white_rate[r][j] + model.s_rate[r][j]))
            .collect();
        c_sat.push((vt, aw + dark));
        prob.add_constraint(&c_sat, ComparisonOp::Le, q_max);
    }

    let SolveOutcome::Solution(sol) = prob.solve().ok()? else {
        return None;
    };
    let mut shots = Vec::with_capacity(k_shots);
    for k in 0..k_shots {
        let t_exp = sol[t_vars[k]].clamp(exp_lo, exp_hi);
        let drives: Vec<f64> = u_vars[k]
            .iter()
            .map(|&u| (sol[u] / t_exp.max(1e-6)).clamp(0.0, 1.0))
            .collect();
        shots.push((drives, t_exp));
    }
    Some(shots)
}

fn build_shot_command(
    design: &AnnularStationDesign,
    model: &LinearResponseModel,
    shot_index: usize,
    exposure_ms: f64,
    continuous: Vec<f64>,
    pwm_bits: Option<u8>,
) -> ShotCommand {
    let (quantized_drives, pwm_counts) = quantize_drives(design, model, &continuous, pwm_bits);
    let optical_power_w = quantized_drives
        .iter()
        .zip(model.channel_opt_w_per_unit.iter())
        .map(|(d, p)| d * p)
        .sum();
    let electrical_power_w = quantized_drives
        .iter()
        .zip(model.channel_elec_w_per_unit.iter())
        .map(|(d, p)| d * p)
        .sum();
    ShotCommand {
        shot_index,
        exposure_ms,
        continuous_drives: continuous,
        quantized_drives,
        pwm_counts,
        optical_power_w,
        electrical_power_w,
    }
}

/// Solve the constrained inner illumination control problem for `policy` over training rows and
/// evaluate on held-out validation rows.
pub fn solve_station_control(
    design: &AnnularStationDesign,
    model: &LinearResponseModel,
    policy: &ControlPolicy,
    constraints: &ControlConstraints,
    train_pose_indices: &[usize],
    heldout_pose_indices: &[usize],
    include_secondary_rigs: bool,
) -> Result<ControlSolution, CoreError> {
    let t0 = std::time::Instant::now();
    if model.n_rows() == 0 || model.n_channels() == 0 {
        return Err(CoreError::InvalidConfig(
            "linear response model has zero visible rows or channels".into(),
        ));
    }

    let filter_rows = |pose_set: &[usize]| -> Vec<usize> {
        model
            .rows
            .iter()
            .enumerate()
            .filter(|(_, r)| {
                (include_secondary_rigs || r.rig_priority == RigPriority::PrimaryHard)
                    && (pose_set.is_empty() || pose_set.contains(&r.pose_index))
            })
            .map(|(idx, _)| idx)
            .collect()
    };

    let train_rows = filter_rows(train_pose_indices);
    let val_rows = if heldout_pose_indices.is_empty() {
        train_rows.clone()
    } else {
        filter_rows(heldout_pose_indices)
    };
    if train_rows.is_empty() {
        return Err(CoreError::InvalidConfig(
            "no visible training rows match active rig/pose selection".into(),
        ));
    }

    let mut per_pose_commands = Vec::new();
    let mut adaptive_lookup_max_glare_ratio = None;

    let (train_validation, heldout_validation, continuous_feasible) = match policy {
        ControlPolicy::Uniform | ControlPolicy::Static => {
            let is_uniform = matches!(policy, ControlPolicy::Uniform);
            let (drives, t_exp, hard_ok) =
                match solve_joint_lp(model, &train_rows, constraints, is_uniform) {
                    Some((d, te)) => (d, te, true),
                    None => {
                        let (d, te) =
                            solve_elastic_fallback(model, &train_rows, constraints, is_uniform);
                        (d, te, false)
                    }
                };
            let cmd = build_shot_command(
                design,
                model,
                0,
                t_exp,
                drives.clone(),
                constraints.pwm_bits,
            );

            // Group unique pose IDs for reporting
            let mut seen = BTreeMap::<usize, String>::new();
            for &r in &train_rows {
                seen.entry(model.rows[r].pose_index)
                    .or_insert_with(|| model.rows[r].pose_id.clone());
            }
            for &r in &val_rows {
                seen.entry(model.rows[r].pose_index)
                    .or_insert_with(|| model.rows[r].pose_id.clone());
            }
            for (p_idx, p_id) in seen {
                per_pose_commands.push(PoseControlEntry {
                    pose_id: p_id,
                    pose_index: p_idx,
                    shots: vec![cmd.clone()],
                    row_shot_assignments: BTreeMap::new(),
                });
            }

            let empty_map = BTreeMap::new();
            let tv = validate_rows_against_constraints(
                model,
                &train_rows,
                &empty_map,
                (&cmd.quantized_drives, cmd.exposure_ms),
                constraints,
            );
            let hv = validate_rows_against_constraints(
                model,
                &val_rows,
                &empty_map,
                (&cmd.quantized_drives, cmd.exposure_ms),
                constraints,
            );
            (tv, hv, hard_ok)
        }
        ControlPolicy::Adaptive => {
            let mut by_pose_train: BTreeMap<usize, (String, Vec<usize>)> = BTreeMap::new();
            for &r in &train_rows {
                let row = &model.rows[r];
                by_pose_train
                    .entry(row.pose_index)
                    .or_insert_with(|| (row.pose_id.clone(), Vec::new()))
                    .1
                    .push(r);
            }
            let mut by_pose_val: BTreeMap<usize, (String, Vec<usize>)> = BTreeMap::new();
            for &r in &val_rows {
                let row = &model.rows[r];
                by_pose_val
                    .entry(row.pose_index)
                    .or_insert_with(|| (row.pose_id.clone(), Vec::new()))
                    .1
                    .push(r);
            }

            let mut hard_ok_all = true;
            let mut train_cmds: BTreeMap<usize, ShotCommand> = BTreeMap::new();
            let mut all_row_cmds: BTreeMap<usize, ShotCommand> = BTreeMap::new();

            for (p_idx, (p_id, rows)) in &by_pose_train {
                let (d, te, ok) = match solve_joint_lp(model, rows, constraints, false) {
                    Some((d, te)) => (d, te, true),
                    None => {
                        let (d, te) = solve_elastic_fallback(model, rows, constraints, false);
                        (d, te, false)
                    }
                };
                hard_ok_all &= ok;
                let cmd = build_shot_command(design, model, 0, te, d, constraints.pwm_bits);
                for &r in rows {
                    all_row_cmds.insert(r, cmd.clone());
                }
                train_cmds.insert(*p_idx, cmd.clone());
                per_pose_commands.push(PoseControlEntry {
                    pose_id: p_id.clone(),
                    pose_index: *p_idx,
                    shots: vec![cmd],
                    row_shot_assignments: BTreeMap::new(),
                });
            }

            // Held-out poses: re-solve (commanded pose) AND also check nearest-training-pose lookup
            let mut lookup_max_g = 0.0_f64;
            for (p_idx, (p_id, rows)) in &by_pose_val {
                // Nearest training pose lookup check
                if let Some((_, train_cmd)) = train_cmds
                    .iter()
                    .min_by_key(|&(&tp, _)| tp.abs_diff(*p_idx))
                {
                    let map_lk = BTreeMap::new();
                    let lv = validate_rows_against_constraints(
                        model,
                        rows,
                        &map_lk,
                        (&train_cmd.quantized_drives, train_cmd.exposure_ms),
                        constraints,
                    );
                    lookup_max_g = lookup_max_g.max(lv.worst_glare_ratio);
                }

                if let Some(existing) = train_cmds.get(p_idx) {
                    for &r in rows {
                        all_row_cmds.insert(r, existing.clone());
                    }
                    continue;
                }
                let (d, te, ok) = match solve_joint_lp(model, rows, constraints, false) {
                    Some((d, te)) => (d, te, true),
                    None => {
                        let (d, te) = solve_elastic_fallback(model, rows, constraints, false);
                        (d, te, false)
                    }
                };
                hard_ok_all &= ok;
                let cmd = build_shot_command(design, model, 0, te, d, constraints.pwm_bits);
                for &r in rows {
                    all_row_cmds.insert(r, cmd.clone());
                }
                per_pose_commands.push(PoseControlEntry {
                    pose_id: p_id.clone(),
                    pose_index: *p_idx,
                    shots: vec![cmd],
                    row_shot_assignments: BTreeMap::new(),
                });
            }
            adaptive_lookup_max_glare_ratio = Some(lookup_max_g);

            let train_map: BTreeMap<usize, (&[f64], f64)> = train_rows
                .iter()
                .map(|&r| {
                    let c = &all_row_cmds[&r];
                    (r, (c.quantized_drives.as_slice(), c.exposure_ms))
                })
                .collect();
            let val_map: BTreeMap<usize, (&[f64], f64)> = val_rows
                .iter()
                .map(|&r| {
                    let c = &all_row_cmds[&r];
                    (r, (c.quantized_drives.as_slice(), c.exposure_ms))
                })
                .collect();
            let fallback_cmd = per_pose_commands
                .first()
                .map(|p| {
                    (
                        p.shots[0].quantized_drives.as_slice(),
                        p.shots[0].exposure_ms,
                    )
                })
                .unwrap();

            let mut tv = validate_rows_against_constraints(
                model,
                &train_rows,
                &train_map,
                fallback_cmd,
                constraints,
            );
            let mut hv = validate_rows_against_constraints(
                model,
                &val_rows,
                &val_map,
                fallback_cmd,
                constraints,
            );
            // Aggregate worst/mean powers across per-pose commands
            let max_opt = per_pose_commands
                .iter()
                .map(|p| p.shots[0].optical_power_w)
                .fold(0.0_f64, f64::max);
            let max_elec = per_pose_commands
                .iter()
                .map(|p| p.shots[0].electrical_power_w)
                .fold(0.0_f64, f64::max);
            let mean_exp = per_pose_commands
                .iter()
                .map(|p| p.shots[0].exposure_ms)
                .sum::<f64>()
                / (per_pose_commands.len().max(1) as f64);
            tv.total_optical_power_w = max_opt;
            tv.total_electrical_power_w = max_elec;
            tv.total_capture_time_ms = mean_exp;
            tv.total_energy_j = max_elec * mean_exp * 1e-3;
            hv.total_optical_power_w = max_opt;
            hv.total_electrical_power_w = max_elec;
            hv.total_capture_time_ms = mean_exp;
            hv.total_energy_j = max_elec * mean_exp * 1e-3;
            (tv, hv, hard_ok_all)
        }
        ControlPolicy::SectorMask {
            margin_deg,
            min_on_fraction,
        } => {
            if design.family.sector_table_layout().is_none() {
                return Err(CoreError::InvalidConfig(format!(
                    "sector-mask control needs a flat sector table, design `{}` is `{}`",
                    design.id,
                    design.family.family_label()
                )));
            }
            let params = SectorMaskParams {
                margin_deg: *margin_deg,
                min_on_fraction: *min_on_fraction,
                outline_samples: 0,
            };
            let mut by_pose: BTreeMap<usize, (String, String, Vec<usize>)> = BTreeMap::new();
            for &r in train_rows.iter().chain(val_rows.iter()) {
                let row = &model.rows[r];
                let entry = by_pose
                    .entry(row.pose_index)
                    .or_insert_with(|| (row.rig_id.clone(), row.pose_id.clone(), Vec::new()));
                if !entry.2.contains(&r) {
                    entry.2.push(r);
                }
            }
            let mut all_row_cmds: BTreeMap<usize, ShotCommand> = BTreeMap::new();
            for (p_idx, (rig_id, p_id, rows)) in &by_pose {
                let frame = model.pose_frame(rig_id, *p_idx).ok_or_else(|| {
                    CoreError::NotFound(format!(
                        "pose geometry of {rig_id}/{p_idx}: rebuild the transport"
                    ))
                })?;
                let mask =
                    geometric_channel_mask(design, frame, MaskTarget::default().grid, &params)?;
                let (drives, t) = binary_mask_shot(model, rows, &mask, constraints);
                let cmd = build_shot_command(design, model, 0, t, drives, constraints.pwm_bits);
                for &r in rows {
                    all_row_cmds.insert(r, cmd.clone());
                }
                per_pose_commands.push(PoseControlEntry {
                    pose_id: p_id.clone(),
                    pose_index: *p_idx,
                    shots: vec![cmd],
                    row_shot_assignments: BTreeMap::new(),
                });
            }
            let cmd_map = |rows: &[usize]| -> BTreeMap<usize, (&[f64], f64)> {
                rows.iter()
                    .map(|&r| {
                        let c = &all_row_cmds[&r];
                        (r, (c.quantized_drives.as_slice(), c.exposure_ms))
                    })
                    .collect()
            };
            let fallback = &per_pose_commands[0].shots[0];
            let fallback_cmd = (fallback.quantized_drives.as_slice(), fallback.exposure_ms);
            let mut tv = validate_rows_against_constraints(
                model,
                &train_rows,
                &cmd_map(&train_rows),
                fallback_cmd,
                constraints,
            );
            let mut hv = validate_rows_against_constraints(
                model,
                &val_rows,
                &cmd_map(&val_rows),
                fallback_cmd,
                constraints,
            );
            let shots = per_pose_commands.iter().map(|p| &p.shots[0]);
            let max_opt = shots.clone().map(|s| s.optical_power_w).fold(0.0, f64::max);
            let max_elec = shots
                .clone()
                .map(|s| s.electrical_power_w)
                .fold(0.0, f64::max);
            let mean_exp =
                shots.map(|s| s.exposure_ms).sum::<f64>() / per_pose_commands.len() as f64;
            for summary in [&mut tv, &mut hv] {
                summary.total_optical_power_w = max_opt;
                summary.total_electrical_power_w = max_elec;
                summary.total_capture_time_ms = mean_exp;
                summary.total_energy_j = max_elec * mean_exp * 1e-3;
            }
            let feasible = tv.feasible;
            (tv, hv, feasible)
        }
        ControlPolicy::MultiShot {
            max_shots,
            max_sequence_energy_j,
            max_sequence_time_ms,
            settle_time_ms,
        } => {
            let k_shots = (*max_shots).clamp(2, 4);
            let mut by_pose: BTreeMap<usize, (String, Vec<usize>)> = BTreeMap::new();
            for &r in train_rows.iter().chain(val_rows.iter()) {
                let row = &model.rows[r];
                by_pose
                    .entry(row.pose_index)
                    .or_insert_with(|| (row.pose_id.clone(), Vec::new()))
                    .1
                    .push(r);
            }

            let mut hard_ok_all = true;
            let mut all_row_cmds: BTreeMap<usize, ShotCommand> = BTreeMap::new();
            let mut max_seq_time = 0.0_f64;
            let mut max_seq_energy = 0.0_f64;
            let mut max_shot_opt = 0.0_f64;
            let mut max_shot_elec = 0.0_f64;

            for (p_idx, (p_id, rows)) in &by_pose {
                // Initialize shot assignment by each row's peak-glare channel index modulo k_shots
                let mut shot_of_row: Vec<usize> = rows
                    .iter()
                    .map(|&r| {
                        let worst_ch = model.s_rate[r]
                            .iter()
                            .enumerate()
                            .max_by(|a, b| a.1.total_cmp(b.1))
                            .map_or(0, |(idx, _)| idx);
                        worst_ch % k_shots
                    })
                    .collect();

                let mut best_shots: Option<Vec<(Vec<f64>, f64)>> = None;
                for _iter in 0..4 {
                    if let Some(shots) = solve_multishot_lp(
                        model,
                        rows,
                        &shot_of_row,
                        k_shots,
                        constraints,
                        *max_sequence_energy_j,
                        *max_sequence_time_ms,
                        *settle_time_ms,
                    ) {
                        // Reassign each row to whichever shot gives minimum glare while keeping positive diffuse
                        let mut changed = false;
                        for (idx, &r) in rows.iter().enumerate() {
                            let mut best_k = shot_of_row[idx];
                            let mut best_score = f64::INFINITY;
                            for (k, (d_k, t_k)) in shots.iter().enumerate() {
                                let (dw, _, sp, _, _) = model.eval_row_electrons(r, d_k, *t_k);
                                let fw = model.camera_full_well_e[r].max(1.0);
                                if dw >= constraints.min_diffuse_well_fraction * fw * 0.95
                                    && sp < best_score
                                {
                                    best_score = sp;
                                    best_k = k;
                                }
                            }
                            if best_k != shot_of_row[idx] {
                                shot_of_row[idx] = best_k;
                                changed = true;
                            }
                        }
                        best_shots = Some(shots);
                        if !changed {
                            break;
                        }
                    } else {
                        break;
                    }
                }

                let raw_shots = match best_shots {
                    Some(s) => s,
                    None => {
                        hard_ok_all = false;
                        let (d, te) = solve_elastic_fallback(model, rows, constraints, false);
                        (0..k_shots).map(|_| (d.clone(), te)).collect()
                    }
                };

                let shot_cmds: Vec<ShotCommand> = raw_shots
                    .into_iter()
                    .enumerate()
                    .map(|(k, (d, te))| {
                        build_shot_command(design, model, k, te, d, constraints.pwm_bits)
                    })
                    .collect();

                let seq_time: f64 = shot_cmds.iter().map(|s| s.exposure_ms).sum::<f64>()
                    + (shot_cmds.len() as f64) * (*settle_time_ms);
                let seq_energy: f64 = shot_cmds
                    .iter()
                    .map(|s| s.electrical_power_w * s.exposure_ms * 1e-3)
                    .sum();
                max_seq_time = max_seq_time.max(seq_time);
                max_seq_energy = max_seq_energy.max(seq_energy);
                for sc in &shot_cmds {
                    max_shot_opt = max_shot_opt.max(sc.optical_power_w);
                    max_shot_elec = max_shot_elec.max(sc.electrical_power_w);
                }

                let mut assign_map = BTreeMap::new();
                for (idx, &r) in rows.iter().enumerate() {
                    let k = shot_of_row[idx].min(shot_cmds.len() - 1);
                    assign_map.insert(r, k);
                    all_row_cmds.insert(r, shot_cmds[k].clone());
                }

                per_pose_commands.push(PoseControlEntry {
                    pose_id: p_id.clone(),
                    pose_index: *p_idx,
                    shots: shot_cmds,
                    row_shot_assignments: assign_map,
                });
            }

            let train_map: BTreeMap<usize, (&[f64], f64)> = train_rows
                .iter()
                .map(|&r| {
                    let c = &all_row_cmds[&r];
                    (r, (c.quantized_drives.as_slice(), c.exposure_ms))
                })
                .collect();
            let val_map: BTreeMap<usize, (&[f64], f64)> = val_rows
                .iter()
                .map(|&r| {
                    let c = &all_row_cmds[&r];
                    (r, (c.quantized_drives.as_slice(), c.exposure_ms))
                })
                .collect();
            let fallback_cmd = per_pose_commands
                .first()
                .map(|p| {
                    (
                        p.shots[0].quantized_drives.as_slice(),
                        p.shots[0].exposure_ms,
                    )
                })
                .unwrap();

            let mut tv = validate_rows_against_constraints(
                model,
                &train_rows,
                &train_map,
                fallback_cmd,
                constraints,
            );
            let mut hv = validate_rows_against_constraints(
                model,
                &val_rows,
                &val_map,
                fallback_cmd,
                constraints,
            );

            for summary in [&mut tv, &mut hv] {
                summary.total_optical_power_w = max_shot_opt;
                summary.total_electrical_power_w = max_shot_elec;
                summary.total_capture_time_ms = max_seq_time;
                summary.total_energy_j = max_seq_energy;
                if max_seq_time > *max_sequence_time_ms + 1e-3 {
                    summary.feasible = false;
                    summary.violations.push(RowConstraintViolation {
                        rig_id: "station".into(),
                        pose_id: "sequence".into(),
                        pose_index: 0,
                        camera_id: "all".into(),
                        sample_index: 0,
                        constraint_kind: "max_sequence_time_ms".into(),
                        slack_value: max_seq_time - *max_sequence_time_ms,
                    });
                }
                if max_seq_energy > *max_sequence_energy_j + 1e-4 {
                    summary.feasible = false;
                    summary.violations.push(RowConstraintViolation {
                        rig_id: "station".into(),
                        pose_id: "sequence".into(),
                        pose_index: 0,
                        camera_id: "all".into(),
                        sample_index: 0,
                        constraint_kind: "max_sequence_energy_j".into(),
                        slack_value: max_seq_energy - *max_sequence_energy_j,
                    });
                }
            }
            (tv, hv, hard_ok_all)
        }
    };

    let quantized_feasible = train_validation.feasible && heldout_validation.feasible;
    Ok(ControlSolution {
        policy: policy.clone(),
        feasible: continuous_feasible && train_validation.feasible,
        quantized_feasible,
        channel_ids: model.channel_ids.clone(),
        per_pose_commands,
        train_validation,
        heldout_validation,
        adaptive_lookup_max_glare_ratio,
        solve_time_ms: t0.elapsed().as_millis() as u64,
    })
}
