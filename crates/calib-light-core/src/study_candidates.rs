//! Candidate station designs of the volume study.
//!
//! Groups (see the study brief): `T0` single-channel flat table; `T1` sectorized flat tables;
//! `T2` sectorized tables with equal-radiance ring trims; `H1` table plus an inward-tilted rim
//! beyond the target's reach; `R1` bowl with side wall and `R2` annular cone, each as the earlier
//! study's finalist envelope (`a`) and re-fitted under the mechanical gate (`b`); `X` the direct
//! LED ring reference; `P` a cross-polarised flat table and `F` flat tables with a low-z fill ring
//! of inward-aimed LEDs; `REC` the recommended station. All designs live in the station frame (`MountFrame::World`), and their
//! LED wavelength is a placeholder replaced per target variant by the study driver.

use serde::{Deserialize, Serialize};

use crate::annular_geom::{
    AnnularLedArray, AnnularStationDesign, BaffleLipSpec, FillRingSpec, LedBankSpec,
    QuadratureSpec, ReflectorMaterial, StationCandidateFamily, TransportMode,
};
use crate::polarizer::CrossPolarizerSpec;
use crate::sector_mask::SectorMaskParams;
use crate::source::{MountFrame, PolarizationState};
use crate::study_kpi::StudyPolicy;
use crate::study_volume::{MechanicalStatus, StationHeightProfile, StudyPose, mechanical_gate};
use crate::units::Tagged;

/// Inner radius (m) of every study table: clears the 120 mm sensor head with 5 mm margin.
pub const TABLE_INNER_RADIUS_M: f64 = 0.125;

/// One design under study and the policies evaluated on it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudyCandidate {
    pub id: String,
    /// Candidate group (`T0`, `T1`, `T2`, `H1`, `R1a`, `R1b`, `R2a`, `R2b`, `X`, or free text).
    #[serde(default)]
    pub group: String,
    pub design: AnnularStationDesign,
    pub policies: Vec<StudyPolicy>,
}

/// Predefined candidate sets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CandidateSet {
    /// One representative per group (fast).
    Nominal,
    /// Full `T1` / `T2` grid plus the references.
    Sweep,
    /// Union of both (deduplicated by id).
    All,
    /// Nominal plus the cross-polarised (`P`) and low-z fill (`F`) candidates.
    Extended,
}

/// Mechanical context the builders need: the poses of every target variant with the outline
/// swept by its front face, and the required clearance.
pub struct GateContext<'a> {
    pub targets: Vec<(&'a [StudyPose], [f64; 2])>,
    pub clearance_m: f64,
}

impl GateContext<'_> {
    /// Whether `design` keeps every pose of every target clear of its structure.
    pub fn is_clear(&self, design: &AnnularStationDesign) -> bool {
        let profile = StationHeightProfile::from_design(design);
        self.targets.iter().all(|(poses, outline)| {
            mechanical_gate(&profile, poses, *outline, self.clearance_m).status
                == MechanicalStatus::Clear
        })
    }

    /// Largest radius (m) any swept target point reaches.
    pub fn reach_radius_m(&self) -> f64 {
        let mut reach = 0.0_f64;
        for (poses, outline) in &self.targets {
            for pose in *poses {
                let iso = pose.station_se3_target.to_isometry();
                for (fx, fy) in [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)] {
                    let p = iso * nalgebra::Point3::new(fx * outline[0], fy * outline[1], 0.0);
                    reach = reach.max(p.x.hypot(p.y));
                }
            }
        }
        reach
    }
}

/// Mask margins (deg) of the geometric sweep and of the balanced policies' ladder.
pub const MASK_MARGINS_DEG: [f64; 4] = [5.0, 10.0, 15.0, 20.0];

/// Policies of a flat-table candidate: all-ON, geometric masks at `margins_deg`, oracle.
fn table_policies(margins_deg: &[f64], max_gdr: f64) -> Vec<StudyPolicy> {
    std::iter::once(StudyPolicy::AllOn)
        .chain(margins_deg.iter().map(|&margin_deg| {
            StudyPolicy::GeometricMask(SectorMaskParams {
                margin_deg,
                ..SectorMaskParams::default()
            })
        }))
        .chain(std::iter::once(oracle_policy(max_gdr)))
        .collect()
}

/// Severity-balanced policies over the [`MASK_MARGINS_DEG`] ladder: balanced, balanced with
/// greedy refinement and the per-camera upper bound.
fn balanced_policies() -> Vec<StudyPolicy> {
    let min_on_fraction = SectorMaskParams::default().min_on_fraction;
    vec![
        StudyPolicy::BalancedMask {
            margins_deg: MASK_MARGINS_DEG.to_vec(),
            refine: false,
            min_on_fraction,
        },
        StudyPolicy::BalancedMask {
            margins_deg: MASK_MARGINS_DEG.to_vec(),
            refine: true,
            min_on_fraction,
        },
        StudyPolicy::PerCameraMask {
            margins_deg: MASK_MARGINS_DEG.to_vec(),
            min_on_fraction,
        },
    ]
}

/// Nominal table policies: the margin sweep, the oracle and the balanced policies.
fn nominal_table_policies(max_gdr: f64) -> Vec<StudyPolicy> {
    let mut out = table_policies(&MASK_MARGINS_DEG, max_gdr);
    out.extend(balanced_policies());
    out
}

/// Inner fill ring of a study table: `n_leds` LEDs at `r = 122.5 mm`, `z = 4 mm` (just outside
/// the 120 mm sensor head, inside the table's inner edge), aimed inward at `aim_elevation_deg`
/// with a 60° FWHM, `optical_power_w` per LED in the study's unit-power convention.
pub fn study_fill_ring(
    n_leds: usize,
    aim_elevation_deg: f64,
    optical_power_w: f64,
) -> FillRingSpec {
    FillRingSpec {
        radius_m: 0.1225,
        z_m: 0.004,
        n_leds,
        aim_elevation_deg,
        fwhm_deg: 60.0,
        optical_power_w_per_led: Tagged::assumed(
            optical_power_w,
            Some("Study unit: fill power relative to the 1 W table channels".into()),
        ),
        electrical_efficiency: Tagged::assumed(0.30, None),
        emitter_radius_mm: 1.8,
    }
}

/// Low-z fill (`F`) and cross-polarised (`P`) candidates on the 16 × 3, 400 mm table.
fn extra_candidates(max_gdr: f64) -> Vec<StudyCandidate> {
    let base = || flat_table_candidate(16, 3, 0.40, false, None);
    let mut out = Vec::new();
    for (elevation, power) in [(20.0, 0.5), (35.0, 0.5), (35.0, 1.0)] {
        let mut design = base();
        if let StationCandidateFamily::FlatSectorTable { fill_ring, .. } = &mut design.family {
            *fill_ring = Some(study_fill_ring(16, elevation, power));
        }
        design.id = format!("{}_fill_e{elevation:.0}_p{:03.0}", design.id, power * 100.0);
        design.name = design.id.clone();
        let mut policies = vec![StudyPolicy::AllOn];
        policies.extend(balanced_policies());
        policies.push(oracle_policy(max_gdr));
        out.push(candidate("F", design, policies));
    }
    let mut design = base();
    design.cross_polarizer = Some(CrossPolarizerSpec::assumed_film_pair());
    design.id = format!("{}_xpol", design.id);
    design.name = design.id.clone();
    out.push(candidate("P", design, vec![StudyPolicy::AllOn]));
    out
}

fn oracle_policy(max_gdr: f64) -> StudyPolicy {
    StudyPolicy::OracleMask {
        max_gdr,
        min_on_fraction: SectorMaskParams::default().min_on_fraction,
    }
}

/// One LED bank of the study designs (placeholder wavelength, nominal 1 W optical per channel).
fn study_bank(bank_id: &str, radius_m: f64, z_m: f64, aim_elevation_deg: f64) -> LedBankSpec {
    LedBankSpec {
        bank_id: bank_id.into(),
        radius_m,
        z_m,
        aim_elevation_deg,
        aim_azimuth_offset_deg: 0.0,
        fwhm_deg: 45.0,
        wavelength_nm: 525.0,
        max_optical_power_w_per_led: Tagged::assumed(
            1.0,
            Some("Study unit: absolute level set by the power model".into()),
        ),
        electrical_efficiency_opt_per_elec: Tagged::assumed(0.30, None),
        emitter_radius_mm: 1.8,
        polarization: PolarizationState::Unpolarized,
        current_to_flux_lut: None,
    }
}

/// Station-frame design shell around `family` without baffle.
fn study_design(
    id: String,
    family: StationCandidateFamily,
    led_array: AnnularLedArray,
) -> AnnularStationDesign {
    AnnularStationDesign {
        name: id.clone(),
        id,
        mount: MountFrame::World,
        family,
        material: ReflectorMaterial::ptfe_spectralon(),
        baffle: BaffleLipSpec {
            enabled: false,
            ..BaffleLipSpec::default()
        },
        led_array,
        quadrature: QuadratureSpec::coarse(),
        transport_mode: TransportMode::PhysicalVisibility,
        ..AnnularStationDesign::default()
    }
}

/// Flat sector table with `n_sectors × n_rings` cells (equal-width rings), optional
/// equal-radiance ring trims and an optional rim `(tilt_deg, height_m)`.
pub fn flat_table_candidate(
    n_sectors: usize,
    n_rings: usize,
    outer_radius_m: f64,
    equal_radiance_trim: bool,
    rim: Option<(f64, f64)>,
) -> AnnularStationDesign {
    let ring_trim = if equal_radiance_trim {
        equal_radiance_trims(TABLE_INNER_RADIUS_M, outer_radius_m, n_rings)
    } else {
        Vec::new()
    };
    let (rim_tilt_deg, rim_height_m) = rim.unwrap_or((45.0, 0.0));
    let family = StationCandidateFamily::FlatSectorTable {
        inner_radius_m: TABLE_INNER_RADIUS_M,
        outer_radius_m,
        z_m: 0.0,
        n_sectors,
        n_rings,
        ring_split_radii_m: Vec::new(),
        rotate_rz_deg: 0.0,
        ring_trim,
        off_reflectance: 0.5,
        transmission: 0.78,
        rim_tilt_deg,
        rim_height_m,
        fill_ring: None,
    };
    let id = format!(
        "table_n{n_sectors}_m{n_rings}_o{:.0}{}{}",
        outer_radius_m * 1000.0,
        if equal_radiance_trim { "_trim" } else { "" },
        if rim.is_some() { "_rim" } else { "" }
    );
    let led_array = AnnularLedArray {
        n_sectors: n_sectors.clamp(2, 32),
        rotate_rz_deg: 0.0,
        banks: vec![study_bank("b0_table", 0.0, -0.01, 90.0)],
    };
    study_design(id, family, led_array)
}

/// Ring trims `∝` ring area (normalised to the largest) on equal-width rings, so that every cell
/// has the same radiance at equal drive.
fn equal_radiance_trims(inner_m: f64, outer_m: f64, n_rings: usize) -> Vec<f64> {
    let n = n_rings.max(1);
    let width = (outer_m - inner_m) / n as f64;
    let areas: Vec<f64> = (0..n)
        .map(|m| {
            let (r0, r1) = (inner_m + width * m as f64, inner_m + width * (m + 1) as f64);
            r1 * r1 - r0 * r0
        })
        .collect();
    let max = areas.iter().copied().fold(0.0, f64::max);
    areas.iter().map(|a| a / max).collect()
}

/// Earlier study's finalist envelope (`docs/annular_study_report.md` §4: bowl with side wall,
/// `r_in = 157 mm`, `r_out = 295 mm`, rise 75 mm, wall 39 mm, baffle top 71 mm) for a bowl
/// (`R1`) or, with the same envelope, an annular cone (`R2`; the report gives no cone parameters).
/// The two LED banks follow `station_optimize::decode_candidate_design`.
fn reference_reflector(bowl: bool, heights_scale: f64) -> AnnularStationDesign {
    let s = heights_scale;
    let (r_in, r_out) = (0.157, 0.295);
    let family = if bowl {
        StationCandidateFamily::BowlWithSideWall {
            inner_radius_m: r_in,
            outer_radius_m: r_out,
            base_z_m: 0.0,
            rise_m: 0.075 * s,
            exponent_p: 1.65,
            wall_height_m: 0.039 * s,
            wall_flare_deg: 10.0,
        }
    } else {
        StationCandidateFamily::AnnularCone {
            inner_radius_m: r_in,
            outer_radius_m: r_out,
            base_z_m: 0.0,
            rise_m: 0.075 * s,
        }
    };
    let (baffle_in, baffle_out) = (r_in - 0.010, r_in - 0.002);
    let led_r = baffle_out + 0.004;
    let led_array = AnnularLedArray {
        n_sectors: 8,
        rotate_rz_deg: 0.0,
        banks: vec![
            study_bank("b0_low", led_r, 0.030 * s, 18.0),
            study_bank("b1_high", led_r, 0.050 * s, 40.0),
        ],
    };
    let label = if bowl {
        "bowl_with_side_wall"
    } else {
        "annular_cone"
    };
    let mut design = study_design(format!("{label}_h{:.0}", 100.0 * s), family, led_array);
    design.material = if bowl {
        ReflectorMaterial::ptfe_spectralon()
    } else {
        ReflectorMaterial::bead_blasted_aluminum()
    };
    design.baffle = BaffleLipSpec {
        enabled: true,
        inner_radius_m: baffle_in,
        outer_radius_m: baffle_out,
        z_bottom_m: -0.008,
        z_top_m: 0.071 * s,
        overhang_inner_m: 0.0,
        reflectance: 0.03,
    };
    design.holder_radius_m = baffle_in - 0.004;
    design
}

/// Re-fit of a reference reflector under the gate: the largest common height scale `s ∈ [0, 1]`
/// (rise, wall, baffle top, LED heights; 30 bisection steps) for which every pose stays clear.
/// Returns `s = 0` (everything flat at `z = 0`) when nothing else clears.
fn refit_reference(bowl: bool, gate: &GateContext) -> AnnularStationDesign {
    if gate.is_clear(&reference_reflector(bowl, 1.0)) {
        return reference_reflector(bowl, 1.0);
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if gate.is_clear(&reference_reflector(bowl, mid)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    reference_reflector(bowl, lo)
}

/// Direct LED ring reference (`X`): 16 LEDs at `r = 160 mm`, `z = 10 mm`, aimed at `z = 200 mm`.
fn ring_reference() -> AnnularStationDesign {
    let led_array = AnnularLedArray {
        n_sectors: 16,
        rotate_rz_deg: 0.0,
        banks: vec![study_bank("b0_ring", 0.160, 0.010, 0.0)],
    };
    study_design(
        "direct_ring_r160".into(),
        StationCandidateFamily::DirectRingReference {
            radius_m: 0.160,
            z_m: 0.010,
            aim_z_m: 0.200,
        },
        led_array,
    )
}

fn candidate(
    group: &str,
    design: AnnularStationDesign,
    policies: Vec<StudyPolicy>,
) -> StudyCandidate {
    StudyCandidate {
        id: format!("{group}_{}", design.id),
        group: group.into(),
        design,
        policies,
    }
}

/// Reference (non-table) candidates `H1`, `R1a/b`, `R2a/b`, `X` and the single-channel `T0`.
fn reference_candidates(gate: &GateContext, max_gdr: f64) -> Vec<StudyCandidate> {
    let reach = gate.reach_radius_m();
    let rim_outer = 0.35_f64.max(reach + 0.02);
    let reflector_policies = vec![
        StudyPolicy::AllOn,
        oracle_policy(max_gdr),
        StudyPolicy::BalancedMask {
            margins_deg: Vec::new(),
            refine: true,
            min_on_fraction: SectorMaskParams::default().min_on_fraction,
        },
    ];
    vec![
        candidate(
            "T0",
            flat_table_candidate(1, 1, 0.35, false, None),
            vec![StudyPolicy::AllOn],
        ),
        candidate(
            "H1",
            flat_table_candidate(8, 2, rim_outer, false, Some((45.0, 0.06))),
            table_policies(&[15.0], max_gdr),
        ),
        candidate(
            "R1a",
            reference_reflector(true, 1.0),
            reflector_policies.clone(),
        ),
        candidate(
            "R1b",
            refit_reference(true, gate),
            reflector_policies.clone(),
        ),
        candidate(
            "R2a",
            reference_reflector(false, 1.0),
            reflector_policies.clone(),
        ),
        candidate(
            "R2b",
            refit_reference(false, gate),
            reflector_policies.clone(),
        ),
        candidate("X", ring_reference(), reflector_policies),
    ]
}

/// Build the candidates of `set`, in deterministic order; the recommended station
/// ([`crate::recommended_station`], id [`crate::RECOMMENDED_CANDIDATE_ID`]) comes first.
pub fn build_candidates(
    set: CandidateSet,
    gate: &GateContext,
    max_gdr: f64,
) -> Vec<StudyCandidate> {
    let nominal_tables = [(8, 1, 0.35), (12, 2, 0.35), (16, 3, 0.40)];
    let mut out: Vec<StudyCandidate> =
        vec![crate::recommended_station::recommended_station().candidate()];
    // The sweep grid contains the nominal tables (with fewer policies).
    if matches!(set, CandidateSet::Nominal | CandidateSet::Extended) {
        out.extend(nominal_tables.iter().map(|&(n, m, o)| {
            candidate(
                "T1",
                flat_table_candidate(n, m, o, false, None),
                nominal_table_policies(max_gdr),
            )
        }));
    }
    if matches!(set, CandidateSet::Sweep | CandidateSet::All) {
        for n in [6, 8, 12, 16] {
            for m in [1, 2, 3] {
                for o in [0.25, 0.30, 0.35, 0.40] {
                    let margins = [10.0, 15.0, 20.0];
                    out.push(candidate(
                        "T1",
                        flat_table_candidate(n, m, o, false, None),
                        table_policies(&margins, max_gdr),
                    ));
                    if m > 1 {
                        out.push(candidate(
                            "T2",
                            flat_table_candidate(n, m, o, true, None),
                            table_policies(&margins, max_gdr),
                        ));
                    }
                }
            }
        }
    }
    out.extend(reference_candidates(gate, max_gdr));
    if set == CandidateSet::Extended {
        out.extend(extra_candidates(max_gdr));
    }
    let mut seen = std::collections::BTreeSet::new();
    out.retain(|c| seen.insert(c.id.clone()));
    out
}
