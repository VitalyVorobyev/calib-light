//! The light station recommended by the volume study (`docs/volume_study_report.md`).
//!
//! A flat, flush light table in the station plane with an inner radius of 125 mm (clears the
//! 120 mm sensor head) and an outer radius of 350 mm. The baseline is a single electrical
//! behaviour: every cell ON at one common drive, with the LED load of each cell proportional to
//! its area (ring trims = ring-cell area / largest ring-cell area), so that all-ON is the plain,
//! uniform-radiance table. The table is nevertheless *wired* as 8 sectors × 3 rings (ring
//! boundaries at 211 and 275 mm, the split fractions of the sizing search's best finalist), so
//! that the per-pose `balanced` geometric mask can be switched on as insurance for low-scatter
//! E-Ink or unknown sensors close to the table (z ≈ 50 mm) without being required.

use serde::{Deserialize, Serialize};

use crate::annular_geom::AnnularStationDesign;
use crate::flat_table_search::FlatTableParams;
use crate::sector_mask::SectorMaskParams;
use crate::station_study::{StudyTargetVariant, nominal_targets};
use crate::study_candidates::{MASK_MARGINS_DEG, StudyCandidate, TABLE_INNER_RADIUS_M};
use crate::study_kpi::StudyPolicy;
use crate::study_volume::{PoseSamplerSpec, WorkVolumeShape};

/// Stable id of the recommended design and of its study candidate.
pub const RECOMMENDED_CANDIDATE_ID: &str = "recommended_table_8x3_r350";

/// Outer radius (m) of the recommended table.
pub const RECOMMENDED_OUTER_RADIUS_M: f64 = 0.350;

/// Interior ring boundaries (m) of the recommended table.
pub const RECOMMENDED_RING_SPLITS_M: [f64; 2] = [0.211, 0.275];

/// What a recommendation was sized for: the work volume, its pose sampler and the target
/// variants.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationSizedFor {
    pub volume: WorkVolumeShape,
    pub sampler: PoseSamplerSpec,
    pub targets: Vec<StudyTargetVariant>,
}

/// The recommended station: design, control policies and what it was sized for.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RecommendedStation {
    pub design: AnnularStationDesign,
    /// Policy the station is operated with by default (all cells ON).
    pub baseline_policy: StudyPolicy,
    /// Optional per-pose selective masking (single shot, geometric, implementable) for
    /// low-scatter targets or unknown sensors close to the table.
    pub optional_policy: StudyPolicy,
    /// Parameters of the geometric masks of the optional policy's margin ladder.
    pub mask_params: SectorMaskParams,
    pub sized_for: StationSizedFor,
}

/// Free parameters of the recommended table (8 × 3 cells, equal-radiance ring trims, no
/// rotation).
pub fn recommended_table_params() -> FlatTableParams {
    let span = RECOMMENDED_OUTER_RADIUS_M - TABLE_INNER_RADIUS_M;
    let edges = [
        TABLE_INNER_RADIUS_M,
        RECOMMENDED_RING_SPLITS_M[0],
        RECOMMENDED_RING_SPLITS_M[1],
        RECOMMENDED_OUTER_RADIUS_M,
    ];
    let areas: Vec<f64> = edges
        .windows(2)
        .map(|w| w[1] * w[1] - w[0] * w[0])
        .collect();
    let largest = areas.iter().copied().fold(0.0, f64::max);
    FlatTableParams {
        n_sectors: 8,
        n_rings: 3,
        outer_radius_m: RECOMMENDED_OUTER_RADIUS_M,
        inner_radius_m: TABLE_INNER_RADIUS_M,
        ring_split_fractions: RECOMMENDED_RING_SPLITS_M
            .iter()
            .map(|r| (r - TABLE_INNER_RADIUS_M) / span)
            .collect(),
        ring_trim: areas.iter().map(|a| a / largest).collect(),
        rotate_rz_deg: 0.0,
    }
}

/// Design of the recommended table (id [`RECOMMENDED_CANDIDATE_ID`]).
pub fn recommended_flat_table() -> AnnularStationDesign {
    let mut design = recommended_table_params().design();
    design.id = RECOMMENDED_CANDIDATE_ID.into();
    design.name = "Recommended flat table 8×3, r_out 350 mm".into();
    design
}

/// The recommended station, sized for the default work volume, pose sampler and nominal targets.
pub fn recommended_station() -> RecommendedStation {
    let mask_params = SectorMaskParams::default();
    RecommendedStation {
        design: recommended_flat_table(),
        baseline_policy: StudyPolicy::AllOn,
        optional_policy: StudyPolicy::BalancedMask {
            margins_deg: MASK_MARGINS_DEG.to_vec(),
            refine: false,
            min_on_fraction: mask_params.min_on_fraction,
        },
        mask_params,
        sized_for: StationSizedFor {
            volume: WorkVolumeShape::default(),
            sampler: PoseSamplerSpec::default(),
            targets: nominal_targets(),
        },
    }
}

impl RecommendedStation {
    /// Study candidate of the station (group `REC`): the baseline and optional policies and the
    /// refined `balanced_oracle` bound.
    pub fn candidate(&self) -> StudyCandidate {
        let bound = match &self.optional_policy {
            StudyPolicy::BalancedMask {
                margins_deg,
                min_on_fraction,
                ..
            } => Some(StudyPolicy::BalancedMask {
                margins_deg: margins_deg.clone(),
                refine: true,
                min_on_fraction: *min_on_fraction,
            }),
            _ => None,
        };
        StudyCandidate {
            id: self.design.id.clone(),
            group: "REC".into(),
            design: self.design.clone(),
            policies: [self.baseline_policy.clone(), self.optional_policy.clone()]
                .into_iter()
                .chain(bound)
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::annular_geom::StationCandidateFamily;

    #[test]
    fn recommended_table_is_the_wired_8x3_table() {
        let station = recommended_station();
        assert_eq!(station.design.id, RECOMMENDED_CANDIDATE_ID);
        let StationCandidateFamily::FlatSectorTable {
            inner_radius_m,
            outer_radius_m,
            n_sectors,
            n_rings,
            ring_split_radii_m,
            ring_trim,
            ..
        } = &station.design.family
        else {
            panic!("not a flat table");
        };
        assert_eq!((*n_sectors, *n_rings), (8, 3));
        assert!((inner_radius_m - 0.125).abs() < 1e-12);
        assert!((outer_radius_m - 0.350).abs() < 1e-12);
        for (a, b) in ring_split_radii_m.iter().zip(RECOMMENDED_RING_SPLITS_M) {
            assert!((a - b).abs() < 1e-12);
        }
        // Equal radiance: trim ∝ ring area (r² differences), largest ring = 1.
        let area = |a: f64, b: f64| b * b - a * a;
        let rings = [area(0.125, 0.211), area(0.211, 0.275), area(0.275, 0.350)];
        for (t, a) in ring_trim.iter().zip(rings) {
            assert!((t - a / rings[2]).abs() < 1e-12);
        }
        assert_eq!(station.baseline_policy, StudyPolicy::AllOn);
        let labels: Vec<String> = station
            .candidate()
            .policies
            .iter()
            .map(StudyPolicy::label)
            .collect();
        assert_eq!(labels, ["all_on", "balanced", "balanced_oracle"]);
        // Serializes and round-trips.
        let json = serde_json::to_string(&station).unwrap();
        let back: RecommendedStation = serde_json::from_str(&json).unwrap();
        assert_eq!(back, station);
    }
}
