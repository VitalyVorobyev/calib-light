//! Smoke test of the study detector verification on a tiny study.

use calib_light_core::{
    CandidateSet, PoseSamplerSpec, QuadratureSpec, StationStudySpec, StudyTargetVariant,
    WorkVolumeShape,
};
use calib_light_eval::{StudyDetectorSelection, verify_study_poses};

#[test]
fn verification_renders_every_selected_view_deterministically() {
    let mut spec = StationStudySpec {
        volume: WorkVolumeShape::Cylinder {
            radius_m: 0.15,
            z_min_m: 0.05,
            z_max_m: 0.30,
        },
        sampler: PoseSamplerSpec {
            z_levels_m: vec![0.30],
            tilt_levels_deg: vec![0.0],
            tilt_azimuths_deg: vec![0.0],
            lateral_offset_fractions: vec![0.0],
            lateral_offset_directions_deg: vec![0.0],
            ..PoseSamplerSpec::default()
        },
        targets: vec![StudyTargetVariant::ringgrid(525.0)],
        quadrature: QuadratureSpec::coarse(),
        ..StationStudySpec::default()
    };
    spec.generic_sensor
        .as_mut()
        .expect("generic sensor")
        .pupils_per_ring = 1;
    spec.candidates = spec
        .build_candidates(CandidateSet::Nominal)
        .expect("candidates");
    let selection = StudyDetectorSelection {
        candidates: vec!["T1_table_n8_m1_o350".into()],
        policies: vec!["all_on".into(), "geo_m15".into()],
        z_levels_m: vec![0.30],
        tilts_deg: vec![0.0],
        noise_trials: 1,
        supersample: 1,
        ..StudyDetectorSelection::default()
    };
    let report = verify_study_poses(&spec, &selection).expect("verification");
    // Two policies per camera that sees the target.
    assert!(!report.observations.is_empty());
    assert_eq!(report.observations.len() % 2, 0);
    assert!(report.observations.iter().all(|o| o.expected > 0));
    assert!(
        report.observations.iter().any(|o| o.completeness > 0.5),
        "{:?}",
        report
            .observations
            .iter()
            .map(|o| (
                o.camera_id.as_str(),
                o.policy.as_str(),
                o.completeness,
                o.rms_px
            ))
            .collect::<Vec<_>>()
    );
    // The clean reference render of every view is detected too, and every observation is
    // classified against it.
    assert!(
        report
            .observations
            .iter()
            .all(|o| o.reference_completeness > 0.5 && o.outcome == selection.classes.classify(o))
    );
    assert_eq!(report.relations.len(), 5);
    let again = verify_study_poses(&spec, &selection).expect("verification");
    assert_eq!(again.observations, report.observations);
}
