//! Real linear polariser films and the crossed source / analyser pair of a station.
//!
//! The BRDF ([`crate::TargetMaterial::evaluate_brdf_with_source_angle`]) models ideal polarisers:
//! `M(s, c)` is the camera radiance per unit radiance of a source fully polarised along `s` seen
//! through an ideal analyser along `c` (the material's empirical factors: parallel `0.5` diffuse
//! and `parallel_pol_specular_factor`, crossed `cross_pol_diffuse_factor` and
//! `cross_pol_specular_factor`, i.e. per unit radiance of the polarised beam itself; with an
//! unpolarised camera the material uses `0.5`, the convention legacy polarised LED banks rely
//! on). A real film transmits a fraction `k_pass` of the light
//! polarised along its axis and `k_block = k_pass / ER` of the orthogonal light. With the source
//! film along `A` (`LinearVertical`) and the analyser along `B` (`LinearHorizontal`, crossed), the
//! camera signal per unit *unpolarised* source radiance is
//!
//! `½ [k₁ˢ (k₁ᶜ M(A,B) + k₂ᶜ M(A,A)) + k₂ˢ (k₁ᶜ M(B,B) + k₂ᶜ M(B,A))]`
//!
//! (unpolarised light splits evenly between `A` and `B`; the analyser passes `k₁ᶜ` of the `B` part
//! of the reflected light and `k₂ᶜ` of its `A` part).

use serde::{Deserialize, Serialize};

use crate::source::PolarizationState;
use crate::units::{SpectralCurve, Tagged};

/// Pass axis of the source film.
pub const SOURCE_FILM_AXIS: PolarizationState = PolarizationState::LinearVertical;
/// Pass axis of the camera analysers (crossed to the source film).
pub const ANALYZER_AXIS: PolarizationState = PolarizationState::LinearHorizontal;

/// Linear polariser film.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PolarizerFilm {
    /// Principal transmittance `k₁` along the pass axis versus wavelength (nm).
    pub pass_transmittance: Tagged<SpectralCurve>,
    /// Extinction ratio `k₁ / k₂` versus wavelength (nm).
    pub extinction_ratio: Tagged<SpectralCurve>,
}

impl PolarizerFilm {
    /// Conservative dichroic film: `k₁` 0.55 / 0.80 and extinction ratio 30 / 500 at
    /// 405 / 525 nm (film polarisers degrade strongly below ~420 nm). `Assumed`.
    pub fn assumed_dichroic_film() -> Self {
        Self {
            pass_transmittance: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.55], [525.0, 0.80]]),
                Some("Conservative dichroic film pass transmittance".into()),
            ),
            extinction_ratio: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 30.0], [525.0, 500.0]]),
                Some("Conservative dichroic film extinction ratio".into()),
            ),
        }
    }

    /// Principal transmittances `(k₁, k₂)` at `wavelength_nm`.
    pub fn principal_transmittances(&self, wavelength_nm: f64) -> (f64, f64) {
        let k1 = self
            .pass_transmittance
            .value
            .sample(wavelength_nm)
            .clamp(0.0, 1.0);
        let er = self.extinction_ratio.value.sample(wavelength_nm).max(1.0);
        (k1, k1 / er)
    }

    /// Transmittance `(k₁ + k₂) / 2` for unpolarised light.
    pub fn unpolarized_transmittance(&self, wavelength_nm: f64) -> f64 {
        let (k1, k2) = self.principal_transmittances(wavelength_nm);
        0.5 * (k1 + k2)
    }
}

/// Crossed polariser pair of a station: the source film covers every emitting surface patch and
/// every camera carries an analyser crossed to it. The cameras' own `polarizer` settings are not
/// used for designs with a cross polariser.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CrossPolarizerSpec {
    pub source_film: PolarizerFilm,
    pub analyzer_film: PolarizerFilm,
}

impl CrossPolarizerSpec {
    /// Source and analyser of [`PolarizerFilm::assumed_dichroic_film`].
    pub fn assumed_film_pair() -> Self {
        Self {
            source_film: PolarizerFilm::assumed_dichroic_film(),
            analyzer_film: PolarizerFilm::assumed_dichroic_film(),
        }
    }
}

/// Weighted ideal-polariser BRDF terms `(source state, camera state, weight)` whose sum is the
/// camera response of one source / analyser configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct PolarizationTerms {
    terms: [(PolarizationState, PolarizationState, f64); 4],
    len: usize,
}

impl PolarizationTerms {
    /// Ideal source state `source` seen through the ideal camera state `camera` (weight 1).
    pub(crate) fn ideal(source: PolarizationState, camera: PolarizationState) -> Self {
        let mut terms = [(source, camera, 0.0); 4];
        terms[0].2 = 1.0;
        Self { terms, len: 1 }
    }

    /// Surface patch light through the source film and the analyser of `pair` (see the module
    /// documentation), per unit unpolarised patch radiance.
    pub(crate) fn film_pair(pair: &CrossPolarizerSpec, wavelength_nm: f64) -> Self {
        let (k1s, k2s) = pair.source_film.principal_transmittances(wavelength_nm);
        let (k1c, k2c) = pair.analyzer_film.principal_transmittances(wavelength_nm);
        let (a, b) = (SOURCE_FILM_AXIS, ANALYZER_AXIS);
        Self {
            terms: [
                (a, b, 0.5 * k1s * k1c),
                (a, a, 0.5 * k1s * k2c),
                (b, b, 0.5 * k2s * k1c),
                (b, a, 0.5 * k2s * k2c),
            ],
            len: 4,
        }
    }

    /// Light of ideal state `source` (not covered by the source film) through the analyser of
    /// `pair`.
    pub(crate) fn analyzer_only(
        pair: &CrossPolarizerSpec,
        source: PolarizationState,
        wavelength_nm: f64,
    ) -> Self {
        let (k1c, k2c) = pair.analyzer_film.principal_transmittances(wavelength_nm);
        let mut terms = [(source, ANALYZER_AXIS, k1c); 4];
        terms[1] = (source, SOURCE_FILM_AXIS, k2c);
        Self { terms, len: 2 }
    }

    pub(crate) fn iter(
        &self,
    ) -> impl Iterator<Item = &(PolarizationState, PolarizationState, f64)> {
        self.terms[..self.len].iter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ideal_films_reduce_to_the_crossed_ideal_pair() {
        let ideal = PolarizerFilm {
            pass_transmittance: Tagged::assumed(SpectralCurve::constant(1.0), None),
            extinction_ratio: Tagged::assumed(SpectralCurve::constant(1e12), None),
        };
        let pair = CrossPolarizerSpec {
            source_film: ideal.clone(),
            analyzer_film: ideal,
        };
        let t = PolarizationTerms::film_pair(&pair, 525.0);
        let w: Vec<f64> = t.iter().map(|x| x.2).collect();
        assert!((w[0] - 0.5).abs() < 1e-12);
        assert!(w[1..].iter().all(|&x| x < 1e-11));
        let film = PolarizerFilm::assumed_dichroic_film();
        let (k1, k2) = film.principal_transmittances(405.0);
        assert!((k1 - 0.55).abs() < 1e-12 && (k1 / k2 - 30.0).abs() < 1e-9);
        assert!((film.unpolarized_transmittance(525.0) - 0.5 * (0.8 + 0.8 / 500.0)).abs() < 1e-12);
    }
}
