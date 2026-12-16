//! A static light station: emitters, wavelength, optional crossed polarisers and the power model.

use serde::{Deserialize, Serialize};

use super::emitter::{LedRingEmitter, RevolvedEmitter, StationEmitter};
use super::polarization::FilmPair;
use super::profile::{AzimuthSectors, RadialWindow};
use crate::polarizer::{CrossPolarizerSpec, PolarizerFilm};
use crate::units::{SpectralCurve, Tagged};

/// Family of a station, for the comparison tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StationFamily {
    /// Flat back-lit diffuser sheet in the table plane.
    DiffuserTable,
    /// Diffuser table with an emitting wall around the work volume (a partial dome).
    DiffuserCanopy,
    /// Hidden LEDs lighting a diffuse cone around the rig.
    IndirectReflector,
    /// Ring of LEDs aimed at the work volume.
    DirectRing,
}

/// A static, all-on light station in the station frame (`+Z` up, table plane `z = 0`, the rig's
/// pupil centroid at the origin looking up).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StationDesign {
    pub id: String,
    pub name: String,
    pub family: StationFamily,
    pub wavelength_nm: f64,
    pub emitters: Vec<StationEmitter>,
    /// Common drive: every emitter's radiance and power is multiplied by it.
    #[serde(default = "one")]
    pub drive: f64,
    /// Source film over every emitter (pass axis station `+X`) and a crossed analyser on every
    /// lens.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub polarizers: Option<CrossPolarizerSpec>,
    /// LED wall-plug efficiency (optical / electrical) versus wavelength (nm).
    pub wall_plug_efficiency: Tagged<SpectralCurve>,
}

fn one() -> f64 {
    1.0
}

/// Wire-grid polariser film: usable at 405 nm, where dichroic (iodine) film is not.
pub fn wire_grid_film() -> PolarizerFilm {
    PolarizerFilm {
        pass_transmittance: Tagged::assumed(
            SpectralCurve::from_points(vec![[405.0, 0.78], [525.0, 0.84]]),
            Some("Typical wire-grid film datasheet value; measure the purchased film".into()),
        ),
        extinction_ratio: Tagged::assumed(
            SpectralCurve::from_points(vec![[405.0, 300.0], [525.0, 1000.0]]),
            Some("Typical wire-grid film datasheet value; measure the purchased film".into()),
        ),
    }
}

impl StationDesign {
    fn new(id: &str, name: &str, family: StationFamily, emitters: Vec<StationEmitter>) -> Self {
        Self {
            id: id.into(),
            name: name.into(),
            family,
            wavelength_nm: 405.0,
            emitters,
            drive: 1.0,
            polarizers: None,
            wall_plug_efficiency: Tagged::assumed(
                SpectralCurve::from_points(vec![[405.0, 0.35], [525.0, 0.30]]),
                Some("Mid-power LED wall-plug efficiency, as in the volume study".into()),
            ),
        }
    }

    /// Flat diffuser annulus `r_in … r_out` at height `z` with raised-cosine edges of width
    /// `taper` (0 = hard edges).
    pub fn diffuser_table(r_in: f64, r_out: f64, z: f64, taper: f64) -> Self {
        let soft = if taper > 0.0 { "soft" } else { "hard" };
        let mut station = Self::diffuser_table_tapered(r_in, r_out, z, [taper, taper]);
        station.id = format!(
            "table_r{:.0}_{:.0}_z{:.0}_{soft}",
            r_in * 1e3,
            r_out * 1e3,
            z * 1e3
        );
        station.name = format!(
            "Diffuser table r {:.0}–{:.0} mm, {soft} edges",
            r_in * 1e3,
            r_out * 1e3
        );
        station
    }

    /// Flat diffuser annulus with raised-cosine edges of widths `taper` (inner, outer); the id
    /// names both widths.
    pub fn diffuser_table_tapered(r_in: f64, r_out: f64, z: f64, taper: [f64; 2]) -> Self {
        let id = format!(
            "table_r{:.0}_{:.0}_z{:.0}_soft{:.0}_{:.0}",
            r_in * 1e3,
            r_out * 1e3,
            z * 1e3,
            taper[0] * 1e3,
            taper[1] * 1e3
        );
        let name = format!(
            "Diffuser table r {:.0}–{:.0} mm, {:.0} mm inner and {:.0} mm outer roll-off",
            r_in * 1e3,
            r_out * 1e3,
            taper[0] * 1e3,
            taper[1] * 1e3
        );
        Self::new(
            &id,
            &name,
            StationFamily::DiffuserTable,
            vec![StationEmitter::Revolved(RevolvedEmitter {
                id: "table".into(),
                start_rz_m: [r_in, z],
                end_rz_m: [r_out, z],
                radiance_w_m2_sr: 1.0,
                edge_taper_m: taper,
                optical_efficiency: 0.5,
                radial_window: None,
                sectors: None,
            })],
        )
    }

    /// Bowl reflector: a diffuse surface of revolution rising as a parabola,
    /// `z = rise ((r − r_in) / (r_out − r_in))²`, lit evenly by hidden LEDs (uniform Lambertian,
    /// throughput 0.4 as the cone), cut into `segments` conical pieces that share one radial window
    /// with raised-cosine edges of width `taper`.
    pub fn bowl_reflector(r_in: f64, r_out: f64, rise: f64, taper: f64, segments: usize) -> Self {
        let n = segments.max(1);
        let rz = |i: usize| {
            let u = i as f64 / n as f64;
            [r_in + u * (r_out - r_in), rise * u * u]
        };
        let window = RadialWindow {
            r_m: [r_in, r_out],
            taper_m: [taper, taper],
        };
        let soft = if taper > 0.0 { "soft" } else { "hard" };
        Self::new(
            &format!(
                "bowl_r{:.0}_{:.0}_h{:.0}_{soft}",
                r_in * 1e3,
                r_out * 1e3,
                rise * 1e3
            ),
            &format!(
                "Bowl reflector r {:.0}–{:.0} mm, rising {:.0} mm (parabola), {soft} edges",
                r_in * 1e3,
                r_out * 1e3,
                rise * 1e3
            ),
            StationFamily::IndirectReflector,
            (0..n)
                .map(|i| {
                    StationEmitter::Revolved(RevolvedEmitter {
                        id: format!("bowl_{i}"),
                        start_rz_m: rz(i),
                        end_rz_m: rz(i + 1),
                        radiance_w_m2_sr: 1.0,
                        edge_taper_m: [0.0, 0.0],
                        optical_efficiency: 0.4,
                        radial_window: Some(window),
                        sectors: None,
                    })
                })
                .collect(),
        )
    }

    /// The same station with a fixed sector pattern on every surface emitter.
    pub fn with_sectors(mut self, sectors: AzimuthSectors) -> Self {
        let edge = if sectors.edge_taper_deg > 0.0 {
            "soft"
        } else {
            "hard"
        };
        self.id.push_str(&format!(
            "_s{}_{}_{edge}",
            sectors.on.len(),
            sectors.label()
        ));
        self.name.push_str(&format!(
            ", {} of {} sectors on ({edge} sector edges)",
            sectors.on.iter().filter(|on| **on).count(),
            sectors.on.len()
        ));
        for emitter in &mut self.emitters {
            if let StationEmitter::Revolved(e) = emitter {
                e.sectors = Some(sectors.clone());
            }
        }
        self
    }

    /// Diffuser table plus an emitting cylindrical wall of height `wall_height` at its rim.
    pub fn diffuser_canopy(r_in: f64, r_out: f64, wall_height: f64) -> Self {
        let mut station = Self::diffuser_table(r_in, r_out, 0.0, 0.0);
        station.id = format!("canopy_r{:.0}_h{:.0}", r_out * 1e3, wall_height * 1e3);
        station.name = format!(
            "Diffuser table r {:.0}–{:.0} mm with a {:.0} mm emitting wall",
            r_in * 1e3,
            r_out * 1e3,
            wall_height * 1e3
        );
        station.family = StationFamily::DiffuserCanopy;
        station
            .emitters
            .push(StationEmitter::Revolved(RevolvedEmitter {
                id: "wall".into(),
                start_rz_m: [r_out, 0.0],
                end_rz_m: [r_out, wall_height],
                radiance_w_m2_sr: 1.0,
                edge_taper_m: [0.0, 0.0],
                optical_efficiency: 0.5,
                radial_window: None,
                sectors: None,
            }));
        station
    }

    /// Indirect reflector: a diffuse cone from `(r_in, 0)` to `(r_out, rise)` lit evenly by
    /// hidden LEDs (modelled as a uniform Lambertian surface; throughput 0.4).
    pub fn indirect_cone(r_in: f64, r_out: f64, rise: f64) -> Self {
        Self::new(
            &format!(
                "cone_r{:.0}_{:.0}_h{:.0}",
                r_in * 1e3,
                r_out * 1e3,
                rise * 1e3
            ),
            &format!(
                "Indirect cone reflector r {:.0}–{:.0} mm, rise {:.0} mm",
                r_in * 1e3,
                r_out * 1e3,
                rise * 1e3
            ),
            StationFamily::IndirectReflector,
            vec![StationEmitter::Revolved(RevolvedEmitter {
                id: "cone".into(),
                start_rz_m: [r_in, 0.0],
                end_rz_m: [r_out, rise],
                radiance_w_m2_sr: 1.0,
                edge_taper_m: [0.0, 0.0],
                optical_efficiency: 0.4,
                radial_window: None,
                sectors: None,
            })],
        )
    }

    /// Ring of `n_leds` LEDs at `radius`, in the table plane, aimed at the axis at `aim_z`.
    pub fn direct_ring(radius: f64, n_leds: usize, aim_z: f64, fwhm_deg: f64) -> Self {
        Self::new(
            &format!("ring_r{:.0}_n{n_leds}", radius * 1e3),
            &format!("Direct ring of {n_leds} LEDs at r {:.0} mm", radius * 1e3),
            StationFamily::DirectRing,
            vec![StationEmitter::LedRing(LedRingEmitter {
                id: "ring".into(),
                radius_m: radius,
                z_m: 0.0,
                n_leds,
                phase_deg: 180.0 / n_leds as f64,
                aim_elevation_deg: aim_z.atan2(radius).to_degrees(),
                fwhm_deg,
                optical_power_w_per_led: 1.0,
                emitter_radius_m: 0.0015,
            })],
        )
    }

    /// The same station with crossed polarisers of `film` on the light and on the lenses.
    pub fn cross_polarized(mut self, film: PolarizerFilm) -> Self {
        self.id.push_str("_xpol");
        self.name.push_str(", crossed polarisers");
        self.polarizers = Some(CrossPolarizerSpec {
            source_film: film.clone(),
            analyzer_film: film,
        });
        self
    }

    /// The same station at another wavelength.
    pub fn at_wavelength(mut self, wavelength_nm: f64) -> Self {
        if (wavelength_nm - self.wavelength_nm).abs() > 1e-9 {
            self.id.push_str(&format!("_{wavelength_nm:.0}"));
            self.name.push_str(&format!(", {wavelength_nm:.0} nm"));
            self.wavelength_nm = wavelength_nm;
        }
        self
    }

    /// Principal transmittances of the films at the station wavelength, if any.
    pub fn film_pair(&self) -> Option<FilmPair> {
        self.polarizers.as_ref().map(|p| FilmPair {
            source: p.source_film.principal_transmittances(self.wavelength_nm),
            analyzer: p.analyzer_film.principal_transmittances(self.wavelength_nm),
        })
    }

    /// Radiant flux (W) leaving the emitters at the current drive.
    pub fn emitted_flux_w(&self) -> f64 {
        self.drive
            * self
                .emitters
                .iter()
                .map(StationEmitter::emitted_flux_w)
                .sum::<f64>()
    }

    /// LED optical power (W) at the current drive.
    pub fn led_optical_power_w(&self) -> f64 {
        self.drive
            * self
                .emitters
                .iter()
                .map(StationEmitter::led_optical_power_w)
                .sum::<f64>()
    }

    /// Electrical power (W) at the current drive.
    pub fn electrical_power_w(&self) -> f64 {
        let eta = self
            .wall_plug_efficiency
            .value
            .sample(self.wavelength_nm)
            .clamp(0.01, 1.0);
        self.led_optical_power_w() / eta
    }

    /// Emitting area (m²) of the diffuser and reflector surfaces (LED rings excluded).
    pub fn emitting_area_m2(&self) -> f64 {
        self.emitters
            .iter()
            .map(|e| match e {
                StationEmitter::Revolved(r) => {
                    std::f64::consts::PI * (r.start_rz_m[0] + r.end_rz_m[0]) * r.meridian_length_m()
                }
                StationEmitter::LedRing(_) => 0.0,
            })
            .sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn table_power_follows_radiance_area_and_efficiencies() {
        let mut table = StationDesign::diffuser_table(0.125, 0.350, 0.0, 0.0);
        table.drive = 3.0;
        let area = PI * (0.35_f64.powi(2) - 0.125_f64.powi(2));
        assert!((table.emitting_area_m2() - area).abs() < 1e-12);
        assert!((table.emitted_flux_w() - 3.0 * PI * area).abs() < 1e-6);
        assert!((table.electrical_power_w() - 3.0 * PI * area / 0.5 / 0.35).abs() < 1e-5);
        let green = table.clone().at_wavelength(525.0);
        assert!(green.id.ends_with("_525"));
        assert!(
            (green.electrical_power_w() / table.electrical_power_w() - 0.35 / 0.30).abs() < 1e-9
        );
    }

    #[test]
    fn a_bowl_is_a_continuous_parabola_with_one_window() {
        let bowl = StationDesign::bowl_reflector(0.09, 0.35, 0.1, 0.1, 8);
        assert_eq!(bowl.id, "bowl_r90_350_h100_soft");
        assert_eq!(bowl.emitters.len(), 8);
        let segs: Vec<&RevolvedEmitter> = bowl
            .emitters
            .iter()
            .map(|e| match e {
                StationEmitter::Revolved(r) => r,
                StationEmitter::LedRing(_) => panic!("a surface"),
            })
            .collect();
        for w in segs.windows(2) {
            assert_eq!(w[0].end_rz_m, w[1].start_rz_m);
        }
        assert_eq!(segs[7].end_rz_m, [0.35, 0.1]);
        // The window is continuous across the joints: the radiance at the end of one segment
        // equals the start of the next.
        assert!((segs[0].taper(1.0) - segs[1].taper(0.0)).abs() < 1e-12);
        assert!(segs[0].taper(0.0) < 1e-12 && (segs[4].taper(0.0) - 1.0).abs() < 1e-12);
        // A hard sector pattern with a quarter of the table off keeps three quarters of the flux.
        let table = StationDesign::diffuser_table(0.09, 0.35, 0.0, 0.0);
        let mut on = vec![true; 16];
        on[..4].fill(false);
        let sectored = table.clone().with_sectors(AzimuthSectors {
            on,
            phase_deg: 0.0,
            edge_taper_deg: 0.0,
        });
        assert_eq!(sectored.id, "table_r90_350_z0_hard_s16_off_0_1_2_3_hard");
        assert!((sectored.emitted_flux_w() / table.emitted_flux_w() - 0.75).abs() < 1e-6);
        let asym = StationDesign::diffuser_table_tapered(0.15, 0.35, 0.0, [0.05, 0.1]);
        assert_eq!(asym.id, "table_r150_350_z0_soft50_100");
        let legacy = StationDesign::diffuser_table(0.09, 0.35, 0.0, 0.1);
        assert_eq!(legacy.id, "table_r90_350_z0_soft");
    }

    #[test]
    fn crossed_films_are_read_at_the_station_wavelength() {
        let station =
            StationDesign::direct_ring(0.2, 24, 0.15, 60.0).cross_polarized(wire_grid_film());
        let pair = station.film_pair().expect("films");
        assert!((pair.source.0 - 0.78).abs() < 1e-12);
        assert!((pair.source.1 - 0.78 / 300.0).abs() < 1e-12);
        assert!(station.id.ends_with("_xpol"));
        assert_eq!(station.emitted_flux_w(), 24.0);
        let json = serde_json::to_string(&station).unwrap();
        assert_eq!(
            serde_json::from_str::<StationDesign>(&json).unwrap(),
            station
        );
    }
}
