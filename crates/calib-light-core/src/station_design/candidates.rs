//! The stations and panel variants the station-design study compares.

use super::design::{StationDesign, wire_grid_film};
use super::emitter::StationEmitter;
use super::panel::{CoverCoupling, CoverFinish, DisplayPanel};
use crate::polarizer::PolarizerFilm;

/// Inner radius (m) of a table around the rig: the six-camera head (pupils at 66 mm, lens
/// barrels, lasers) fits inside 90 mm; 125 mm is the volume study's value.
pub const HEAD_RADIUS_M: f64 = 0.090;

/// Static, all-on candidates at 405 nm, at unit drive. The first is the volume study's
/// recommendation (optically a single-channel table).
pub fn candidate_stations() -> Vec<StationDesign> {
    let table = StationDesign::diffuser_table;
    vec![
        // (a) flat diffuser tables: size, inner radius, height, edge softness.
        table(0.125, 0.350, 0.0, 0.0),
        table(0.125, 0.350, 0.0, 0.060),
        table(HEAD_RADIUS_M, 0.250, 0.0, 0.0),
        table(HEAD_RADIUS_M, 0.250, 0.0, 0.050),
        table(HEAD_RADIUS_M, 0.350, 0.0, 0.0),
        table(HEAD_RADIUS_M, 0.350, 0.0, 0.100),
        table(0.200, 0.350, 0.0, 0.0),
        table(0.125, 0.450, 0.0, 0.0),
        table(0.125, 0.350, -0.040, 0.0),
        // (b) indirect cone reflectors: the earlier finalist's envelope and a low one.
        StationDesign::indirect_cone(0.157, 0.295, 0.075),
        StationDesign::indirect_cone(0.157, 0.295, 0.025),
        // (c) direct LED rings.
        StationDesign::direct_ring(0.200, 24, 0.150, 60.0),
        StationDesign::direct_ring(0.300, 36, 0.150, 40.0),
        diffused_ring(0.200, 24, 0.150, 60.0, 0.008),
        // (d) crossed polarisers on a table and on a ring.
        table(0.125, 0.350, 0.0, 0.0).cross_polarized(wire_grid_film()),
        table(HEAD_RADIUS_M, 0.250, 0.0, 0.0).cross_polarized(wire_grid_film()),
        StationDesign::direct_ring(0.200, 24, 0.150, 60.0).cross_polarized(wire_grid_film()),
        // (e) a table with a low emitting wall, as much of a dome as clears the cameras' view.
        StationDesign::diffuser_canopy(0.125, 0.350, 0.100),
    ]
}

/// A direct ring whose LEDs sit behind opal windows of radius `window_radius`: the same beam
/// from a larger, dimmer source.
fn diffused_ring(
    radius: f64,
    n_leds: usize,
    aim_z: f64,
    fwhm_deg: f64,
    window_radius: f64,
) -> StationDesign {
    let mut station = StationDesign::direct_ring(radius, n_leds, aim_z, fwhm_deg);
    station
        .id
        .push_str(&format!("_w{:.0}", 2e3 * window_radius));
    station
        .name
        .push_str(&format!(", {:.0} mm opal windows", 2e3 * window_radius));
    for emitter in &mut station.emitters {
        if let StationEmitter::LedRing(ring) = emitter {
            ring.emitter_radius_m = window_radius;
        }
    }
    station
}

/// Wavelength and film variants of the finalists: the table at 525 nm, plain and with crossed
/// dichroic film, and dichroic film at 405 nm (where it polarises poorly).
pub fn wavelength_variants() -> Vec<StationDesign> {
    let table = || StationDesign::diffuser_table(HEAD_RADIUS_M, 0.250, 0.0, 0.0);
    let mut dichroic_405 = table().cross_polarized(PolarizerFilm::assumed_dichroic_film());
    dichroic_405.id.push_str("_dichroic");
    dichroic_405.name.push_str(" (dichroic film)");
    let mut dichroic_525 = table()
        .cross_polarized(PolarizerFilm::assumed_dichroic_film())
        .at_wavelength(525.0);
    dichroic_525.id.push_str("_dichroic");
    dichroic_525.name.push_str(" (dichroic film)");
    vec![table().at_wavelength(525.0), dichroic_405, dichroic_525]
}

/// The nominal panel and its sensitivity variants: `(label, panel)`.
pub fn panel_variants() -> Vec<(String, DisplayPanel)> {
    let panel = |label: &str, finish, coupling, white| {
        let mut p = DisplayPanel::inkpad_lite(finish, coupling, white);
        p.id = format!("{}_{label}", p.id);
        (label.to_string(), p)
    };
    let anti_glare = CoverFinish::AntiGlare {
        lobe_fwhm_deg: 15.0,
    };
    vec![
        panel("clear", CoverFinish::Clear, CoverCoupling::Bonded, 0.20),
        panel("anti_glare", anti_glare, CoverCoupling::Bonded, 0.20),
        panel(
            "clear_air_gap",
            CoverFinish::Clear,
            CoverCoupling::AirGap,
            0.20,
        ),
        panel(
            "clear_white15",
            CoverFinish::Clear,
            CoverCoupling::Bonded,
            0.15,
        ),
        panel(
            "clear_white25",
            CoverFinish::Clear,
            CoverCoupling::Bonded,
            0.25,
        ),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::StationFamily;

    #[test]
    fn candidates_have_unique_ids_and_cover_every_family() {
        let all: Vec<StationDesign> = candidate_stations()
            .into_iter()
            .chain(wavelength_variants())
            .collect();
        let mut ids: Vec<&str> = all.iter().map(|s| s.id.as_str()).collect();
        ids.sort_unstable();
        let n = ids.len();
        ids.dedup();
        assert_eq!(ids.len(), n);
        for family in [
            StationFamily::DiffuserTable,
            StationFamily::DiffuserCanopy,
            StationFamily::IndirectReflector,
            StationFamily::DirectRing,
        ] {
            assert!(all.iter().any(|s| s.family == family));
        }
        assert!(
            all.iter()
                .all(|s| s.drive == 1.0 && s.emitted_flux_w() > 0.0)
        );
        assert_eq!(panel_variants().len(), 5);
    }
}
