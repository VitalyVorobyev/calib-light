//! A searched cell as a station document (version 2: the station's own emitters empty, the
//! lights in `cell`).

use super::document::CellDocument;
use crate::station_design::{
    DisplayPanel, STATION_DOCUMENT_VERSION, StationDesign, StationDocument, StationFamily,
    StationFrame, StationPower,
};
use crate::units::{SpectralCurve, Tagged};

/// `cell` as a station document named `id`, with `assumptions`.
pub fn cell_station_document(
    cell: &CellDocument,
    id: &str,
    assumptions: Vec<String>,
) -> StationDocument {
    let wpe = cell.wall_plug_efficiency;
    StationDocument {
        version: STATION_DOCUMENT_VERSION,
        frame: StationFrame::default(),
        station: StationDesign {
            id: id.into(),
            name: format!("cell search: {id}"),
            family: StationFamily::IndirectReflector,
            wavelength_nm: cell.wavelength_nm,
            emitters: Vec::new(),
            drive: 1.0,
            polarizers: None,
            wall_plug_efficiency: Tagged::assumed(
                SpectralCurve::from_points(vec![[cell.wavelength_nm, wpe]]),
                Some("the cell document's wall-plug efficiency".into()),
            ),
        },
        power: StationPower {
            emitted_flux_w: cell.radiant_power_w(),
            led_optical_power_w: cell
                .lights
                .iter()
                .map(|l| l.power_w / l.optical_efficiency.max(1e-9))
                .sum(),
            electrical_power_w: cell.electrical_power_w(),
            emitting_area_m2: 0.0,
        },
        annulus_lights: None,
        panel: DisplayPanel::inkpad_lite_nominal(),
        rigs: Vec::new(),
        exposures: Vec::new(),
        pose_levels: Vec::new(),
        assumptions,
        cell: Some(cell.clone()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cell_document_round_trips_through_a_station_document() {
        let cell = CellDocument::empty("probe");
        let doc = cell_station_document(&cell, "probe", vec!["test".into()]);
        let text = serde_json::to_string(&doc).unwrap();
        let back: StationDocument = serde_json::from_str(&text).unwrap();
        assert_eq!(back.version, 2);
        assert_eq!(back.cell, Some(cell));
    }
}
