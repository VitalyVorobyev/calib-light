use serde::{Deserialize, Serialize};

/// Planck constant in J*s.
pub const PLANCK_H: f64 = 6.626_070_15e-34;
/// Speed of light in vacuum in m/s.
pub const SPEED_OF_LIGHT_C: f64 = 299_792_458.0;
/// `h * c` in J*nm for direct conversion `E_photon(nm) = HC_J_NM / lambda_nm`.
pub const HC_J_NM: f64 = PLANCK_H * SPEED_OF_LIGHT_C * 1.0e9;

/// Provenance of a physical parameter so measured data is kept distinct from assumptions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Provenance {
    /// Directly measured on hardware or imported from a real calibration run.
    Measured,
    /// Taken from a published component datasheet.
    Datasheet,
    /// Engineering estimate / placeholder prior to laboratory measurement.
    #[default]
    Assumed,
}

/// A physical parameter tagged with its provenance and an optional explanatory note.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Tagged<T> {
    pub value: T,
    #[serde(default)]
    pub provenance: Provenance,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl<T> Tagged<T> {
    /// Wrap a value with [`Provenance::Measured`].
    pub fn measured(value: T, note: impl Into<Option<String>>) -> Self {
        Self {
            value,
            provenance: Provenance::Measured,
            note: note.into(),
        }
    }

    /// Wrap a value with [`Provenance::Datasheet`].
    pub fn datasheet(value: T, note: impl Into<Option<String>>) -> Self {
        Self {
            value,
            provenance: Provenance::Datasheet,
            note: note.into(),
        }
    }

    /// Wrap a value with [`Provenance::Assumed`].
    pub fn assumed(value: T, note: impl Into<Option<String>>) -> Self {
        Self {
            value,
            provenance: Provenance::Assumed,
            note: note.into(),
        }
    }
}

/// Piecewise-linear spectral curve sampled over wavelength in nanometers (`nm`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SpectralCurve {
    /// Sorted `(wavelength_nm, value)` knots.
    pub points: Vec<[f64; 2]>,
}

impl SpectralCurve {
    /// Construct a wavelength-independent flat spectral curve.
    pub fn constant(value: f64) -> Self {
        Self {
            points: vec![[350.0, value], [1000.0, value]],
        }
    }

    /// Construct from `(wavelength_nm, value)` knots, sorting by wavelength.
    pub fn from_points(mut points: Vec<[f64; 2]>) -> Self {
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
        Self { points }
    }

    /// Evaluate the curve at `wavelength_nm` using linear interpolation and boundary clamping.
    pub fn sample(&self, wavelength_nm: f64) -> f64 {
        if self.points.is_empty() {
            return 0.0;
        }
        if self.points.len() == 1 || wavelength_nm <= self.points[0][0] {
            return self.points[0][1];
        }
        let last = self.points[self.points.len() - 1];
        if wavelength_nm >= last[0] {
            return last[1];
        }
        for win in self.points.windows(2) {
            let [x0, y0] = win[0];
            let [x1, y1] = win[1];
            if wavelength_nm <= x1 {
                let dx = x1 - x0;
                if dx <= 0.0 {
                    return y0;
                }
                let t = (wavelength_nm - x0) / dx;
                return y0 + t * (y1 - y0);
            }
        }
        last[1]
    }
}
