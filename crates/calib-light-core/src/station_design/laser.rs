//! Laser frames under a light that stays on: station background against the stripe.
//!
//! The rig's line lasers are imaged with a short exposure and a higher gain than the target
//! frames. With a constant station the background of a laser frame is the target frame's level
//! scaled by the exposure ratio, and the stripe adds the laser's own irradiance.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

/// A line laser and the frame that images it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LaserFrameSpec {
    /// Optical power (W) in the fan.
    pub power_w: f64,
    /// Full fan angle (deg) holding that power.
    pub fan_angle_deg: f64,
    /// Full width (m) of the line at the target, at half maximum.
    pub line_width_m: f64,
    /// Distance (m) from the laser to the target.
    pub distance_m: f64,
    pub exposure_ms: f64,
    /// Analogue gain of the laser frame relative to the target frame.
    pub gain: f64,
}

impl LaserFrameSpec {
    /// The laser frame of the six-camera rig: 90 µs at gain 4. Power, fan angle and line width
    /// are assumptions (a few-milliwatt 405 nm line module).
    pub fn assumed_405nm_line() -> Self {
        Self {
            power_w: 0.003,
            fan_angle_deg: 60.0,
            line_width_m: 0.0003,
            distance_m: 0.15,
            exposure_ms: 0.090,
            gain: 4.0,
        }
    }

    /// Peak irradiance (W m⁻²) of the stripe on a target facing the laser: a uniform fan of
    /// length `2 d tan(φ/2)` and a Gaussian profile across it (peak = power per length over
    /// `1.064 × FWHM`).
    pub fn peak_irradiance_w_m2(&self) -> f64 {
        let length = 2.0 * self.distance_m * (0.5 * self.fan_angle_deg).to_radians().tan();
        self.power_w / (length * 1.064 * self.line_width_m)
    }
}

/// Levels of a laser frame, in electrons, at the frame's exposure.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LaserFrameLevels {
    /// Stripe peak on white and on black ink.
    pub stripe_white_e: f64,
    pub stripe_black_e: f64,
    /// Station background on white ink (diffuse plus glare) and on black ink.
    pub background_white_e: f64,
    pub background_black_e: f64,
    /// Background step between white and black ink over the stripe's peak on white ink: the
    /// pattern printed into the stripe's baseline.
    pub pattern_to_stripe: f64,
    /// Fraction of the well (after the gain) that the background on white ink fills.
    pub background_well_fraction: f64,
}

/// Levels of the laser frame `laser` for a camera that collects `gain_e_per_ms` electrons per
/// unit radiance and millisecond at the stripe, on ink with the reflectance factors
/// `white_factor` and `black_factor` (`π L / E`), under a station that gives `station_white`,
/// `station_black` and `station_glare` electrons per millisecond there.
#[allow(clippy::too_many_arguments)]
pub fn laser_frame_levels(
    laser: &LaserFrameSpec,
    gain_e_per_ms: f64,
    white_factor: f64,
    black_factor: f64,
    station_white_e_per_ms: f64,
    station_black_e_per_ms: f64,
    station_glare_e_per_ms: f64,
    full_well_e: f64,
) -> LaserFrameLevels {
    let stripe = |factor: f64| {
        factor * laser.peak_irradiance_w_m2() / PI * gain_e_per_ms * laser.exposure_ms
    };
    let background_white_e = (station_white_e_per_ms + station_glare_e_per_ms) * laser.exposure_ms;
    let background_black_e = (station_black_e_per_ms + station_glare_e_per_ms) * laser.exposure_ms;
    let stripe_white_e = stripe(white_factor);
    LaserFrameLevels {
        stripe_white_e,
        stripe_black_e: stripe(black_factor),
        background_white_e,
        background_black_e,
        pattern_to_stripe: if stripe_white_e > 0.0 {
            (background_white_e - background_black_e) / stripe_white_e
        } else {
            f64::INFINITY
        },
        background_well_fraction: background_white_e * laser.gain / full_well_e.max(1.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stripe_irradiance_is_power_over_the_lit_strip() {
        let laser = LaserFrameSpec {
            power_w: 0.002,
            fan_angle_deg: 90.0,
            line_width_m: 0.0005,
            distance_m: 0.1,
            exposure_ms: 0.1,
            gain: 4.0,
        };
        // Fan length 0.2 m; 0.002 W / (0.2 m × 1.064 × 0.5 mm).
        assert!((laser.peak_irradiance_w_m2() - 0.002 / (0.2 * 1.064 * 0.0005)).abs() < 1e-9);
    }

    #[test]
    fn background_scales_with_the_exposure_ratio() {
        let laser = LaserFrameSpec::assumed_405nm_line();
        // A target frame of 10 ms that fills 20 000 e⁻ on white ink: 2000 e⁻/ms.
        let levels = laser_frame_levels(&laser, 1000.0, 0.09, 0.01, 2000.0, 220.0, 100.0, 30_000.0);
        assert!((levels.background_white_e - 2100.0 * 0.09).abs() < 1e-9);
        assert!((levels.background_black_e - 320.0 * 0.09).abs() < 1e-9);
        let stripe = 0.09 * laser.peak_irradiance_w_m2() / PI * 1000.0 * 0.09;
        assert!((levels.stripe_white_e - stripe).abs() < 1e-9);
        assert!((levels.pattern_to_stripe - 1780.0 * 0.09 / stripe).abs() < 1e-12);
        assert!((levels.background_well_fraction - 189.0 * 4.0 / 30_000.0).abs() < 1e-12);
    }
}
