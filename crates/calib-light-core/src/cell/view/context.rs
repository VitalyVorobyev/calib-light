//! The light at a target point toward one camera: the direct and returned irradiance through
//! the print, the veil the cover mirrors, and their electrons and DN at the view's exposure.

use etendue_radiometry::{PrintTransfer, Readout, fresnel_reflectance, readout};
use nalgebra::{Isometry3, Point3, Vector3};

use super::PrintModel;
use crate::cell::solve::{SeenKind, SolvedCell};
use crate::photometry::CameraPhotometry;

/// Veil samples per footprint radius along each diameter ([`Context::veil_step`]).
const STEP_SAMPLES: u32 = 4;

/// A field `f` (its value `centre` at `(x, y)`) over the disc of `radius_m` there, sampled along
/// four diameters at [`STEP_SAMPLES`] points per radius: its steepest step (the largest change
/// between neighbouring samples) and its spread (largest minus smallest).
pub(super) fn footprint_step(
    f: &dyn Fn(f64, f64) -> f64,
    centre: f64,
    [x, y]: [f64; 2],
    radius_m: f64,
) -> (f64, f64) {
    let (mut step, mut lo, mut hi) = (0.0_f64, centre, centre);
    for k in 0..4 {
        let a = std::f64::consts::FRAC_PI_4 * f64::from(k);
        let mut last: Option<f64> = None;
        for t in 0..=2 * STEP_SAMPLES {
            let v = if t == STEP_SAMPLES {
                centre
            } else {
                let s = radius_m * (f64::from(t) / f64::from(STEP_SAMPLES) - 1.0);
                f(x + s * a.cos(), y + s * a.sin())
            };
            if let Some(u) = last {
                step = step.max((v - u).abs());
            }
            last = Some(v);
            (lo, hi) = (lo.min(v), hi.max(v));
        }
    }
    (step, hi - lo)
}

/// What the veil does across one marker's footprint.
pub(super) struct VeilStep {
    pub(super) step_dn: f64,
    pub(super) share: f64,
    pub(super) spread_dn: f64,
}

/// The light at one target point toward one camera.
#[derive(Clone, Copy)]
pub(super) struct PointLight {
    /// Electrons over the exposure of the white and black ink and of the veil.
    pub(super) white_e: f64,
    pub(super) black_e: f64,
    pub(super) veil_e: f64,
    pub(super) glare: bool,
}

pub(super) struct Context<'a> {
    pub(super) cell: &'a SolvedCell,
    pub(super) photometry: CameraPhotometry,
    pub(super) readout: Readout,
    pub(super) exposure_s: f64,
    /// The electrons' scale against the camera's own exposure.
    pub(super) e_scale: f64,
    /// With the entry loss: the cover's index and the diffuse mean transmittance.
    pub(super) entry: Option<[f64; 2]>,
    pub(super) wavelength_nm: f64,
    pub(super) transfer: PrintTransfer,
    pub(super) print: PrintModel,
    pub(super) eye: Point3<f64>,
    pub(super) normal: Vector3<f64>,
    pub(super) station_se3_target: Isometry3<f64>,
    /// The walls' return on the lattice, row by row, and its rectangle.
    pub(super) lattice: Vec<f64>,
    pub(super) shade: Vec<f64>,
    pub(super) n: usize,
    pub(super) rect: [f64; 4],
}

impl Context<'_> {
    pub(super) fn returned(&self, x: f64, y: f64) -> f64 {
        let [x0, y0, x1, y1] = self.rect;
        let last = (self.n - 1) as f64;
        let g = |v: f64, a: f64, b: f64| ((v - a) / (b - a)).clamp(0.0, 1.0) * last;
        let (gx, gy) = (g(x, x0, x1), g(y, y0, y1));
        let (i, j) = ((gx as usize).min(self.n - 2), (gy as usize).min(self.n - 2));
        let (fx, fy) = (gx - i as f64, gy - j as f64);
        let e = |i: usize, j: usize| self.lattice[j * self.n + i];
        (e(i, j) * (1.0 - fx) + e(i + 1, j) * fx) * (1.0 - fy)
            + (e(i, j + 1) * (1.0 - fx) + e(i + 1, j + 1) * fx) * fy
    }

    /// The light at target point `(x, y)` toward the camera; with `pupil` (the entrance pupil's
    /// two half-axes in the station frame) the veil is the mean over four points of its rim.
    pub(super) fn light(
        &self,
        x: f64,
        y: f64,
        pixel: [f64; 2],
        pupil: Option<[Vector3<f64>; 2]>,
    ) -> PointLight {
        let p = self.station_se3_target * Point3::new(x, y, 0.0);
        let direct = match self.entry {
            Some([index, t_mean]) => self.cell.direct_entry(&p, &self.normal, index, t_mean),
            None => self.cell.direct(&p, &self.normal),
        };
        let e = direct + self.returned(x, y);
        let to_eye = self.eye - p;
        let cos_v = (to_eye.dot(&self.normal) / to_eye.norm()).clamp(0.0, 1.0);
        let lw = self.print.white * e / std::f64::consts::PI
            * self.transfer.factor(self.print.white, cos_v);
        let lb = self.print.black * e / std::f64::consts::PI
            * self.transfer.factor(self.print.black, cos_v);
        let (veil, glare) = self.mirrored(&p, cos_v, pupil);
        let k = self
            .photometry
            .electrons_per_unit_radiance_at(pixel, self.wavelength_nm)
            * self.e_scale;
        PointLight {
            white_e: lw * k,
            black_e: lb * k,
            veil_e: veil * k,
            glare,
        }
    }

    /// The radiance the cover mirrors toward the camera at the station point `p` of the print
    /// (`cos_v` the view's cosine there), and whether an emitter is in it; with `pupil`, the mean
    /// over four points of the pupil's rim.
    pub(super) fn mirrored(
        &self,
        p: &Point3<f64>,
        cos_v: f64,
        pupil: Option<[Vector3<f64>; 2]>,
    ) -> (f64, bool) {
        let Some([index, thickness]) = self.print.cover else {
            return (0.0, false);
        };
        let top = p + self.normal * thickness;
        let eyes: Vec<Point3<f64>> = match pupil {
            None => vec![self.eye],
            Some([a, b]) => vec![self.eye + a, self.eye - a, self.eye + b, self.eye - b],
        };
        let (mut sum, mut glare) = (0.0, false);
        for eye in &eyes {
            let d = (top - eye).normalize();
            let r = d - self.normal * (2.0 * d.dot(&self.normal));
            let (radiance, kind) = self.cell.seen_shaded(&top, &r, Some(&self.shade));
            sum += radiance;
            glare |= kind == SeenKind::Emitter && radiance > 0.0;
        }
        (
            fresnel_reflectance(cos_v, index) * sum / eyes.len() as f64,
            glare,
        )
    }

    /// The veil's electrons at target point `(x, y)` through the pupil (as [`Self::light`]'s).
    pub(super) fn veil_e(&self, x: f64, y: f64, pixel: [f64; 2], pupil: [Vector3<f64>; 2]) -> f64 {
        let p = self.station_se3_target * Point3::new(x, y, 0.0);
        let to_eye = self.eye - p;
        let cos_v = (to_eye.dot(&self.normal) / to_eye.norm()).clamp(0.0, 1.0);
        let k = self
            .photometry
            .electrons_per_unit_radiance_at(pixel, self.wavelength_nm)
            * self.e_scale;
        self.mirrored(&p, cos_v, Some(pupil)).0 * k
    }

    /// The veil over the footprint (radius `radius_m`) of a marker centred at `(x, y)`, sampled
    /// along four diameters at a quarter of the radius: its steepest step (the largest change
    /// between neighbouring samples, DN), that step's share of the marker's white–black
    /// difference there, and its spread over the whole footprint (DN).
    pub(super) fn veil_step(
        &self,
        [x, y]: [f64; 2],
        radius_m: f64,
        pixel: [f64; 2],
        pupil: [Vector3<f64>; 2],
    ) -> VeilStep {
        let c = self.light(x, y, pixel, Some(pupil));
        let contrast = self.dn(c.white_e + c.veil_e) - self.dn(c.black_e + c.veil_e);
        let centre = self.dn(c.veil_e);
        let veil = |px: f64, py: f64| self.dn(self.veil_e(px, py, pixel, pupil));
        let (step, spread) = footprint_step(&veil, centre, [x, y], radius_m);
        VeilStep {
            step_dn: step,
            // A clipped or contrastless marker counts its step against one DN.
            share: step / contrast.max(1.0),
            spread_dn: spread,
        }
    }

    pub(super) fn dn(&self, electrons: f64) -> f64 {
        readout(electrons, self.exposure_s, &self.readout).mean_dn
    }

    pub(super) fn variance(&self, level_dn: f64) -> f64 {
        let k = self.readout.gain_dn_per_e;
        let dark = self.readout.dark_current_e_per_s * self.exposure_s;
        let signal = ((level_dn - self.readout.black_level_dn) / k - dark).max(0.0);
        readout(signal, self.exposure_s, &self.readout).variance_dn2
    }
}

#[cfg(test)]
mod tests {
    use super::footprint_step;

    #[test]
    fn a_ramp_spreads_but_does_not_step_and_an_edge_steps() {
        let r = 0.0024;
        // A soft table seen at grazing incidence: 110 DN across the footprint, no edge.
        let ramp = |x: f64, _: f64| 55.0 + 110.0 * x / (2.0 * r);
        let (step, spread) = footprint_step(&ramp, ramp(0.0, 0.0), [0.0, 0.0], r);
        assert!((spread - 110.0).abs() < 1e-9);
        assert!((step - 110.0 / 8.0).abs() < 1e-9);
        // A hard edge of 50 DN through the footprint: the whole of it in one step.
        let edge = |x: f64, _: f64| if x > 0.3 * r { 50.0 } else { 0.0 };
        let (step, spread) = footprint_step(&edge, 0.0, [0.0, 0.0], r);
        assert_eq!((step, spread), (50.0, 50.0));
    }
}
