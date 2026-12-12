//! Per-camera radiance maps of the target front face, the bridge between the station response
//! model and the image renderer.
//!
//! A map holds, on a node grid spanning the whole active area, the radiance (W m⁻² sr⁻¹) leaving
//! the target toward one camera for a white and a black pattern (diffuse) and the specular glare,
//! per wavelength, evaluated with exactly the emission nodes, refinement, visibility and
//! polarisation of the transport rows (see [`crate::evaluate_channel_illumination_map`]). The renderer
//! interpolates it bilinearly and converts radiance to electrons with each pixel's own view
//! geometry, so a rendered pre-noise image agrees with the response rows at the sample points up
//! to interpolation error.

use serde::{Deserialize, Serialize};

use crate::radiometry::SurfaceRadianceSample;

/// Radiance of one wavelength on the map nodes (row-major `iy * nx + ix`, W m⁻² sr⁻¹).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IlluminationLayer {
    pub wavelength_nm: f64,
    pub white_diffuse: Vec<f64>,
    pub black_diffuse: Vec<f64>,
    pub specular: Vec<f64>,
}

/// Radiance map of the target front face toward one camera.
///
/// Node `(ix, iy)` sits at target coordinates
/// `x = (ix / (nx − 1) − ½) · width_m`, `y = (iy / (ny − 1) − ½) · height_m` (edges included).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetIlluminationMap {
    pub nx: usize,
    pub ny: usize,
    pub width_m: f64,
    pub height_m: f64,
    pub layers: Vec<IlluminationLayer>,
}

impl TargetIlluminationMap {
    /// Target coordinates (m) of node `(ix, iy)`.
    pub fn node_xy_m(&self, ix: usize, iy: usize) -> [f64; 2] {
        let f = |i: usize, n: usize| i as f64 / (n.max(2) - 1) as f64 - 0.5;
        [
            f(ix, self.nx) * self.width_m,
            f(iy, self.ny) * self.height_m,
        ]
    }

    /// Bilinear weights `[(node index, weight); 4]` of target point `(x, y)` (m), clamped to the
    /// map.
    fn weights(&self, x: f64, y: f64) -> [(usize, f64); 4] {
        let grid = |v: f64, extent: f64, n: usize| {
            let n = n.max(2);
            let t = ((v / extent.max(1e-12) + 0.5) * (n - 1) as f64).clamp(0.0, (n - 1) as f64);
            let i0 = (t.floor() as usize).min(n - 2);
            (i0, t - i0 as f64)
        };
        let (ix, fx) = grid(x, self.width_m, self.nx);
        let (iy, fy) = grid(y, self.height_m, self.ny);
        let idx = |i: usize, j: usize| j * self.nx + i;
        [
            (idx(ix, iy), (1.0 - fx) * (1.0 - fy)),
            (idx(ix + 1, iy), fx * (1.0 - fy)),
            (idx(ix, iy + 1), (1.0 - fx) * fy),
            (idx(ix + 1, iy + 1), fx * fy),
        ]
    }

    /// Interpolated `(white diffuse, black diffuse, specular)` radiance of `layer` at `(x, y)`.
    pub fn radiance_at(&self, layer: &IlluminationLayer, x: f64, y: f64) -> [f64; 3] {
        self.weights(x, y).iter().fold([0.0; 3], |acc, &(k, w)| {
            [
                acc[0] + w * layer.white_diffuse[k],
                acc[1] + w * layer.black_diffuse[k],
                acc[2] + w * layer.specular[k],
            ]
        })
    }

    /// Electrons of a target point `p_local` (m) with pattern white fraction `white_fraction`,
    /// given the camera's electrons per unit radiance at that pixel as a function of wavelength.
    pub fn surface_electrons(
        &self,
        p_local: [f64; 2],
        white_fraction: f64,
        electrons_per_radiance: impl Fn(f64) -> f64,
    ) -> SurfaceRadianceSample {
        let w = white_fraction.clamp(0.0, 1.0);
        self.layers
            .iter()
            .fold(SurfaceRadianceSample::default(), |acc, layer| {
                let [lw, lb, ls] = self.radiance_at(layer, p_local[0], p_local[1]);
                let k = electrons_per_radiance(layer.wavelength_nm);
                SurfaceRadianceSample {
                    active_diffuse_e: acc.active_diffuse_e + k * (w * lw + (1.0 - w) * lb),
                    active_specular_e: acc.active_specular_e + k * ls,
                    ambient_e: 0.0,
                }
            })
    }

    /// Radiance-weighted mean wavelength (nm) of the white diffuse layers (550 nm if dark).
    pub fn dominant_wavelength_nm(&self) -> f64 {
        let (num, den) = self.layers.iter().fold((0.0, 0.0), |(n, d), layer| {
            let total: f64 = layer.white_diffuse.iter().sum();
            (n + layer.wavelength_nm * total, d + total)
        });
        if den > 0.0 { num / den } else { 550.0 }
    }
}

/// Unit-drive radiance of every channel on the nodes of a [`TargetIlluminationMap`] grid, so that
/// maps for many drive vectors (policies) cost one evaluation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ChannelIlluminationMap {
    pub nx: usize,
    pub ny: usize,
    pub width_m: f64,
    pub height_m: f64,
    /// Unique wavelengths (nm) and the wavelength index of every channel.
    pub wavelengths_nm: Vec<f64>,
    pub channel_wavelength: Vec<usize>,
    /// Per node (row-major), per channel unit-drive radiance (W m⁻² sr⁻¹): white diffuse, black
    /// diffuse and specular.
    pub white_diffuse: Vec<Vec<f64>>,
    pub black_diffuse: Vec<Vec<f64>>,
    pub specular: Vec<Vec<f64>>,
}

impl ChannelIlluminationMap {
    /// Radiance map at channel drives `drives` (missing drives are zero, negatives clamp to zero).
    pub fn driven(&self, drives: &[f64]) -> TargetIlluminationMap {
        let drive = |j: usize| drives.get(j).copied().unwrap_or(0.0).max(0.0);
        let layer = |w_idx: usize, field: &[Vec<f64>]| -> Vec<f64> {
            field
                .iter()
                .map(|node| {
                    node.iter()
                        .enumerate()
                        .filter(|&(j, _)| self.channel_wavelength[j] == w_idx)
                        .map(|(j, &v)| drive(j) * v)
                        .sum()
                })
                .collect()
        };
        TargetIlluminationMap {
            nx: self.nx,
            ny: self.ny,
            width_m: self.width_m,
            height_m: self.height_m,
            layers: self
                .wavelengths_nm
                .iter()
                .enumerate()
                .map(|(w_idx, &wavelength_nm)| IlluminationLayer {
                    wavelength_nm,
                    white_diffuse: layer(w_idx, &self.white_diffuse),
                    black_diffuse: layer(w_idx, &self.black_diffuse),
                    specular: layer(w_idx, &self.specular),
                })
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bilinear_interpolation_reproduces_nodes_and_linear_fields() {
        let (nx, ny) = (4, 3);
        let map = TargetIlluminationMap {
            nx,
            ny,
            width_m: 0.3,
            height_m: 0.2,
            layers: vec![IlluminationLayer {
                wavelength_nm: 525.0,
                white_diffuse: (0..nx * ny)
                    .map(|k| {
                        let [x, y] = [
                            (k % nx) as f64 / 3.0 * 0.3 - 0.15,
                            (k / nx) as f64 / 2.0 * 0.2 - 0.1,
                        ];
                        1.0 + 2.0 * x - 3.0 * y
                    })
                    .collect(),
                black_diffuse: vec![0.1; nx * ny],
                specular: vec![0.5; nx * ny],
            }],
        };
        let layer = &map.layers[0];
        for (x, y) in [(-0.15, -0.1), (0.15, 0.1), (0.03, -0.07), (0.2, 0.0)] {
            let [lw, lb, ls] = map.radiance_at(layer, x, y);
            let (xc, yc) = (f64::clamp(x, -0.15, 0.15), f64::clamp(y, -0.1, 0.1));
            assert!((lw - (1.0 + 2.0 * xc - 3.0 * yc)).abs() < 1e-12, "{x} {y}");
            assert!((lb - 0.1).abs() < 1e-12 && (ls - 0.5).abs() < 1e-12);
        }
        assert_eq!(map.node_xy_m(3, 2), [0.15, 0.1]);
        let e = map.surface_electrons([0.0, 0.0], 0.25, |_| 10.0);
        assert!((e.active_diffuse_e - 10.0 * (0.25 + 0.75 * 0.1)).abs() < 1e-12);
        assert!((e.active_specular_e - 5.0).abs() < 1e-12);
    }
}
