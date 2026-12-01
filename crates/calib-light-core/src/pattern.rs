use std::f64::consts::PI;

use calib_targets::puzzleboard::code_maps::{horizontal_edge_bit, vertical_edge_bit};
use ringgrid::{OriginDots, PageSize, PageSpec, TargetLayout, TargetRenderOptions};
use serde::{Deserialize, Serialize};

use crate::error::CoreError;

/// Supported calibration target patterns with exact analytic geometry and ground truth.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum TargetPattern {
    /// Hexagonal or rectangular lattice of ring markers (`ringgrid`).
    RingGrid {
        lattice: RingGridLattice,
        coding: RingGridCoding,
        rows: u32,
        long_row_cols: u32,
        pitch_m: f64,
        outer_radius_m: f64,
        inner_radius_m: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ring_width_m: Option<f64>,
    },
    /// Self-identifying chessboard with edge-midpoint code dots (`calib-targets`).
    PuzzleBoard {
        rows: u32,
        cols: u32,
        cell_size_m: f64,
        #[serde(default)]
        origin_row: u32,
        #[serde(default)]
        origin_col: u32,
        #[serde(default = "default_puzzleboard_dot_rel")]
        dot_diameter_rel: f64,
    },
}

fn default_puzzleboard_dot_rel() -> f64 {
    1.0 / 3.0
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RingGridLattice {
    Hex,
    Rect,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RingGridCoding {
    Coded,
    PlainOriginDots,
}

/// Ground-truth feature point in Target-centered coordinates (`z = 0`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TargetFeatureGt {
    pub id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub numeric_id: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid_coord: Option<[i32; 2]>,
    /// Position in Target coordinates (`m`), `z = 0`.
    pub position_target_m: [f64; 3],
}

#[derive(Debug, Clone)]
struct CompiledRingCell {
    x_m: f64,
    y_m: f64,
    codeword: Option<u16>,
    id: Option<usize>,
    grid_coord: [i32; 2],
}

#[derive(Debug, Clone)]
enum CompiledKind {
    RingGrid {
        cells: Vec<CompiledRingCell>,
        fiducial_dots_m: Vec<[f64; 2]>,
        fiducial_radius_m: f64,
        outer_radius_m: f64,
        inner_radius_m: f64,
        ring_half_width_m: f64,
        outer_draw_extent_m: f64,
        code_band_m: Option<(f64, f64)>,
        /// Spatial lookup grid over cells so `sample_white_fraction` runs in O(1).
        grid_min_x: f64,
        grid_min_y: f64,
        grid_step_m: f64,
        grid_nx: usize,
        grid_ny: usize,
        buckets: Vec<Vec<usize>>,
    },
    PuzzleBoard {
        rows: u32,
        cols: u32,
        cell_size_m: f64,
        origin_row: u32,
        origin_col: u32,
        dot_radius_m: f64,
        board_w_m: f64,
        board_h_m: f64,
        /// Precomputed horizontal edge bits `(rows - 1) * cols`.
        h_bits: Vec<u8>,
        /// Precomputed vertical edge bits `rows * (cols - 1)`.
        v_bits: Vec<u8>,
    },
}

/// Precompiled pattern ready for fast subpixel sampling and ground-truth extraction.
#[derive(Debug, Clone)]
pub struct CompiledPattern {
    kind: CompiledKind,
    gt_features: Vec<TargetFeatureGt>,
}

impl TargetPattern {
    /// Construct the underlying `ringgrid::TargetLayout` when `self` is [`TargetPattern::RingGrid`].
    pub fn to_ringgrid_layout(&self) -> Result<TargetLayout, CoreError> {
        let TargetPattern::RingGrid {
            lattice,
            coding,
            rows,
            long_row_cols,
            pitch_m,
            outer_radius_m,
            inner_radius_m,
            ring_width_m,
        } = self
        else {
            return Err(CoreError::InvalidConfig("expected RingGrid pattern".into()));
        };

        let pitch_mm = (*pitch_m * 1000.0) as f32;
        let outer_mm = (*outer_radius_m * 1000.0) as f32;
        let inner_mm = (*inner_radius_m * 1000.0) as f32;
        let rw_mm = ring_width_m.unwrap_or(0.24 * *outer_radius_m) as f32 * 1000.0;
        let rows_u = *rows as usize;
        let cols_u = *long_row_cols as usize;

        let res = match (lattice, coding) {
            (RingGridLattice::Hex, RingGridCoding::Coded) => {
                TargetLayout::coded_hex(pitch_mm, rows_u, cols_u, outer_mm, inner_mm, rw_mm)
            }
            (RingGridLattice::Rect, RingGridCoding::Coded) => {
                TargetLayout::coded_rect(pitch_mm, rows_u, cols_u, outer_mm, inner_mm, rw_mm)
            }
            (RingGridLattice::Hex, RingGridCoding::PlainOriginDots) => TargetLayout::plain_hex(
                pitch_mm,
                rows_u,
                cols_u,
                outer_mm,
                inner_mm,
                OriginDots::Auto,
            ),
            (RingGridLattice::Rect, RingGridCoding::PlainOriginDots) => TargetLayout::plain_rect(
                pitch_mm,
                rows_u,
                cols_u,
                outer_mm,
                inner_mm,
                OriginDots::Auto,
            ),
        };
        res.map_err(|e| CoreError::InvalidConfig(format!("invalid RingGrid layout: {e}")))
    }

    /// Compile the pattern for fast analytical rendering and ground-truth extraction.
    pub fn compile(&self) -> Result<CompiledPattern, CoreError> {
        match self {
            TargetPattern::RingGrid { .. } => compile_ringgrid(self),
            TargetPattern::PuzzleBoard {
                rows,
                cols,
                cell_size_m,
                origin_row,
                origin_col,
                dot_diameter_rel,
            } => compile_puzzleboard(
                *rows,
                *cols,
                *cell_size_m,
                *origin_row,
                *origin_col,
                *dot_diameter_rel,
            ),
        }
    }
}

fn compile_ringgrid(pattern: &TargetPattern) -> Result<CompiledPattern, CoreError> {
    let layout = pattern.to_ringgrid_layout()?;
    let (min_xy, max_xy) = layout
        .marker_bounds_mm()
        .ok_or_else(|| CoreError::InvalidConfig("RingGrid layout has no markers".into()))?;
    let center_x_mm = 0.5 * (f64::from(min_xy[0]) + f64::from(max_xy[0]));
    let center_y_mm = 0.5 * (f64::from(min_xy[1]) + f64::from(max_xy[1]));

    let ring = layout.ring();
    let outer_radius_mm = f64::from(ring.outer_radius_mm);
    let inner_radius_mm = f64::from(ring.inner_radius_mm);
    let outer_draw_extent_mm = f64::from(layout.outer_draw_radius_mm());
    let ring_half_width_mm = if layout.is_coded() {
        outer_draw_extent_mm - outer_radius_mm
    } else {
        0.0
    };
    let code_band_mm = layout
        .code_band_bounds_mm()
        .map(|(i, o)| (f64::from(i), f64::from(o)));

    // Extract exact 16-bit codewords from ringgrid's own PNG generator if coded.
    let codewords: Vec<Option<u16>> = if let Some((cb_in, cb_out)) = code_band_mm {
        let band_w = (cb_out - cb_in).max(0.05);
        let dpi = ((10.0 / band_w) * 25.4).clamp(300.0, 2400.0) as f32;
        let opts = TargetRenderOptions::default()
            .with_scale_bar(false)
            .with_page(PageSpec::new(PageSize::FitContent).with_margin_mm(0.0))
            .with_png_dpi(dpi);
        let png = layout
            .render_target_png(&opts)
            .map_err(|e| CoreError::InvalidConfig(format!("ringgrid code render failed: {e}")))?;

        // Recompute exact FitContent canvas offset from ringgrid::target_generation.
        let mut c_min_x = f64::from(min_xy[0]) - outer_draw_extent_mm;
        let mut c_min_y = f64::from(min_xy[1]) - outer_draw_extent_mm;
        let mut c_max_x = f64::from(max_xy[0]) + outer_draw_extent_mm;
        let mut c_max_y = f64::from(max_xy[1]) + outer_draw_extent_mm;
        if let Some(fid) = layout.fiducials() {
            let r = f64::from(fid.dot_radius_mm);
            for dot in layout.fiducial_dots_mm() {
                c_min_x = c_min_x.min(f64::from(dot[0]) - r);
                c_min_y = c_min_y.min(f64::from(dot[1]) - r);
                c_max_x = c_max_x.max(f64::from(dot[0]) + r);
                c_max_y = c_max_y.max(f64::from(dot[1]) + r);
            }
        }
        let span_x = c_max_x - c_min_x;
        let span_y = c_max_y - c_min_y;
        let side = span_x.max(span_y);
        let offset_x_mm = 0.5 * (side - span_x) - c_min_x;
        let offset_y_mm = 0.5 * (side - span_y) - c_min_y;
        let px_per_mm = f64::from(dpi) / 25.4;
        let r_mid_px = 0.5 * (cb_in + cb_out) * px_per_mm;

        layout
            .cells()
            .iter()
            .map(|cell| {
                cell.id?;
                let cx = (f64::from(cell.xy_mm[0]) + offset_x_mm) * px_per_mm;
                let cy = (f64::from(cell.xy_mm[1]) + offset_y_mm) * px_per_mm;
                let mut word: u16 = 0;
                for sector in 0..16_u32 {
                    let theta = -PI + ((f64::from(sector) + 0.5) / 16.0) * (2.0 * PI);
                    let px = (cx + r_mid_px * theta.cos()).round() as u32;
                    let py = (cy + r_mid_px * theta.sin()).round() as u32;
                    if px < png.width() && py < png.height() && png.get_pixel(px, py).0[0] > 127 {
                        word |= 1_u16 << sector;
                    }
                }
                Some(word)
            })
            .collect()
    } else {
        vec![None; layout.cells().len()]
    };

    let outer_draw_extent_m = outer_draw_extent_mm * 1e-3;
    let cells: Vec<CompiledRingCell> = layout
        .cells()
        .iter()
        .zip(codewords)
        .map(|(cell, codeword)| CompiledRingCell {
            x_m: (f64::from(cell.xy_mm[0]) - center_x_mm) * 1e-3,
            y_m: (f64::from(cell.xy_mm[1]) - center_y_mm) * 1e-3,
            codeword,
            id: cell.id,
            grid_coord: [cell.coord.u, cell.coord.v],
        })
        .collect();

    let gt_features: Vec<TargetFeatureGt> = cells
        .iter()
        .enumerate()
        .map(|(idx, c)| TargetFeatureGt {
            id: match c.id {
                Some(id) => format!("ring_{id}"),
                None => format!("ring_cell_{idx}"),
            },
            numeric_id: c.id,
            grid_coord: Some(c.grid_coord),
            position_target_m: [c.x_m, c.y_m, 0.0],
        })
        .collect();

    let fiducial_dots_m: Vec<[f64; 2]> = layout
        .fiducial_dots_mm()
        .iter()
        .map(|d| {
            [
                (f64::from(d[0]) - center_x_mm) * 1e-3,
                (f64::from(d[1]) - center_y_mm) * 1e-3,
            ]
        })
        .collect();
    let fiducial_radius_m = layout
        .fiducials()
        .map(|f| f64::from(f.dot_radius_mm) * 1e-3)
        .unwrap_or(0.0);

    // Build spatial hash buckets sized to 1.2 * pitch for fast O(1) lookup.
    let grid_step_m = (f64::from(layout.pitch_mm()) * 1e-3).max(outer_draw_extent_m * 2.1);
    let pad = outer_draw_extent_m * 1.1;
    let grid_min_x = (f64::from(min_xy[0]) - center_x_mm) * 1e-3 - pad;
    let grid_min_y = (f64::from(min_xy[1]) - center_y_mm) * 1e-3 - pad;
    let grid_max_x = (f64::from(max_xy[0]) - center_x_mm) * 1e-3 + pad;
    let grid_max_y = (f64::from(max_xy[1]) - center_y_mm) * 1e-3 + pad;
    let grid_nx = (((grid_max_x - grid_min_x) / grid_step_m).ceil() as usize).max(1);
    let grid_ny = (((grid_max_y - grid_min_y) / grid_step_m).ceil() as usize).max(1);
    let mut buckets = vec![Vec::new(); grid_nx * grid_ny];
    for (idx, c) in cells.iter().enumerate() {
        let bx0 = (((c.x_m - outer_draw_extent_m - grid_min_x) / grid_step_m).floor() as isize)
            .clamp(0, (grid_nx - 1) as isize) as usize;
        let bx1 = (((c.x_m + outer_draw_extent_m - grid_min_x) / grid_step_m).floor() as isize)
            .clamp(0, (grid_nx - 1) as isize) as usize;
        let by0 = (((c.y_m - outer_draw_extent_m - grid_min_y) / grid_step_m).floor() as isize)
            .clamp(0, (grid_ny - 1) as isize) as usize;
        let by1 = (((c.y_m + outer_draw_extent_m - grid_min_y) / grid_step_m).floor() as isize)
            .clamp(0, (grid_ny - 1) as isize) as usize;
        for by in by0..=by1 {
            for bx in bx0..=bx1 {
                buckets[by * grid_nx + bx].push(idx);
            }
        }
    }

    Ok(CompiledPattern {
        kind: CompiledKind::RingGrid {
            cells,
            fiducial_dots_m,
            fiducial_radius_m,
            outer_radius_m: outer_radius_mm * 1e-3,
            inner_radius_m: inner_radius_mm * 1e-3,
            ring_half_width_m: ring_half_width_mm * 1e-3,
            outer_draw_extent_m,
            code_band_m: code_band_mm.map(|(i, o)| (i * 1e-3, o * 1e-3)),
            grid_min_x,
            grid_min_y,
            grid_step_m,
            grid_nx,
            grid_ny,
            buckets,
        },
        gt_features,
    })
}

fn compile_puzzleboard(
    rows: u32,
    cols: u32,
    cell_size_m: f64,
    origin_row: u32,
    origin_col: u32,
    dot_diameter_rel: f64,
) -> Result<CompiledPattern, CoreError> {
    if rows < 3 || cols < 3 {
        return Err(CoreError::InvalidConfig(
            "PuzzleBoard rows and cols must be >= 3".into(),
        ));
    }
    if !(cell_size_m.is_finite() && cell_size_m > 0.0) {
        return Err(CoreError::InvalidConfig(
            "PuzzleBoard cell_size_m must be positive".into(),
        ));
    }
    let dot_rel = dot_diameter_rel.clamp(0.1, 0.8);
    let board_w_m = (cols as f64) * cell_size_m;
    let board_h_m = (rows as f64) * cell_size_m;

    let mut h_bits = Vec::with_capacity(((rows - 1) * cols) as usize);
    for r in 0..(rows - 1) {
        for c in 0..cols {
            h_bits.push(horizontal_edge_bit(
                (origin_row + r) as i32,
                (origin_col + c) as i32,
            ));
        }
    }
    let mut v_bits = Vec::with_capacity((rows * (cols - 1)) as usize);
    for r in 0..rows {
        for c in 0..(cols - 1) {
            v_bits.push(vertical_edge_bit(
                (origin_row + r) as i32,
                (origin_col + c) as i32,
            ));
        }
    }

    // Interior saddle intersections: r in 1..rows, c in 1..cols (in target-centered coordinates).
    // Note: calib-targets reports `grid_coord = (c, r)` with `target_point = ((c-1)*cell, (r-1)*cell)` or
    // `(c * cell, r * cell)` relative to inner corner (0, 0). We tag `grid_coord = [c - 1, r - 1]` so it
    // aligns with `calib_targets::puzzleboard` inner saddle indices `(i, j)`.
    let mut gt_features = Vec::with_capacity(((rows - 1) * (cols - 1)) as usize);
    for r in 1..rows {
        for c in 1..cols {
            let x_m = (c as f64) * cell_size_m - 0.5 * board_w_m;
            let y_m = (r as f64) * cell_size_m - 0.5 * board_h_m;
            let ic = (c - 1) as i32;
            let ir = (r - 1) as i32;
            gt_features.push(TargetFeatureGt {
                id: format!("pb_{ic}_{ir}"),
                numeric_id: None,
                grid_coord: Some([ic, ir]),
                position_target_m: [x_m, y_m, 0.0],
            });
        }
    }

    Ok(CompiledPattern {
        kind: CompiledKind::PuzzleBoard {
            rows,
            cols,
            cell_size_m,
            origin_row,
            origin_col,
            dot_radius_m: 0.5 * dot_rel * cell_size_m,
            board_w_m,
            board_h_m,
            h_bits,
            v_bits,
        },
        gt_features,
    })
}

impl CompiledPattern {
    /// Ground-truth 3D features on the target plane `z = 0`.
    pub fn ground_truth_features(&self) -> &[TargetFeatureGt] {
        &self.gt_features
    }

    /// Evaluate exact analytic pattern albedo polarity (`1.0` = white, `0.0` = black) at Target coordinates `(x_m, y_m)`.
    pub fn sample_white_fraction(&self, x_m: f64, y_m: f64) -> f64 {
        match &self.kind {
            CompiledKind::RingGrid {
                cells,
                fiducial_dots_m,
                fiducial_radius_m,
                outer_radius_m,
                inner_radius_m,
                ring_half_width_m,
                outer_draw_extent_m,
                code_band_m,
                grid_min_x,
                grid_min_y,
                grid_step_m,
                grid_nx,
                grid_ny,
                buckets,
            } => {
                // Check origin fiducial dots first if present.
                if *fiducial_radius_m > 0.0 {
                    let fr2 = fiducial_radius_m * fiducial_radius_m;
                    for dot in fiducial_dots_m {
                        let dx = x_m - dot[0];
                        let dy = y_m - dot[1];
                        if dx * dx + dy * dy <= fr2 {
                            return 0.0;
                        }
                    }
                }

                let bx = ((x_m - grid_min_x) / grid_step_m).floor() as isize;
                let by = ((y_m - grid_min_y) / grid_step_m).floor() as isize;
                if bx < 0 || by < 0 || (bx as usize) >= *grid_nx || (by as usize) >= *grid_ny {
                    return 1.0;
                }
                let bucket = &buckets[(by as usize) * grid_nx + (bx as usize)];
                if bucket.is_empty() {
                    return 1.0;
                }

                let ext2 = outer_draw_extent_m * outer_draw_extent_m;
                let outer_min2 = (outer_radius_m - ring_half_width_m).max(0.0).powi(2);
                let outer_max2 = (outer_radius_m + ring_half_width_m).powi(2);
                let inner_min2 = (inner_radius_m - ring_half_width_m).max(0.0).powi(2);
                let inner_max2 = (inner_radius_m + ring_half_width_m).powi(2);

                for &cell_idx in bucket {
                    let cell = &cells[cell_idx];
                    let dx = x_m - cell.x_m;
                    let dy = y_m - cell.y_m;
                    let d2 = dx * dx + dy * dy;
                    if d2 > ext2 {
                        continue;
                    }
                    match cell.codeword {
                        Some(word) => {
                            if (d2 >= outer_min2 && d2 <= outer_max2)
                                || (d2 >= inner_min2 && d2 <= inner_max2)
                            {
                                return 0.0;
                            }
                            if let Some((cb_in, cb_out)) = code_band_m
                                && d2 >= cb_in * cb_in
                                && d2 <= cb_out * cb_out
                            {
                                let angle = dy.atan2(dx);
                                let sector = (((angle / (2.0 * PI)) + 0.5) * 16.0).floor() as i32;
                                let sector = sector.rem_euclid(16) as u32;
                                return if ((word >> sector) & 1) == 1 {
                                    1.0
                                } else {
                                    0.0
                                };
                            }
                            return 1.0;
                        }
                        None => {
                            if d2 >= inner_min2 && d2 <= outer_max2 {
                                return 0.0;
                            }
                            return 1.0;
                        }
                    }
                }
                1.0
            }
            CompiledKind::PuzzleBoard {
                rows,
                cols,
                cell_size_m,
                origin_row,
                origin_col,
                dot_radius_m,
                board_w_m,
                board_h_m,
                h_bits,
                v_bits,
            } => {
                let u = x_m + 0.5 * board_w_m;
                let v = y_m + 0.5 * board_h_m;
                if u < 0.0 || v < 0.0 || u >= *board_w_m || v >= *board_h_m {
                    // White border outside the pattern squares.
                    return 1.0;
                }
                let fx = u / cell_size_m;
                let fy = v / cell_size_m;
                let sx = (fx.floor() as u32).min(cols - 1);
                let sy = (fy.floor() as u32).min(rows - 1);

                // Check nearby interior edge dots (horizontal between r & r+1, vertical between c & c+1).
                let dot_r2 = dot_radius_m * dot_radius_m;
                // Nearest horizontal edge row: round(fy) in 1..rows
                let h_r_near = fy.round() as i32;
                if h_r_near >= 1 && h_r_near < (*rows as i32) {
                    let r = (h_r_near - 1) as u32;
                    let c = sx;
                    let cx = (c as f64 + 0.5) * cell_size_m;
                    let cy = (r as f64 + 1.0) * cell_size_m;
                    let dx = u - cx;
                    let dy = v - cy;
                    if dx * dx + dy * dy <= dot_r2 {
                        let bit = h_bits[(r * cols + c) as usize];
                        return if bit == 1 { 1.0 } else { 0.0 };
                    }
                }
                // Nearest vertical edge col: round(fx) in 1..cols
                let v_c_near = fx.round() as i32;
                if v_c_near >= 1 && v_c_near < (*cols as i32) {
                    let c = (v_c_near - 1) as u32;
                    let r = sy;
                    let cx = (c as f64 + 1.0) * cell_size_m;
                    let cy = (r as f64 + 0.5) * cell_size_m;
                    let dx = u - cx;
                    let dy = v - cy;
                    if dx * dx + dy * dy <= dot_r2 {
                        let bit = v_bits[(r * (cols - 1) + c) as usize];
                        return if bit == 1 { 1.0 } else { 0.0 };
                    }
                }

                // Base checkerboard square: black iff (master_r + master_c) is even.
                let master_r = origin_row + sy;
                let master_c = origin_col + sx;
                if (master_r + master_c).is_multiple_of(2) {
                    0.0
                } else {
                    1.0
                }
            }
        }
    }
}
