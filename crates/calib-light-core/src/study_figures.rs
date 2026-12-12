//! Heatmaps of one study pose: irradiance, worst glare-to-diffuse ratio and worst effective
//! contrast per target sample ([`PoseMap`]), as SVG and PNG with identical layout.
//!
//! Each panel is the target sample grid seen from the front (sample `(ix, iy)` at column `ix`,
//! row `iy` from the top, i.e. target `+X` right and `+Y` down); unseen samples are grey.

use crate::station_study::PoseMap;
use crate::volume_field::{draw_rect_outline, draw_text, escape_xml, viridis_or_hot_rgb};

const CELL_PX: u32 = 40;
const MARGIN_PX: u32 = 24;
const HEADER_PX: u32 = 64;
const FOOTER_PX: u32 = 28;
const UNSEEN_RGB: [u8; 3] = [71, 85, 105];
const BACKGROUND_RGB: [u8; 3] = [15, 23, 42];
const TEXT_RGB: [u8; 3] = [226, 232, 240];

/// One heatmap panel: values per sample and their colour range.
struct Panel {
    title: &'static str,
    values: Vec<Option<f64>>,
    max: f64,
    hot: bool,
}

impl Panel {
    fn new(title: &'static str, values: Vec<Option<f64>>, hot: bool) -> Self {
        let max = values
            .iter()
            .flatten()
            .copied()
            .filter(|v| v.is_finite())
            .fold(0.0, f64::max);
        Self {
            title,
            values,
            max,
            hot,
        }
    }

    /// Colour of sample `k`: the ramp over `[0, max]`, grey if unseen.
    fn rgb(&self, k: usize) -> [u8; 3] {
        match self.values.get(k).copied().flatten() {
            Some(v) => {
                let t = if self.max > 0.0 { v / self.max } else { 0.0 };
                let (r, g, b) = viridis_or_hot_rgb(t, self.hot);
                [r, g, b]
            }
            None => UNSEEN_RGB,
        }
    }

    fn range_label(&self) -> String {
        format!("0 - {:.3}", self.max)
    }
}

fn panels(map: &PoseMap) -> [Panel; 3] {
    [
        Panel::new(
            "E W/M2",
            map.irradiance_w_m2.iter().map(|&e| Some(e)).collect(),
            false,
        ),
        Panel::new("GDR S/DW", map.gdr.clone(), true),
        Panel::new("C_EFF", map.c_eff.clone(), false),
    ]
}

fn header(map: &PoseMap) -> [String; 2] {
    [
        format!(
            "{} {} {} {}",
            map.candidate_id, map.policy, map.target_id, map.rig_id
        ),
        format!(
            "POSE {}  U={:.3} GDR={:.3} C={:.2} ON={}/{}",
            map.pose_id,
            map.kpi.uniformity,
            map.kpi.max_gdr,
            map.kpi.min_c_eff,
            map.mask.iter().filter(|&&m| m).count(),
            map.mask.len()
        ),
    ]
}

/// Canvas size `(width, height)` in pixels and the left edge of panel `i`.
fn layout(map: &PoseMap) -> (u32, u32, impl Fn(usize) -> u32) {
    let panel_w = map.nx as u32 * CELL_PX;
    let panel_h = map.ny as u32 * CELL_PX;
    let width = MARGIN_PX + 3 * (panel_w + MARGIN_PX);
    let height = HEADER_PX + panel_h + FOOTER_PX + MARGIN_PX;
    (width, height, move |i: usize| {
        MARGIN_PX + i as u32 * (panel_w + MARGIN_PX)
    })
}

/// SVG heatmaps of `map`.
pub fn render_pose_map_svg(map: &PoseMap) -> String {
    let (width, height, panel_x) = layout(map);
    let hex = |c: [u8; 3]| format!("#{:02x}{:02x}{:02x}", c[0], c[1], c[2]);
    let mut svg = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{width}\" height=\"{height}\" \
         viewBox=\"0 0 {width} {height}\" style=\"background:{};font-family:ui-monospace,Menlo,monospace\">\n",
        hex(BACKGROUND_RGB)
    );
    for (line, text) in header(map).iter().enumerate() {
        svg.push_str(&format!(
            "<text x=\"{MARGIN_PX}\" y=\"{}\" fill=\"{}\" font-size=\"13\">{}</text>\n",
            20 + 18 * line,
            hex(TEXT_RGB),
            escape_xml(text)
        ));
    }
    for (i, panel) in panels(map).iter().enumerate() {
        let x0 = panel_x(i);
        svg.push_str(&format!(
            "<text x=\"{x0}\" y=\"{}\" fill=\"{}\" font-size=\"12\">{}</text>\n",
            HEADER_PX - 8,
            hex(TEXT_RGB),
            panel.title
        ));
        for iy in 0..map.ny {
            for ix in 0..map.nx {
                svg.push_str(&format!(
                    "<rect x=\"{}\" y=\"{}\" width=\"{CELL_PX}\" height=\"{CELL_PX}\" fill=\"{}\"/>\n",
                    x0 + ix as u32 * CELL_PX,
                    HEADER_PX + iy as u32 * CELL_PX,
                    hex(panel.rgb(iy * map.nx + ix))
                ));
            }
        }
        svg.push_str(&format!(
            "<text x=\"{x0}\" y=\"{}\" fill=\"{}\" font-size=\"11\">{}</text>\n",
            HEADER_PX + map.ny as u32 * CELL_PX + 18,
            hex(TEXT_RGB),
            panel.range_label()
        ));
    }
    svg.push_str("</svg>\n");
    svg
}

/// PNG heatmaps of `map` (same layout as [`render_pose_map_svg`]).
pub fn render_pose_map_png(map: &PoseMap) -> image::RgbImage {
    let (width, height, panel_x) = layout(map);
    let mut img = image::RgbImage::from_pixel(width, height, image::Rgb(BACKGROUND_RGB));
    for (line, text) in header(map).iter().enumerate() {
        draw_text(
            &mut img,
            MARGIN_PX,
            10 + 16 * line as u32,
            text,
            TEXT_RGB,
            1,
        );
    }
    for (i, panel) in panels(map).iter().enumerate() {
        let x0 = panel_x(i);
        draw_text(&mut img, x0, HEADER_PX - 14, panel.title, TEXT_RGB, 1);
        for iy in 0..map.ny {
            for ix in 0..map.nx {
                let rgb = image::Rgb(panel.rgb(iy * map.nx + ix));
                let (cx, cy) = (x0 + ix as u32 * CELL_PX, HEADER_PX + iy as u32 * CELL_PX);
                for y in cy..cy + CELL_PX {
                    for x in cx..cx + CELL_PX {
                        img.put_pixel(x, y, rgb);
                    }
                }
            }
        }
        let grid_w = map.nx as u32 * CELL_PX;
        let grid_h = map.ny as u32 * CELL_PX;
        draw_rect_outline(&mut img, x0, HEADER_PX, grid_w, grid_h, TEXT_RGB);
        draw_text(
            &mut img,
            x0,
            HEADER_PX + grid_h + 8,
            &panel.range_label(),
            TEXT_RGB,
            1,
        );
    }
    img
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::study_kpi::PoseKpi;

    fn map() -> PoseMap {
        PoseMap {
            candidate_id: "T1_x".into(),
            policy: "all_on".into(),
            target_id: "eink".into(),
            rig_id: "generic".into(),
            pose_id: "z050_t24".into(),
            nx: 3,
            ny: 2,
            irradiance_w_m2: vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            gdr: vec![Some(0.1), None, Some(0.2), Some(0.0), Some(0.3), Some(0.05)],
            c_eff: vec![Some(5.0), None, Some(4.0), Some(6.0), Some(3.0), Some(2.0)],
            mask: vec![true, false],
            kpi: PoseKpi::default(),
        }
    }

    #[test]
    fn svg_and_png_share_the_layout_and_mark_unseen_samples() {
        let m = map();
        let svg = render_pose_map_svg(&m);
        let png = render_pose_map_png(&m);
        let (w, h, _) = layout(&m);
        assert_eq!((png.width(), png.height()), (w, h));
        assert!(svg.contains(&format!("width=\"{w}\" height=\"{h}\"")));
        // 3 panels × 6 cells.
        assert_eq!(svg.matches("<rect").count(), 18);
        assert!(svg.contains("#475569"), "unseen sample is grey");
        // GDR panel, sample (1, 0) unseen.
        let (_, _, panel_x) = layout(&m);
        let p = png.get_pixel(panel_x(1) + CELL_PX + CELL_PX / 2, HEADER_PX + CELL_PX / 2);
        assert_eq!(p.0, UNSEEN_RGB);
    }
}
