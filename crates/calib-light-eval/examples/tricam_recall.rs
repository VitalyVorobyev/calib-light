//! Per-camera ringgrid recall on the `tricam_compact_rig` preset at its active pose.
//!
//! Run: `cargo run --release -p calib-light-eval --example tricam_recall`

use calib_light_core::presets::tricam_compact_rig;
use calib_light_core::synth::{RenderOptions, render_camera_image};
use calib_light_eval::evaluate_synthetic_image;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let scene = tricam_compact_rig();
    let compiled = scene.target.pattern.compile()?;
    let opts = RenderOptions::default();
    println!(
        "{:<8} {:>12} {:>8} {:>10}",
        "camera", "gt_visible", "matched", "rms_px"
    );
    for cam in &scene.rig.cameras {
        let synth = render_camera_image(&scene, &compiled, cam, &scene.active_pose, &opts)?;
        let rep = evaluate_synthetic_image(&synth, &scene.target.pattern)?;
        println!(
            "{:<8} {:>12} {:>8} {:>10.4}",
            cam.id, rep.expected_visible_count, rep.matched_count, rep.rms_error_px
        );
    }
    Ok(())
}
