//! What other vehicles see and this one doesn't (`/world/warnings`, the design
//! `docs/designs/2026-12-28_hints-between-vehicles.md`): a warning, not a fact, so it never
//! looks like something this car sees itself.
//!
//! | Drawn | How |
//! |---|---|
//! | its outline | a **dashed** magenta cage its size, seen through walls and vehicles: what hides it is the point |
//! | how unsure its place is | a dashed ring on the ground, one sigma round it |
//! | how far to trust it | the fainter, the less: by degree, by age, and where this car looks past its place and sees nobody |
//! | the words over it | `PERSON · mpc-2 sees them · 0.4 s ago` |
//!
//! Nothing drawn means nobody told us, never that nobody is there. The words are in the
//! world view; the outlines are on the cubes and the map too.

use bevy::{camera::visibility::RenderLayers, prelude::*};
use bevy_egui::{egui, EguiContexts};
use views_wire::Hinted;

use crate::{overlay, turned, Model, SHARED, TURN};

/// The dashed outlines.
#[derive(Default, Reflect, GizmoConfigGroup)]
pub struct HintGizmos;

/// Magenta: no kind of thing, line or car has it.
const COLOUR: (f32, f32, f32) = (0.86, 0.16, 0.78);
/// However little it is trusted, it can still be seen.
const FAINTEST: f32 = 0.35;
/// m: a wider ring says no more.
const RING_AT_MOST: f64 = 5.0;

/// The outlines' look: dashed, and in front of whatever stands between.
pub fn setup(mut store: ResMut<GizmoConfigStore>) {
    let (config, _) = store.config_mut::<HintGizmos>();
    config.render_layers = RenderLayers::layer(SHARED);
    config.line.width = 4.0;
    config.line.style = GizmoLineStyle::Dashed {
        gap_scale: 1.5,
        line_scale: 2.5,
    };
    config.depth_bias = -1.0;
}

/// How solid a warning is drawn, by its trust.
fn solid(trust: f64) -> f32 {
    FAINTEST + (1.0 - FAINTEST) * (trust as f32).clamp(0.0, 1.0)
}

/// The cages and rings, each frame.
pub fn draw(model: Res<Model>, time: Res<Time<Real>>, mut lines: Gizmos<HintGizmos>) {
    let (r, g, b) = COLOUR;
    for h in model.0.hints_now(time.elapsed_secs_f64()) {
        let colour = Color::srgba(r, g, b, solid(h.trust));
        let (x, y, tall) = (h.x as f32, h.y as f32, h.h as f32);
        lines.cube(
            turned(
                Transform::from_xyz(x, y, tall / 2.0)
                    .with_rotation(Quat::from_rotation_z(h.yaw as f32))
                    .with_scale(Vec3::new(h.l as f32, h.w as f32, tall)),
            ),
            colour,
        );
        let ring = h.sigma.min(RING_AT_MOST) as f32;
        lines.circle(
            Isometry3d::new(TURN * Vec3::new(x, y, 0.08), TURN),
            ring.max(h.l.hypot(h.w) as f32 / 2.0),
            colour,
        );
    }
}

/// The words over each, in the world view.
pub fn words(
    mut contexts: EguiContexts,
    model: Res<Model>,
    time: Res<Time<Real>>,
    cameras: Query<(&Camera, &GlobalTransform), With<overlay::WorldCamera>>,
) -> Result {
    let Ok((camera, eye)) = cameras.single() else {
        return Ok(());
    };
    let hints: Vec<Hinted> = model.0.hints_now(time.elapsed_secs_f64()).to_vec();
    if hints.is_empty() {
        return Ok(());
    }
    let ctx = contexts.ctx_mut()?;
    let (r, g, b) = COLOUR;
    let ink = Color::srgb(r, g, b).to_srgba().to_u8_array();
    let edge = egui::Color32::from_rgb(ink[0], ink[1], ink[2]);
    for h in &hints {
        let over = TURN * Vec3::new(h.x as f32, h.y as f32, h.h as f32 + 0.4);
        let Ok(spot) = camera.world_to_viewport(eye, over) else {
            continue; // behind the camera
        };
        egui::Area::new(egui::Id::new(("hint", &h.key)))
            .fixed_pos(egui::pos2(spot.x, spot.y))
            .pivot(egui::Align2::CENTER_BOTTOM)
            .interactable(false)
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(egui::Color32::from_white_alpha(235))
                    .stroke(egui::Stroke::new(2.0, edge))
                    .corner_radius(8.0)
                    .inner_margin(egui::Margin::symmetric(10, 4))
                    .show(ui, |ui| {
                        let said = egui::RichText::new(h.words())
                            .size(16.0)
                            .color(egui::Color32::from_rgb(40, 20, 40));
                        ui.add(egui::Label::new(said).extend());
                    });
            });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn less_trusted_is_fainter_but_never_unseen() {
        assert!(solid(0.6) > solid(0.3));
        assert!(solid(0.0) >= FAINTEST && solid(1.0) <= 1.0);
    }
}
