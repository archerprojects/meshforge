//! MeshForge — density brush | v1.0.0 | Thursday 31 December 2026
//!
//! Keep preview values separate from the raw mesh until release. The
//! background surface belongs to one mesh revision and object configuration.

use crate::settings::BrushSettings;
use egui::Pos2;
use forge_field::density::{Mode, Stroke, Surface};
use forge_mesh::{
    history::{Edit, History},
    raw::RawMesh,
};
use std::sync::mpsc::{self, Receiver, TryRecvError};

/// SculptWerks werks-input/spacing.rs adapted to egui points. Carry the
/// distance since the last dab across event and frame boundaries.
#[derive(Default)]
pub(crate) struct Spacer {
    last: Option<Pos2>,
    since: f64,
}
impl Spacer {
    pub(crate) fn push(&mut self, p: Pos2, spacing: f64, out: &mut Vec<Pos2>) {
        let Some(a) = self.last.replace(p) else {
            out.push(p);
            return;
        };
        let d = p - a;
        let len = f64::from(d.x).hypot(f64::from(d.y));
        if len == 0. {
            return;
        }
        let mut along = spacing - self.since;
        while along <= len {
            out.push(a + d * (along / len) as f32);
            along += spacing;
        }
        self.since = len - (along - spacing);
    }
}

/// Preserve all pointer motion between frames for both Brush and Paths.
pub(crate) fn pointer_samples(ui: &egui::Ui) -> Vec<Pos2> {
    ui.input(|i| {
        let mut points = Vec::new();
        for event in &i.events {
            match event {
                egui::Event::PointerButton {
                    button: egui::PointerButton::Primary,
                    pressed: true,
                    ..
                } => points.clear(),
                egui::Event::PointerMoved(p) => points.push(*p),
                egui::Event::PointerButton {
                    button: egui::PointerButton::Primary,
                    pressed: false,
                    pos,
                    ..
                } => {
                    points.push(*pos);
                    break;
                }
                _ => {}
            }
        }
        points
    })
}

type Key = (u64, u64, u32);
#[derive(Default)]
pub struct Brush {
    pub open: bool,
    pub mode: Mode,
    pub settings: BrushSettings,
    pub surface: Option<Surface>,
    pub failed: bool,
    key: Option<Key>,
    worker: Option<(Key, Receiver<Surface>)>,
    paint_revision: u64,
    preview: Vec<f32>,
    stroke: Option<Stroke>,
    spacer: Spacer,
    spacing: f64,
    pub pending: Option<Edit>,
}

impl Brush {
    pub fn map(&self) -> Option<&[f32]> {
        (self.open && self.surface.is_some()).then_some(&self.preview)
    }

    pub fn invalidate(&mut self) {
        self.key = None;
        self.surface = None;
        self.preview = Vec::new();
        self.stroke = None;
        self.pending = None;
        self.failed = false;
    }

    pub fn prepare(
        &mut self,
        mesh: Option<&RawMesh>,
        revision: u64,
        paths: bool,
        history: &History,
        ctx: &egui::Context,
    ) -> bool {
        let mesh = mesh.filter(|m| {
            (self.open || paths)
                && m.object_visible(m.active_object())
                && !m.object_locked(m.active_object())
        });
        let wanted = mesh.map(|m| (revision, history.object_revision(), m.active_object()));
        let mut dirty = false;
        if !self.open && !self.preview.is_empty() {
            self.preview = Vec::new();
            self.stroke = None;
            dirty = true;
        }
        if self.key != wanted {
            self.invalidate();
            self.key = wanted;
            dirty = true;
        }
        if let Some((key, rx)) = &self.worker {
            let result = rx.try_recv();
            if matches!(result, Err(TryRecvError::Empty)) {
                return dirty;
            }
            if wanted == Some(*key) {
                match result {
                    Ok(s) => {
                        self.surface = Some(s);
                        dirty = true;
                    }
                    Err(_) => self.failed = true,
                }
            }
            self.worker = None;
        }
        if let (Some(key), Some(m)) = (wanted, mesh) {
            if self.surface.is_none() && !self.failed {
                let (tx, rx) = mpsc::channel();
                let snapshot = m.clone();
                let ctx = ctx.clone();
                std::thread::spawn(move || {
                    let _ = tx.send(Surface::build(&snapshot));
                    ctx.request_repaint();
                });
                self.worker = Some((key, rx));
            }
            if self.open
                && self.surface.is_some()
                && (dirty
                    || self.preview.is_empty()
                    || self.paint_revision != history.paint_revision())
            {
                self.paint_revision = history.paint_revision();
                self.restore(m);
                dirty = true;
            }
        }
        dirty
    }
    fn restore(&mut self, mesh: &RawMesh) {
        self.stroke = None;
        self.preview = (0..mesh.vertex_count() as u32)
            .map(|v| mesh.density(v))
            .collect();
    }
    pub fn cancel(&mut self, mesh: &RawMesh) -> bool {
        if self.stroke.is_none() {
            return false;
        }
        self.restore(mesh);
        true
    }
    pub fn painting(&self) -> bool {
        self.stroke.is_some()
    }
    pub fn begin(&mut self, radius_px: f64) {
        self.spacer = Spacer::default();
        self.spacing = (radius_px * 0.25).max(0.5);
        self.stroke = Some(Stroke::new(
            self.mode,
            self.settings.diameter * 0.5,
            self.settings.strength / 100.,
        ));
    }
    pub fn samples(&mut self, p: Pos2, out: &mut Vec<Pos2>) {
        self.spacer.push(p, self.spacing, out);
    }
    pub fn dab(&mut self, mesh: &RawMesh, hit: forge_geom::pick::RayHit) -> bool {
        if let (Some(stroke), Some(surface)) = (&mut self.stroke, &self.surface) {
            return stroke.dab(surface, mesh, &mut self.preview, hit.triangle, hit.point);
        }
        false
    }
    pub fn finish(&mut self, mesh: &RawMesh) {
        if let Some(stroke) = self.stroke.take() {
            let edit = stroke.finish(mesh, &self.preview);
            if !edit.is_empty() {
                self.pending = Some(edit);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn dab_spacing_survives_frame_boundaries() {
        let mut spacer = Spacer::default();
        let mut out = Vec::new();
        for x in [0., 1., 1., 2.5, 6.] {
            spacer.push(Pos2::new(x, 1.), 2., &mut out);
        }
        assert_eq!(
            out.iter().map(|p| p.x).collect::<Vec<_>>(),
            [0., 2., 4., 6.]
        );
    }
}
