//! MeshForge — Features preview | v1.0.0 | Thursday 31 December 2026
//!
//! One worker at a time. Discard stale results before displaying indexed
//! edges, including when the user opens a different mesh during a scan.

use crate::{canvas::Canvas, settings::FeatureSettings};
use forge_field::features::{Source, detect};
use std::sync::mpsc::{self, Receiver, TryRecvError};

#[derive(Clone, Copy, PartialEq)]
struct Request {
    shape: u64,
    marks: u64,
    object: u32,
    settings: FeatureSettings,
}
type Edges = Vec<([u32; 2], Source)>;

#[derive(Default)]
pub struct Features {
    pub open: bool,
    worker: Option<(Request, Receiver<Edges>)>,
    shown: Option<Request>,
    pub counts: [usize; 3],
    pub failed: bool,
}

impl Features {
    pub fn pending(&self) -> bool {
        self.worker.is_some()
    }

    pub fn update(
        &mut self,
        canvas: &mut Canvas,
        marks: u64,
        settings: FeatureSettings,
        ctx: &egui::Context,
    ) {
        let request = canvas
            .mesh()
            .filter(|m| self.open && m.object_visible(m.active_object()))
            .map(|m| Request {
                shape: canvas.revision(),
                marks,
                object: m.active_object(),
                settings,
            });
        if self.shown != request && self.shown.take().is_some() {
            canvas.set_features(Vec::new());
            self.counts = [0; 3];
            self.failed = false;
        }
        if let Some((key, rx)) = &self.worker {
            let result = rx.try_recv();
            if matches!(result, Err(TryRecvError::Empty)) {
                return;
            }
            if Some(*key) == request {
                self.shown = request;
                match result {
                    Ok(edges) => {
                        for (_, source) in &edges {
                            self.counts[match source {
                                Source::Fold => 0,
                                Source::Tag => 1,
                                Source::Group => 2,
                            }] += 1;
                        }
                        canvas.set_features(edges);
                    }
                    Err(_) => self.failed = true,
                }
            }
            self.worker = None;
        }
        if request != self.shown
            && let Some(key) = request
        {
            let mesh = canvas.mesh().expect("requested mesh").clone();
            let (tx, rx) = mpsc::channel();
            let ctx = ctx.clone();
            std::thread::spawn(move || {
                let groups = settings.keep_groups.then_some(settings.smooth_groups);
                let _ = tx.send(detect(&mesh, settings.angle, groups));
                ctx.request_repaint();
            });
            self.worker = Some((key, rx));
        }
    }
}
