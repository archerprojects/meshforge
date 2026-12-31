//! MeshForge — Loop, Relax, Pole Move and Divide Edges controls | v1.0.0 | Thursday 31 December 2026
use super::{Command, Shell};
use forge_mesh::history::Edit;
use forge_repair::divide_edges;
use forge_repair::pole_move::PoleMove;
use forge_repair::slide_loop::SlideLoop;

use forge_retopo::{insert_loop::InsertLoop, relax::Relax};

enum Plan {
    Relax(Box<Relax>),
    Insert(Box<InsertLoop>),
    Loop(SlideLoop),
    Pole(PoleMove),
    Divide,
}
impl Tool {
    pub(super) fn command(&self) -> Command {
        match self.plan {
            Plan::Relax(_) => Command::RelaxOnSurface,
            Plan::Insert(_) => Command::InsertLoop,
            Plan::Loop(_) => Command::SlideLoop,
            Plan::Pole(_) => Command::PoleMove,
            Plan::Divide => Command::DivideEdges,
        }
    }
}

pub(super) struct Tool {
    plan: Plan,
    direction: usize,
    source: (u64, u64),
    amount: f64,
    edit: Option<Edit>,
    error: Option<&'static str>,
}

impl Shell {
    pub(super) fn open_slide(&mut self, command: Command) {
        if self.has_pending_preview() || self.fuse.open() {
            self.message = Some(("Apply Or Cancel The Current Preview First".into(), self.now));
            return;
        }
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let plan = if matches!(command, Command::InsertLoop | Command::RelaxOnSurface) {
            if self.canvas.draw_quads_tally() != (0, 0) {
                self.message = Some(("Finish the current drawing first".into(), self.now));
                return;
            }
            self.reference
                .clone()
                .ok_or("Open a reference surface first")
                .and_then(|r| {
                    if command == Command::RelaxOnSurface {
                        let features = self.settings.features;
                        let groups = features.keep_groups.then_some(features.smooth_groups);
                        Relax::prepare(mesh, r, features.angle, groups)
                            .map(|p| Plan::Relax(Box::new(p)))
                    } else {
                        InsertLoop::prepare(mesh, r).map(|p| Plan::Insert(Box::new(p)))
                    }
                })
        } else if command == Command::DivideEdges {
            if mesh.selected_edges().is_empty() {
                self.message = Some(("Select Edges To Divide".into(), self.now));
                return;
            }
            Ok(Plan::Divide)
        } else if command == Command::PoleMove {
            PoleMove::prepare(mesh).map(Plan::Pole)
        } else {
            SlideLoop::prepare(mesh).map(Plan::Loop)
        };
        match plan {
            Ok(plan) => {
                self.slide = Some(Tool {
                    plan,
                    direction: 0,
                    source: self.model_state(),
                    amount: 0.,
                    edit: None,
                    error: None,
                });
                if matches!(command, Command::InsertLoop | Command::RelaxOnSurface) {
                    self.measure_open = false;
                    self.canvas.set_measuring(false);
                    self.draw_quads_open = false;
                    self.canvas.set_drawing_quads(false);
                    self.preview_slide(50.);
                } else if command == Command::DivideEdges {
                    self.preview_slide(2.);
                }
            }
            Err(reason) => self.message = Some((reason.into(), self.now)),
        }
    }

    pub(super) fn cancel_slide(&mut self) {
        if self.slide.take().is_some() {
            self.canvas.voxel_preview(None);
        }
    }

    /// Whether an open slide tool has a previewed edit ready to apply — the
    /// Apply button's gate, so Enter confirms only when Apply would.
    pub(super) fn slide_ready(&self) -> bool {
        self.slide.as_ref().is_some_and(|t| t.edit.is_some())
    }

    pub(super) fn check_slide(&mut self) {
        if self
            .slide
            .as_ref()
            .is_some_and(|tool| tool.source != self.model_state())
        {
            self.cancel_slide();
            self.message = Some((
                "Selection Or Mesh Changed · Preview Cancelled".into(),
                self.now,
            ));
        }
    }

    fn preview_slide(&mut self, amount: f64) {
        self.check_slide();
        let (Some(tool), Some(mesh)) = (&mut self.slide, self.canvas.mesh()) else {
            return;
        };
        tool.amount = amount;
        tool.edit = None;
        tool.error = None;
        // The display-only buffer is shared with Voxel. Commands close
        // the other tool first. History and autosave retain the original.
        let display = if amount == 0. {
            None
        } else {
            let result = match &tool.plan {
                Plan::Relax(plan) => plan.preview(mesh, amount),
                Plan::Insert(plan) => plan.preview(mesh, amount),
                Plan::Divide => divide_edges::preview(mesh, amount as usize),
                Plan::Loop(plan) => plan.preview(mesh, amount),
                Plan::Pole(plan) => plan.preview(mesh, tool.direction, amount),
            };
            match result {
                Ok((display, edit)) => {
                    tool.edit = Some(edit);
                    Some(display)
                }
                Err(reason) => {
                    tool.error = Some(reason);
                    None
                }
            }
        };
        if matches!(tool.plan, Plan::Relax(_)) {
            self.canvas.relax_preview(display);
        } else {
            self.canvas.voxel_preview(display);
        }
    }

    pub(super) fn apply_slide(&mut self) {
        self.check_slide();
        let Some(edit) = self.slide.as_mut().and_then(|t| t.edit.take()) else {
            return;
        };
        let label = match self.slide.as_ref().map(Tool::command) {
            Some(Command::RelaxOnSurface) => "Surface Relaxed",
            Some(Command::InsertLoop) => "Loop Inserted",
            Some(Command::PoleMove) => "Pole Moved",
            Some(Command::DivideEdges) => "Edges Divided",
            _ => "Loop Slid",
        };
        self.cancel_slide();
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.message = Some((label.into(), self.now));
        }
    }

    pub(super) fn slide_inputs(&mut self, ui: &mut egui::Ui) {
        let Some(tool) = &mut self.slide else {
            return;
        };
        let mut changed = false;
        let low = match &tool.plan {
            Plan::Relax(_) => {
                ui.strong("Relax on Surface");
                ui.weak("Selected points, or the active object if nothing is selected. Boundaries and features stay fixed.");
                0.1
            }
            Plan::Insert(_) => {
                ui.strong("Insert Loop");
                ui.label("Position across the strip");
                0.1
            }
            Plan::Divide => {
                ui.strong("Divide Edges");
                2.
            }
            Plan::Loop(_) => {
                ui.strong("Slide Loop");
                -99.9
            }
            Plan::Pole(pole) => {
                ui.strong("Pole Move");
                ui.label(format!("{}-edge pole · Move toward edge", pole.degree()));
                ui.horizontal(|ui| {
                    for i in 0..pole.degree() {
                        changed |= ui
                            .selectable_value(&mut tool.direction, i, (i + 1).to_string())
                            .changed();
                    }
                });
                0.
            }
        };
        let mut amount = tool.amount;
        let slider = if matches!(tool.plan, Plan::Relax(_)) {
            egui::Slider::new(&mut amount, low..=100.)
                .suffix("%")
                .max_decimals(1)
                .text("Strength")
        } else if matches!(tool.plan, Plan::Divide) {
            egui::Slider::new(&mut amount, low..=divide_edges::MAX_SEGMENTS as f64)
                .integer()
                .text("Segments")
        } else {
            egui::Slider::new(&mut amount, low..=99.9)
                .suffix("%")
                .max_decimals(1)
        };
        changed |= ui.add(slider).changed();
        if changed {
            self.preview_slide(amount);
        }
        let Some(tool) = &self.slide else {
            return;
        };
        if let Some(error) = tool.error {
            ui.colored_label(ui.visuals().error_fg_color, error);
        } else if let Plan::Pole(_) = &tool.plan {
            if let Some(edit) = &tool.edit {
                let (_, a, b) = edit.moved[0];
                let distance = forge_geom::DVec3::from_array(a.map(f64::from))
                    .distance(forge_geom::DVec3::from_array(b.map(f64::from)));
                ui.weak(format!("{distance:.3} mm · Preview"));
            } else {
                ui.weak("Set distance to preview");
            }
        } else if let Some(edit) = &tool.edit {
            if matches!(tool.plan, Plan::Divide | Plan::Insert(_)) {
                ui.weak(format!(
                    "{} New Vertices · Preview",
                    edit.added_points.len()
                ));
            } else {
                ui.weak(format!("{} Vertices · Preview", edit.moved.len()));
            }
        } else {
            ui.weak("Slide toward either adjacent loop");
        }
        let ready = tool.edit.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(ready, egui::Button::new("Apply")).clicked() {
                self.apply_slide();
            }
            if ui.button("Cancel").clicked() {
                self.cancel_slide();
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        commands::{Command, command},
        paths::AppPaths,
    };
    use forge_mesh::raw::RawMesh;

    #[test]
    fn relax_preview_cancel_apply_undo_redo_and_stale_edit() {
        let root = std::env::temp_dir().join(format!("meshforge-relax-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = RawMesh::new("Uneven patch");
        for y in 0..3 {
            for x in 0..3 {
                m.add_vertex([if x == 1 && y == 1 { 0.5 } else { x as f32 }, y as f32, 0.]);
            }
        }
        for i in [0, 1, 3, 4] {
            m.add_face(&[i, i + 1, i + 4, i + 3]);
        }
        shell.show_mesh(m.clone());
        let cmd = command("Relax on Surface").unwrap();
        shell.run(cmd);
        assert_eq!(shell.slide.as_ref().unwrap().amount, 50.);
        shell.preview_slide(25.);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.cancel_slide();
        assert!(!shell.history.can_undo());
        shell.run(cmd);
        shell.preview_slide(75.);
        shell.apply_slide();
        let after = shell.canvas.mesh().unwrap().clone();
        assert_eq!(after.positions()[4], [0.875, 1., 0.]);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        shell.run(cmd);
        shell.canvas.edit_mesh(|mesh| {
            mesh.set_position(4, [0.9, 1., 0.]);
            true
        });
        shell.apply_slide();
        assert!(shell.slide.is_none());
        assert_eq!(shell.canvas.mesh().unwrap().positions()[4], [0.9, 1., 0.]);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn enter_applies_a_slide_tool_and_escape_cancels() {
        let root =
            std::env::temp_dir().join(format!("meshforge-slide-enter-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = RawMesh::new("Uneven patch");
        for y in 0..3 {
            for x in 0..3 {
                m.add_vertex([if x == 1 && y == 1 { 0.5 } else { x as f32 }, y as f32, 0.]);
            }
        }
        for i in [0, 1, 3, 4] {
            m.add_face(&[i, i + 1, i + 4, i + 3]);
        }
        shell.show_mesh(m.clone());
        let cmd = command("Relax on Surface").unwrap();
        let ctx = egui::Context::default();
        let key = |shell: &mut Shell, k: egui::Key| {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_max(
                    egui::pos2(0., 0.),
                    egui::pos2(1000., 800.),
                )),
                events: vec![egui::Event::Key {
                    key: k,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                }],
                focused: true,
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| shell.ui(ui));
            out.textures_delta.clear();
        };

        // Escape cancels a previewed slide (unchanged, now beside the Enter branch).
        shell.run(cmd);
        shell.preview_slide(75.);
        assert!(shell.slide_ready());
        key(&mut shell, egui::Key::Escape);
        assert!(shell.slide.is_none());
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        assert!(!shell.history.can_undo());

        // Enter applies the previewed slide, the Apply button's action.
        shell.run(cmd);
        shell.preview_slide(75.);
        assert!(shell.slide_ready());
        key(&mut shell, egui::Key::Enter);
        assert!(shell.slide.is_none(), "Enter applied the slide");
        assert!(shell.history.can_undo());
        assert_eq!(shell.canvas.mesh().unwrap().positions()[4], [0.875, 1., 0.]);

        // With no slide open, Enter is a harmless no-op.
        let applied = shell.canvas.mesh().unwrap().clone();
        assert!(!shell.slide_ready());
        key(&mut shell, egui::Key::Enter);
        assert_eq!(shell.canvas.mesh().unwrap(), &applied);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn insert_loop_preview_cancel_apply_undo_redo_and_stale_edit() {
        let root =
            std::env::temp_dir().join(format!("meshforge-insert-loop-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = forge_mesh::test_meshes::quad_box(2.);
        m.set_edge_selected(0, 1, true);
        shell.show_mesh(m.clone());
        let cmd = command("Insert Loop").unwrap();
        shell.run(cmd);
        assert_eq!(shell.slide.as_ref().unwrap().amount, 50.);
        shell.preview_slide(25.);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.cancel_slide();
        assert!(!shell.history.can_undo());
        shell.run(cmd);
        shell.preview_slide(75.);
        shell.apply_slide();
        let after = shell.canvas.mesh().unwrap().clone();
        assert_eq!(after.vertex_count(), 12);
        assert_eq!(after.selected_edges().len(), 4);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        shell.run(Command::Undo);
        shell.run(cmd);
        shell.canvas.edit_mesh(|mesh| {
            mesh.set_position(6, [1., 1., 2.1]);
            true
        });
        shell.apply_slide();
        assert!(shell.slide.is_none());
        assert_eq!(
            shell.canvas.mesh().unwrap().vertex_count(),
            m.vertex_count()
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn divide_edges_preview_cancel_apply_undo_redo_and_stale_edit() {
        let root =
            std::env::temp_dir().join(format!("meshforge-divide-edges-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = forge_mesh::test_meshes::quad_box(2.);
        m.set_edge_selected(0, 1, true);
        shell.show_mesh(m.clone());
        let cmd = command("Divide Edges").unwrap();
        shell.run(cmd);
        assert_eq!(
            shell
                .slide
                .as_ref()
                .unwrap()
                .edit
                .as_ref()
                .unwrap()
                .added_points
                .len(),
            1
        );
        shell.preview_slide(4.);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.cancel_slide();
        assert!(!shell.history.can_undo());
        shell.run(cmd);
        shell.preview_slide(3.);
        shell.apply_slide();
        let after = shell.canvas.mesh().unwrap().clone();
        assert_eq!(after.vertex_count(), m.vertex_count() + 2);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        shell.run(cmd);
        shell.canvas.edit_mesh(|mesh| {
            mesh.set_position(6, [1., 1., 2.1]);
            true
        });
        shell.apply_slide();
        assert!(shell.slide.is_none());
        assert_eq!(
            shell.canvas.mesh().unwrap().vertex_count(),
            after.vertex_count()
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn pole_move_preview_switch_cancel_apply_undo_and_stale_edit() {
        let root = std::env::temp_dir().join(format!("meshforge-pole-move-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = forge_mesh::test_meshes::quad_box(2.);
        m.set_point_selected(0, true);
        shell.show_mesh(m.clone());
        let cmd = command("Pole Move").unwrap();
        assert_ne!(cmd, command("Move Poles").unwrap());
        let initial = shell.model_state();
        shell.run(cmd);
        shell.preview_slide(15.);
        assert!(shell.slide.as_ref().unwrap().edit.is_some());
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.preview_slide(100.);
        shell.apply_slide();
        assert_eq!(shell.model_state(), initial);
        shell.preview_slide(25.);
        shell.run(Command::SlideLoop);
        assert!(shell.slide.is_none());
        assert_eq!(shell.model_state(), initial);
        shell.run(cmd);
        shell.slide.as_mut().unwrap().direction = 1;
        shell.preview_slide(25.);
        shell.apply_slide();
        let after = shell.canvas.mesh().unwrap().clone();
        assert_ne!(after.positions()[0], m.positions()[0]);
        assert_eq!(after.triangles(), m.triangles());
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        assert!(!shell.history.can_undo());
        shell.run(cmd);
        shell.preview_slide(30.);
        shell.cancel_slide();
        assert!(shell.history.can_redo());
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        shell.run(cmd);
        shell.preview_slide(10.);
        shell.canvas.edit_mesh(|m| {
            m.set_position(6, [1., 1., 2.1]);
            true
        });
        shell.apply_slide();
        assert!(shell.slide.is_none());
        assert_eq!(
            shell.canvas.mesh().unwrap().positions()[0],
            after.positions()[0]
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn slide_loop_command_preview_cancel_apply_undo_redo_and_stale_source() {
        let root = std::env::temp_dir().join(format!("meshforge-slide-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = RawMesh::new("strip");
        for y in [-1., 0., 1.] {
            for x in [0., 1.] {
                m.add_vertex([x, y, 0.]);
            }
        }
        m.add_face(&[0, 1, 3, 2]);
        m.add_face(&[2, 3, 5, 4]);
        m.set_edge_selected(2, 3, true);
        shell.show_mesh(m.clone());
        let cmd = command("Slide Loop").unwrap();
        let initial = shell.model_state();
        shell.decimate_previewing = true;
        shell.run(cmd);
        assert!(shell.slide.is_none());
        shell.decimate_previewing = false;
        shell.run(cmd);
        shell.preview_slide(25.);
        assert!(shell.slide.as_ref().unwrap().edit.is_some());
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.preview_slide(100.);
        assert!(shell.slide.as_ref().unwrap().edit.is_none());
        shell.apply_slide();
        assert_eq!(shell.model_state(), initial);
        shell.preview_slide(10.);
        shell.cancel_slide();
        assert_eq!(shell.model_state(), initial);
        assert!(!shell.history.can_undo());
        shell.run(cmd);
        shell.preview_slide(50.);
        shell.preview_slide(-25.);
        shell.apply_slide();
        let after = shell.canvas.mesh().unwrap().clone();
        assert_eq!(after.positions()[2], [0., -0.25, 0.]);
        assert_eq!(after.positions()[3], [1., -0.25, 0.]);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        assert!(!shell.history.can_undo());
        shell.run(cmd);
        shell.preview_slide(40.);
        shell.run(cmd);
        assert!(shell.slide.is_none());
        assert!(shell.history.can_redo());
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        shell.run(cmd);
        shell.preview_slide(30.);
        shell.canvas.edit_mesh(|m| {
            m.set_position(0, [-1., -1., 0.]);
            true
        });
        shell.apply_slide();
        assert!(shell.slide.is_none());
        assert_eq!(
            shell.canvas.mesh().unwrap().positions()[2],
            after.positions()[2]
        );
        shell.run(cmd);
        shell.preview_slide(10.);
        shell.show_mesh(m.clone());
        assert!(shell.slide.is_none());
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }
}
