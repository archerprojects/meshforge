//! MeshForge — Strip, Grid and Contour strokes | v1.0.0 | Thursday 31 December 2026
use super::*;
use crate::brush::{Spacer, pointer_samples};
use crate::commands::Command;
use forge_geom::DMat4;
use forge_retopo::{contours, draw::Reference, grid, strip};

// Cell warnings reuse the pole dot colours: three sides blue, five magenta;
// any other non-quad cell is flagged amber with its side count.
const THREE: Color32 = Color32::from_rgb(0, 103, 191);
const FIVE: Color32 = Color32::from_rgb(169, 45, 118);
const OTHER: Color32 = Color32::from_rgb(214, 122, 24);

pub(super) struct Strip {
    source: (u64, u64),
    tool: Command,
    count: usize,
    first_loop: Vec<DVec3>,
    view: DMat4,
    width: f64,
    spacing: f64,
    paths: Vec<Vec<DVec3>>,
    drag: Option<(Spacer, Vec<DVec3>)>,
    preview: Option<RawMesh>,
    error: Option<&'static str>,
    // Grid Strokes editing (M16). Draw is the default; Edit selects, moves and
    // deletes individual strokes already drawn.
    edit: bool,
    selected: Option<usize>,
    // The stroke being dragged: its index, the point index, and a working copy
    // edited in place until the drag commits, so an interrupted drag cancels.
    moving: Option<(usize, usize, Vec<DVec3>)>,
    // Snapshots of `paths` taken before each committed edit, for local undo.
    undo_stack: Vec<Vec<Vec<DVec3>>>,
    // Cells that are not quads (three-, five- or other-sided), shown as dots.
    marks: Vec<grid::Mark>,
    // Evenly spaced loops inserted between the strokes, subdividing each quad.
    divisions: usize,
}

impl Strip {
    fn rebuild(&mut self, c: &Canvas) {
        self.error = None;
        self.preview = None;
        self.first_loop.clear();
        self.marks.clear();
        if self.paths.is_empty() || (self.tool == Command::GridStrokes && self.paths.len() < 3) {
            return;
        }
        let (Some(mesh), Some(pick)) = (&c.mesh, &c.pick) else {
            self.error = Some("Preparing surface");
            return;
        };
        let reference = Reference::new(&pick.bvh, mesh.positions(), &pick.triangles);
        let allowed = |t: usize| {
            let f = pick.faces[t] as usize;
            mesh.face_visible(f) && mesh.object_of(f) == mesh.active_object()
        };
        if self.tool == Command::Contours {
            if self.paths.len() == 1 {
                match contours::sample(&reference, &self.paths[0], self.count, &allowed) {
                    Ok(points) => self.first_loop = points,
                    Err(e) => self.error = Some(e),
                }
                return;
            }
            match contours::build(&reference, &self.paths, self.count, allowed) {
                Ok(m) => self.preview = Some(m),
                Err(e) => self.error = Some(e),
            }
        } else if self.tool == Command::GridStrokes {
            // Quads come from the four-sided cells; other cells become marks.
            match grid::build(&reference, &self.paths, self.view, self.divisions, allowed) {
                Ok(g) => {
                    self.marks = g.marks;
                    if g.mesh.face_count() > 0 {
                        self.preview = Some(g.mesh);
                    }
                }
                Err(e) => self.error = Some(e),
            }
        } else {
            match strip::build(&reference, &self.paths, self.width, self.spacing, allowed) {
                Ok(m) => self.preview = Some(m),
                Err(e) => self.error = Some(e),
            }
        }
    }

    fn undo(&mut self, c: &Canvas) {
        // An in-progress draw or edit is cancelled first and commits nothing.
        if self.drag.take().is_some() || self.moving.take().is_some() {
            self.rebuild(c);
            return;
        }
        // In Edit mode step back through committed stroke edits; otherwise drop
        // the last drawn stroke, as Draw mode always has.
        if let Some(prev) = self.undo_stack.pop() {
            self.paths = prev;
            if self.selected.is_some_and(|i| i >= self.paths.len()) {
                self.selected = None;
            }
        } else {
            self.paths.pop();
        }
        self.rebuild(c);
    }

    /// A screen position reprojected onto the active, visible reference surface.
    fn reproject(c: &Canvas, p: Pos2) -> Option<DVec3> {
        let h = c.surface_hit(c.ndc(p), c.aspect())?;
        let mesh = c.mesh.as_ref()?;
        let f = c.pick.as_ref()?.faces[h.triangle as usize] as usize;
        (mesh.object_of(f) == mesh.active_object()).then_some(h.point)
    }

    /// The nearest stroke point to `p` within a grip radius: (stroke, point).
    fn nearest_handle(&self, c: &Canvas, p: Pos2) -> Option<(usize, usize)> {
        let mut best: Option<(usize, usize, f32)> = None;
        for (si, path) in self.paths.iter().enumerate() {
            for (pi, &q) in path.iter().enumerate() {
                if let Some(proj) = c.project(q) {
                    let d = proj.distance(p);
                    if d <= 8. && best.is_none_or(|b| d < b.2) {
                        best = Some((si, pi, d));
                    }
                }
            }
        }
        best.map(|(s, p, _)| (s, p))
    }

    /// The nearest stroke to `p`, picked on any of its segments within range.
    fn nearest_stroke(&self, c: &Canvas, p: Pos2) -> Option<usize> {
        let mut best: Option<(usize, f32)> = None;
        for (si, path) in self.paths.iter().enumerate() {
            for w in path.windows(2) {
                if let (Some(a), Some(b)) = (c.project(w[0]), c.project(w[1])) {
                    let d = crate::select::segment_distance(p, a, b);
                    if d <= 8. && best.is_none_or(|x| d < x.1) {
                        best = Some((si, d));
                    }
                }
            }
        }
        best.map(|(s, _)| s)
    }

    fn delete_selected(&mut self, c: &Canvas) {
        if let Some(i) = self.selected.filter(|&i| i < self.paths.len()) {
            self.undo_stack.push(self.paths.clone());
            self.paths.remove(i);
            self.selected = None;
            self.rebuild(c);
        }
    }

    /// Edit interaction for Grid Strokes: drag a point to move it, right-click a
    /// point to remove it, click a stroke to select it. Never touches the mesh.
    fn edit_input(&mut self, c: &Canvas, ui: &Ui, response: &egui::Response) {
        let primary = egui::PointerButton::Primary;
        // Grid Strokes and Strip from Stroke are hand-drawn, so their points
        // move and delete; a Contour loop is a resampled surface section,
        // meaningful only whole, so Contours Edit mode selects and deletes
        // loops but never points.
        let points = self.tool != Command::Contours;
        if response.drag_started_by(primary)
            && let Some(origin) = ui.input(|i| i.pointer.press_origin())
        {
            if points && let Some((si, pi)) = self.nearest_handle(c, origin) {
                self.selected = Some(si);
                self.moving = Some((si, pi, self.paths[si].clone()));
            } else if let Some(si) = self.nearest_stroke(c, origin) {
                self.selected = Some(si);
            }
        }
        if self.moving.is_some() {
            if let Some(point) = response
                .interact_pointer_pos()
                .and_then(|p| Self::reproject(c, p))
            {
                let (_, pi, work) = self.moving.as_mut().unwrap();
                work[*pi] = point;
            }
            if response.drag_stopped_by(primary) || !ui.input(|i| i.pointer.primary_down()) {
                let (si, _, work) = self.moving.take().unwrap();
                self.undo_stack.push(self.paths.clone());
                self.paths[si] = work;
                self.rebuild(c);
            }
            return;
        }
        if points
            && response.clicked_by(egui::PointerButton::Secondary)
            && !ui.input(|i| i.modifiers.shift)
            && let Some(p) = response.interact_pointer_pos()
            && let Some((si, pi)) = self.nearest_handle(c, p)
        {
            self.undo_stack.push(self.paths.clone());
            self.paths[si].remove(pi);
            if self.paths[si].len() < 2 {
                self.paths.remove(si);
                self.selected = None;
            } else {
                self.selected = Some(si);
            }
            self.rebuild(c);
            return;
        }
        if response.clicked_by(primary)
            && let Some(p) = response.interact_pointer_pos()
            && let Some(si) = self.nearest_stroke(c, p)
        {
            self.selected = Some(si);
        }
    }

    fn add_contour(&mut self, c: &Canvas, path: &[DVec3]) -> Result<(), &'static str> {
        if self.paths.len() >= contours::MAX_LOOPS {
            return Err("Contour limit reached");
        }
        if path.len() < 2 {
            return Err("Drag across a visible surface");
        }
        let anchor = path[path.len() / 2];
        let ndc = c
            .camera
            .project(anchor, c.aspect())
            .ok_or("Surface outside view")?;
        let (_, ray) = c.camera.ray(ndc, c.aspect());
        let normal = (path[path.len() - 1] - path[0])
            .cross(ray)
            .try_normalize()
            .ok_or("Draw a longer stroke")?;
        let mesh = c.mesh().ok_or("Open a reference surface first")?;
        let section = forge_analyse::section::active_section(mesh, anchor, normal);
        let ring = contours::trace(&section.segments, anchor)?;
        self.paths.push(ring);
        self.rebuild(c);
        Ok(())
    }

    fn input(&mut self, c: &Canvas, ui: &Ui, response: &egui::Response) {
        let primary = egui::PointerButton::Primary;
        if !ui.input(|i| i.focused) || c.nav != NavTool::None {
            self.drag = None;
            self.moving = None;
            return;
        }
        if self.edit {
            self.edit_input(c, ui, response);
            return;
        }
        if response.clicked_by(egui::PointerButton::Secondary) && !ui.input(|i| i.modifiers.shift) {
            self.undo(c);
            return;
        }
        let mut samples = Vec::new();
        if response.drag_started_by(primary) {
            self.error = None;
            if self.tool == Command::GridStrokes && self.paths.is_empty() {
                self.view = c.camera.view_proj(c.aspect(), DVec3::ZERO);
            }
            let mut spacer = Spacer::default();
            if let Some(p) = ui.input(|i| i.pointer.press_origin()) {
                spacer.push(p, 2., &mut samples);
            }
            self.drag = Some((spacer, Vec::new()));
        }
        let Some((spacer, path)) = &mut self.drag else {
            return;
        };
        let end = response.drag_stopped_by(primary) || !ui.input(|i| i.pointer.primary_down());
        for p in pointer_samples(ui) {
            spacer.push(p, 2., &mut samples);
        }
        if end && let Some(p) = response.interact_pointer_pos() {
            samples.push(p);
        }
        for p in samples {
            let hit = c.surface_hit(c.ndc(p), c.aspect()).filter(|h| {
                let mesh = c.mesh.as_ref().unwrap();
                let f = c.pick.as_ref().unwrap().faces[h.triangle as usize] as usize;
                mesh.object_of(f) == mesh.active_object()
            });
            let Some(h) = hit else {
                if self.tool == Command::Contours {
                    continue;
                }
                self.error = Some("Stroke left the active surface · Draw again");
                self.drag = None;
                return;
            };
            if path.last().is_none_or(|q| q.distance(h.point) > 1e-6) {
                path.push(h.point);
            }
        }
        if end {
            let (_, path) = self.drag.take().unwrap();
            if self.tool == Command::Contours {
                if let Err(reason) = self.add_contour(c, &path) {
                    self.error = Some(reason);
                }
            } else if self.tool == Command::GridStrokes
                && (self.paths.len() >= 130
                    || self.paths.iter().map(Vec::len).sum::<usize>() + path.len() > 65536)
            {
                self.error = Some("Grid limit reached · Undo or clear strokes");
            } else if path.len() > 1 {
                self.paths.push(path);
                self.rebuild(c);
            }
            ui.ctx().request_repaint();
        }
    }

    fn draw(&self, c: &Canvas, ui: &Ui) {
        let painter = ui.painter_at(c.rect);
        let line = |a, b, color| {
            if let (Some(a), Some(b)) = (c.project(a), c.project(b)) {
                painter.line_segment([a, b], Stroke::new(1.8, color));
            }
        };
        let editing = self.edit;
        let active = Color32::from_rgb(255, 167, 35);
        let handle = |q: DVec3| {
            if let Some(p) = c.project(q) {
                painter.circle(p, 4., Color32::WHITE, Stroke::new(1.5, Color32::BLACK));
            }
        };
        if !self.first_loop.is_empty() {
            for (i, &p) in self.first_loop.iter().enumerate() {
                line(
                    p,
                    self.first_loop[(i + 1) % self.first_loop.len()],
                    MEASURE_DOT,
                );
                if let Some(pos) = c.project(p) {
                    painter.circle_filled(pos, 2.5, MEASURE_DOT);
                }
            }
        } else if let Some(m) = &self.preview
            && !editing
        {
            for f in 0..m.face_count() {
                for [a, b] in selection::face_edges(m.face(f)) {
                    line(point_of(m, a), point_of(m, b), MEASURE_DOT);
                }
            }
        } else {
            // Edit mode keeps the strokes visible so they can be worked on; the
            // stroke under an active drag is drawn from its working copy below.
            for (si, path) in self.paths.iter().enumerate() {
                if let Some((ms, _, _)) = &self.moving
                    && *ms == si
                {
                    continue;
                }
                let selected = editing && self.selected == Some(si);
                // Non-selected: normal while a Grid Strokes draw is valid, and
                // while editing either tool with no error; red otherwise. This
                // leaves draw-mode colours unchanged and keeps edited Contour
                // loops from all reading as an error.
                let color = if selected {
                    active
                } else if self.error.is_none() && (editing || self.tool == Command::GridStrokes) {
                    MEASURE_DOT
                } else {
                    Color32::LIGHT_RED
                };
                for w in path.windows(2) {
                    line(w[0], w[1], color);
                }
                // Per-point handles only where points are editable (the
                // hand-drawn tools, not the derived Contour loops).
                if selected && self.tool != Command::Contours {
                    for &q in path {
                        handle(q);
                    }
                }
            }
        }
        if let Some((_, _, work)) = &self.moving {
            for w in work.windows(2) {
                line(w[0], w[1], active);
            }
            for &q in work {
                handle(q);
            }
        }
        if let Some((_, path)) = &self.drag {
            for w in path.windows(2) {
                line(w[0], w[1], Color32::WHITE);
            }
        }
        // Warn on every non-quad cell with a dot at its centre: blue 3,
        // magenta 5, amber for any other count.
        for m in &self.marks {
            if let Some(pos) = c.project(m.point) {
                let (color, label) = match m.sides {
                    3 => (THREE, "3".to_string()),
                    5 => (FIVE, "5".to_string()),
                    n => (OTHER, n.to_string()),
                };
                painter.circle_filled(pos, 6., color);
                painter.text(
                    pos,
                    egui::Align2::CENTER_CENTER,
                    label,
                    egui::FontId::proportional(10.),
                    Color32::WHITE,
                );
            }
        }
    }
}

impl Canvas {
    pub fn open_strip(&mut self, source: (u64, u64)) -> Result<(), &'static str> {
        self.open_strokes(source, Command::StripFromStroke)
    }
    pub fn open_grid(&mut self, source: (u64, u64)) -> Result<(), &'static str> {
        self.open_strokes(source, Command::GridStrokes)
    }
    pub fn open_contours(&mut self, source: (u64, u64)) -> Result<(), &'static str> {
        self.open_strokes(source, Command::Contours)
    }
    pub fn stroke_tool(&self) -> Option<Command> {
        self.strip.as_ref().map(|s| s.tool)
    }
    fn open_strokes(&mut self, source: (u64, u64), tool: Command) -> Result<(), &'static str> {
        let m = self.mesh.as_ref().ok_or("Open a reference mesh first")?;
        let obj = m.active_object();
        if m.object_locked(obj)
            || !m.object_visible(obj)
            || !(0..m.face_count()).any(|f| m.face_visible(f) && m.object_of(f) == obj)
        {
            return Err("Choose a visible unlocked surface");
        }
        self.set_select(None);
        self.nav = NavTool::None;
        let size = (self.mesh_size / 40.).max(0.01);
        self.strip = Some(Strip {
            source,
            tool,
            count: 16,
            first_loop: Vec::new(),
            view: DMat4::IDENTITY,
            width: size,
            spacing: size,
            paths: Vec::new(),
            drag: None,
            preview: None,
            error: None,
            edit: false,
            selected: None,
            moving: None,
            undo_stack: Vec::new(),
            marks: Vec::new(),
            divisions: 0,
        });
        Ok(())
    }

    pub fn strip_source(&self) -> Option<(u64, u64)> {
        self.strip.as_ref().map(|s| s.source)
    }
    /// Whether the active strip can be applied now — the Apply button's gate,
    /// without consuming the strip. Enter confirms only when this holds, so an
    /// unapplyable grid stays editable (`strip_edit` otherwise takes the strip
    /// even when it returns `None`).
    pub fn strip_applicable(&self, source: (u64, u64)) -> bool {
        self.strip.as_ref().is_some_and(|s| {
            s.source == source && s.preview.is_some() && s.drag.is_none() && s.error.is_none()
        })
    }
    pub fn close_strip(&mut self) {
        self.strip = None;
    }
    pub fn strip_undo(&mut self) {
        if let Some(mut s) = self.strip.take() {
            s.undo(self);
            self.strip = Some(s);
        }
    }

    /// Open a Grid Strokes session at `source` and draw a 2×2 quad grid on the
    /// active mesh, leaving an applicable strip (preview set, no error). Used by
    /// the shell's Enter-confirms tests, which cannot reach the private pick,
    /// rect and draw path. The screen band `[230, 250, 270]` is the one the
    /// grid draw tests prove meshes to four quads on a `quad_box`.
    #[cfg(test)]
    pub(crate) fn stage_test_grid(&mut self, ctx: &egui::Context, source: (u64, u64)) {
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        self.rect = screen;
        self.zoom_extents();
        self.pick = Some(self.building.take().unwrap().recv().unwrap());
        self.open_grid(source).unwrap();
        let frame = |c: &mut Canvas, events: Vec<egui::Event>| {
            let mut out = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| c.ui(ui),
            );
            out.textures_delta.clear();
        };
        let button = |pos, pressed| egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed,
            modifiers: egui::Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![egui::Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![egui::Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(self, vec![]);
        for y in [230., 250., 270.] {
            drag(self, pos2(200., y), pos2(300., y));
        }
        for x in [230., 250., 270.] {
            drag(self, pos2(x, 200.), pos2(x, 300.));
        }
    }

    pub(super) fn strip_input(&mut self, ui: &Ui, response: &egui::Response) {
        if let Some(mut s) = self.strip.take() {
            s.input(self, ui, response);
            self.strip = Some(s);
        }
    }
    pub(super) fn draw_strip(&self, ui: &Ui) {
        if let Some(s) = &self.strip {
            s.draw(self, ui);
        }
    }

    /// Return true only on an explicit Apply.
    pub fn strip_controls(&mut self, ui: &mut Ui) -> bool {
        let Some(mut s) = self.strip.take() else {
            return false;
        };
        if s.tool == Command::Contours {
            ui.strong("Contours");
            let was = s.edit;
            let has = !s.paths.is_empty();
            ui.horizontal(|ui| {
                ui.selectable_value(&mut s.edit, false, "Draw");
                ui.add_enabled_ui(has, |ui| {
                    ui.selectable_value(&mut s.edit, true, "Edit");
                });
            });
            if s.edit != was {
                s.drag = None;
                s.moving = None;
            }
            if s.edit {
                if let Some(i) = s.selected.filter(|&i| i < s.paths.len()) {
                    ui.label(format!("Selected · Loop {}", i + 1));
                    if ui.button("Delete Loop").clicked() {
                        s.delete_selected(self);
                    }
                    ui.weak(
                        "Click a loop to select it. Delete Loop removes it and rejoins the rest.",
                    );
                } else {
                    ui.weak("Click a loop to select it, then Delete Loop to remove it.");
                }
            } else {
                ui.weak("Drag across a rounded surface. Draw a second loop to form quads. Right-click to undo.");
            }
            if ui
                .add(
                    egui::Slider::new(&mut s.count, 3..=contours::MAX_POINTS)
                        .text("Vertices per loop"),
                )
                .changed()
            {
                s.rebuild(self);
            }
            if s.preview.is_none() {
                ui.label(format!("Loops · {}", s.paths.len()));
            }
        } else if s.tool == Command::GridStrokes {
            ui.strong("Grid Strokes");
            let was = s.edit;
            let has = !s.paths.is_empty();
            ui.horizontal(|ui| {
                ui.selectable_value(&mut s.edit, false, "Draw");
                ui.add_enabled_ui(has, |ui| {
                    ui.selectable_value(&mut s.edit, true, "Edit");
                });
            });
            if s.edit != was {
                s.drag = None;
                s.moving = None;
            }
            if s.edit {
                if let Some(i) = s.selected.filter(|&i| i < s.paths.len()) {
                    ui.label(format!("Selected · Stroke {}", i + 1));
                    if ui.button("Delete Stroke").clicked() {
                        s.delete_selected(self);
                    }
                    ui.weak("Drag a point to move it. Right-click a point to remove it. Click a stroke to select it.");
                } else {
                    ui.weak("Click a stroke to select it, then drag a point to move it or right-click a point to remove it.");
                }
            } else {
                ui.weak("Draw crossing strokes. Four-sided cells become quads; three- and five-sided cells are marked with a dot. Right-click to undo.");
            }
            ui.horizontal(|ui| {
                ui.label("Divisions")
                    .on_hover_text("Evenly spaced loops inserted between the strokes.");
                if ui
                    .add(
                        egui::DragValue::new(&mut s.divisions)
                            .range(0..=10)
                            .speed(0.05),
                    )
                    .changed()
                {
                    s.rebuild(self);
                }
            });
            if s.preview.is_none() {
                ui.label(format!("Strokes · {}", s.paths.len()));
            }
            if !s.marks.is_empty() {
                let three = s.marks.iter().filter(|m| m.sides == 3).count();
                let five = s.marks.iter().filter(|m| m.sides == 5).count();
                let other = s.marks.len() - three - five;
                let mut parts = Vec::new();
                if three > 0 {
                    parts.push(format!("3-sided · {three}"));
                }
                if five > 0 {
                    parts.push(format!("5-sided · {five}"));
                }
                if other > 0 {
                    parts.push(format!("other · {other}"));
                }
                ui.colored_label(
                    ui.visuals().warn_fg_color,
                    format!("Irregular cells — {}", parts.join("   ")),
                );
            }
        } else {
            ui.strong("Strip from Stroke");
            let was = s.edit;
            let has = !s.paths.is_empty();
            ui.horizontal(|ui| {
                ui.selectable_value(&mut s.edit, false, "Draw");
                ui.add_enabled_ui(has, |ui| {
                    ui.selectable_value(&mut s.edit, true, "Edit");
                });
            });
            if s.edit != was {
                s.drag = None;
                s.moving = None;
            }
            if s.edit {
                if let Some(i) = s.selected.filter(|&i| i < s.paths.len()) {
                    ui.label(format!("Selected · Stroke {}", i + 1));
                    if ui.button("Delete Stroke").clicked() {
                        s.delete_selected(self);
                    }
                    ui.weak("Drag a point to move it. Right-click a point to remove it. Click a stroke to select it.");
                } else {
                    ui.weak("Click a stroke to select it, then drag a point to move it or right-click a point to remove it.");
                }
            } else {
                ui.weak("Drag along the surface. Right-click to undo a stroke.");
            }
            let mut changed = false;
            for (label, value) in [("Width", &mut s.width), ("Spacing", &mut s.spacing)] {
                ui.horizontal(|ui| {
                    ui.label(label);
                    let speed = (*value / 60.).max(0.001);
                    changed |= ui
                        .add(
                            egui::DragValue::new(value)
                                .speed(speed)
                                .range(0.001..=1e6)
                                .suffix(" mm"),
                        )
                        .changed();
                });
            }
            if changed {
                s.rebuild(self);
            }
        }
        if self.pick.is_none() {
            ui.weak("Preparing surface…");
        }
        if let Some(reason) = s.error {
            ui.colored_label(ui.visuals().error_fg_color, reason);
        }
        if let Some(m) = &s.preview {
            ui.label(format!(
                "Strokes · {}   Quads · {}",
                s.paths.len(),
                m.face_count()
            ));
            ui.weak("Apply replaces the active object. Undo restores it.");
        }
        let mut apply = false;
        let mut close = false;
        ui.horizontal_wrapped(|ui| {
            apply = ui
                .add_enabled(
                    s.preview.is_some() && s.drag.is_none() && s.error.is_none(),
                    egui::Button::new("Apply"),
                )
                .clicked();
            if ui
                .add_enabled(!s.paths.is_empty(), egui::Button::new("Undo"))
                .clicked()
            {
                s.undo(self);
            }
            if ui.button("Clear").clicked() {
                s.paths.clear();
                s.drag = None;
                s.rebuild(self);
            }
            close = ui.button("Cancel").clicked();
        });
        if !close {
            self.strip = Some(s);
        }
        apply
    }

    pub fn strip_edit(&mut self, source: (u64, u64)) -> Option<Edit> {
        let s = self.strip.take()?;
        if s.source != source || s.error.is_some() || s.drag.is_some() {
            return None;
        }
        let result = s.preview?;
        let m = self.mesh.as_ref()?;
        if m.object_count() == 1 {
            return Some(Edit {
                cloud: Some(Box::new(result)),
                ..Default::default()
            });
        }
        // Retain the other objects, including vertices shared at a seam.
        let base = m.vertex_count() as u32;
        let mut edit = selection::none(m, Kind::Faces).into_edit();
        edit.removed = forge_mesh::objects::faces_of(m, m.active_object());
        edit.added_points = result.positions().to_vec();
        edit.added_faces = (0..result.face_count())
            .map(|f| result.face(f).iter().map(|v| base + v).collect())
            .collect();
        Some(edit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Event, PointerButton, RawInput};
    use forge_mesh::history::History;

    #[test]
    fn contours_drag_from_outside_resample_reverse_apply_and_restore() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let mut original = RawMesh::new("Cylinder");
        for z in [-1., 0., 1.] {
            for i in 0..32 {
                let (s, c) = (std::f32::consts::TAU * i as f32 / 32.).sin_cos();
                original.add_vertex([c, s, z]);
            }
        }
        for base in [0, 32] {
            for i in 0..32 {
                let j = (i + 1) % 32;
                original.add_face(&[base + i, base + j, base + j + 32, base + i + 32]);
            }
        }
        c.camera.set_view(StandardView::Front);
        c.camera.projection = Projection::Parallel;
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_contours(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        drag(&mut c, pos2(10., 210.), pos2(490., 210.));
        let s = c.strip.as_ref().unwrap();
        assert_eq!(s.first_loop.len(), 16, "{:?}", s.error);
        assert!(s.preview.is_none());
        drag(&mut c, pos2(490., 290.), pos2(10., 290.));
        let mut s = c.strip.take().unwrap();
        assert!(s.error.is_none(), "{:?}", s.error);
        assert_eq!(s.preview.as_ref().unwrap().face_count(), 16);
        s.count = 24;
        s.rebuild(&c);
        assert_eq!(s.preview.as_ref().unwrap().face_count(), 24);
        c.strip = Some(s);
        c.strip_undo();
        assert_eq!(c.strip.as_ref().unwrap().first_loop.len(), 24);
        drag(&mut c, pos2(490., 290.), pos2(10., 290.));
        assert_eq!(c.mesh().unwrap(), &original);
        let mut mesh = original.clone();
        let mut h = History::default();
        h.apply(&mut mesh, c.strip_edit(key).unwrap());
        assert_eq!((mesh.vertex_count(), mesh.face_count()), (48, 24));
        assert!(h.undo(&mut mesh));
        assert_eq!(mesh, original);
        assert!(h.redo(&mut mesh));
        assert_eq!(mesh.face_count(), 24);
        c.open_contours(key).unwrap();
        c.close_strip();
        assert!(c.strip_edit(key).is_none());
    }

    #[test]
    fn grid_drag_preview_undo_apply_and_restore() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let original = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_grid(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        for y in [230., 270.] {
            drag(&mut c, pos2(200., y), pos2(300., y));
        }
        for x in [230., 270.] {
            drag(&mut c, pos2(x, 200.), pos2(x, 300.));
        }
        let s = c.strip.as_ref().unwrap();
        assert!(s.error.is_none(), "{:?}", s.error);
        assert_eq!(s.preview.as_ref().unwrap().face_count(), 1);
        assert_eq!(c.mesh().unwrap(), &original);
        c.strip_undo();
        assert!(c.strip.as_ref().unwrap().preview.is_none());
        drag(&mut c, pos2(270., 300.), pos2(270., 200.));
        let mut h = History::default();
        let mut mesh = original.clone();
        h.apply(&mut mesh, c.strip_edit(key).unwrap());
        assert_eq!((mesh.vertex_count(), mesh.face_count()), (4, 1));
        assert!(h.undo(&mut mesh));
        assert_eq!(mesh, original);
        assert!(c.stroke_tool().is_none());
    }

    #[test]
    fn strip_drag_preview_adjust_undo_apply_and_restore() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let original = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_strip(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas| {
            let a = pos2(200., 250.);
            let b = pos2(300., 250.);
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        drag(&mut c);
        let count = c
            .strip
            .as_ref()
            .unwrap()
            .preview
            .as_ref()
            .unwrap()
            .face_count();
        assert!(count > 2);
        assert_eq!(c.mesh().unwrap(), &original);
        c.strip_undo();
        assert!(c.strip.as_ref().unwrap().preview.is_none());
        drag(&mut c);
        let mut s = c.strip.take().unwrap();
        s.width *= 2.;
        s.spacing *= 2.;
        s.rebuild(&c);
        let expected = s.preview.as_ref().unwrap().clone();
        assert!(expected.face_count() < count);
        c.strip = Some(s);
        let mut h = History::default();
        let mut mesh = original.clone();
        h.apply(&mut mesh, c.strip_edit(key).unwrap());
        assert_eq!(mesh, expected);
        assert!(h.undo(&mut mesh));
        assert_eq!(mesh, original);
        assert!(h.redo(&mut mesh));
        assert_eq!(mesh, expected);
        c.open_strip(key).unwrap();
        drag(&mut c);
        assert!(c.strip_edit((key.0, 1)).is_none());
        c.open_strip(key).unwrap();
        drag(&mut c);
        c.close_strip();
        assert!(c.strip_edit(key).is_none());
        assert_eq!(c.mesh().unwrap(), &original);
    }

    #[test]
    fn strip_protects_other_objects_and_locked_meshes() {
        let mut c = Canvas::new(None);
        let mut m = forge_mesh::test_meshes::quad_box(2.);
        m.insert_object(1, "Other".into());
        m.set_object_of(0, 1);
        m.set_object_locked(0, true);
        c.set_mesh(m.clone());
        assert!(c.open_strip((0, 0)).is_err());
        m.set_object_locked(0, false);
        c.set_mesh(m.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        c.open_strip((1, 0)).unwrap();
        let mut s = c.strip.take().unwrap();
        s.paths
            .push(vec![DVec3::new(-0.5, 0., 2.), DVec3::new(0.5, 0., 2.)]);
        s.rebuild(&c);
        assert!(s.preview.is_some(), "{:?}", s.error);
        c.strip = Some(s);
        let edit = c.strip_edit((1, 0)).unwrap();
        let original = m.clone();
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert!(m.is_live(0));
        assert_eq!(m.object_of(0), 1);
        assert_eq!(m.face(0), original.face(0));
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn grid_edit_select_move_delete_undo_cancel_and_apply() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let original = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_grid(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        // Three rows then three columns: strokes 0..3 are rows, 3..6 columns.
        for y in [230., 250., 270.] {
            drag(&mut c, pos2(200., y), pos2(300., y));
        }
        for x in [230., 250., 270.] {
            drag(&mut c, pos2(x, 200.), pos2(x, 300.));
        }
        {
            let s = c.strip.as_ref().unwrap();
            assert!(s.error.is_none(), "{:?}", s.error);
            assert_eq!(s.paths.len(), 6);
            assert_eq!(s.preview.as_ref().unwrap().face_count(), 4);
        }
        assert_eq!(c.mesh().unwrap(), &original);

        // Enter Edit mode and record the strokes as drawn.
        c.strip.as_mut().unwrap().edit = true;
        let before: Vec<Vec<DVec3>> = c.strip.as_ref().unwrap().paths.clone();

        // Grab the middle column's top endpoint and slide it sideways. The
        // crossings do not move, so the grid stays four quads; only that stroke
        // changes, and the mesh is untouched.
        let from = c.project(c.strip.as_ref().unwrap().paths[4][0]).unwrap();
        drag(&mut c, from, from + egui::vec2(15., 0.));
        {
            let s = c.strip.as_ref().unwrap();
            assert!(s.moving.is_none());
            assert!(s.error.is_none(), "{:?}", s.error);
            assert_eq!(s.preview.as_ref().unwrap().face_count(), 4);
            assert_ne!(s.paths[4], before[4], "the dragged stroke should change");
            for i in [0, 1, 2, 3, 5] {
                assert_eq!(s.paths[i], before[i], "stroke {i} should be untouched");
            }
        }
        assert_eq!(c.mesh().unwrap(), &original, "no mesh history before Apply");

        // Undo the edit restores the previous geometry.
        c.strip_undo();
        {
            let s = c.strip.as_ref().unwrap();
            assert_eq!(s.paths, before, "undo should restore the strokes");
            assert_eq!(s.preview.as_ref().unwrap().face_count(), 4);
        }

        // Begin a move but never release it: an unfocused frame cancels it with
        // the strokes unchanged.
        frame(&mut c, vec![Event::PointerMoved(from), button(from, true)]);
        frame(
            &mut c,
            vec![Event::PointerMoved(from + egui::vec2(30., 0.))],
        );
        assert!(c.strip.as_ref().unwrap().moving.is_some());
        assert_eq!(c.strip.as_ref().unwrap().paths, before);
        let mut blur = ctx.run_ui(
            RawInput {
                screen_rect: Some(screen),
                events: vec![],
                focused: false,
                ..Default::default()
            },
            |ui| c.ui(ui),
        );
        blur.textures_delta.clear();
        assert!(c.strip.as_ref().unwrap().moving.is_none(), "edit cancelled");
        assert_eq!(c.strip.as_ref().unwrap().paths, before);
        assert_eq!(c.mesh().unwrap(), &original);

        // Delete a column: still a valid two-quad grid. Delete a second column
        // and only one column remains, so the grid is incomplete and cannot be
        // applied. The reference mesh never changes.
        let mut s = c.strip.take().unwrap();
        s.selected = Some(4);
        s.delete_selected(&c);
        assert_eq!(s.paths.len(), 5);
        assert!(s.error.is_none(), "{:?}", s.error);
        assert_eq!(s.preview.as_ref().unwrap().face_count(), 2);
        s.selected = Some(4);
        s.delete_selected(&c);
        assert_eq!(s.paths.len(), 4);
        assert!(s.error.is_some(), "one column cannot form a grid");
        assert!(s.preview.is_none());
        c.strip = Some(s);
        // An error with no preview is exactly what disables Apply and makes
        // strip_edit return None, so the incomplete grid can never be committed;
        // the reference mesh stays untouched.
        assert_eq!(c.mesh().unwrap(), &original);

        // Undo both deletions and apply the restored grid; the edit is undoable.
        c.strip_undo();
        c.strip_undo();
        {
            let s = c.strip.as_ref().unwrap();
            assert_eq!(s.paths.len(), 6);
            assert!(s.error.is_none(), "{:?}", s.error);
            assert_eq!(s.preview.as_ref().unwrap().face_count(), 4);
        }
        let mut h = History::default();
        let mut mesh = original.clone();
        h.apply(&mut mesh, c.strip_edit(key).unwrap());
        assert_eq!(mesh.face_count(), 4);
        assert!(h.undo(&mut mesh));
        assert_eq!(mesh, original);
        assert!(h.redo(&mut mesh));
        assert_eq!(mesh.face_count(), 4);
    }

    #[test]
    fn grid_marks_irregular_cells_and_applies_quads_only() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let original = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_grid(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        for y in [230., 250., 270.] {
            drag(&mut c, pos2(200., y), pos2(300., y));
        }
        for x in [230., 250., 270.] {
            drag(&mut c, pos2(x, 200.), pos2(x, 300.));
        }
        assert_eq!(
            c.strip
                .as_ref()
                .unwrap()
                .preview
                .as_ref()
                .unwrap()
                .face_count(),
            4
        );
        assert!(c.strip.as_ref().unwrap().marks.is_empty());

        // A short stroke cutting the bottom-left cell's corner leaves a triangle
        // and a five-sided cell; the other three cells stay quads.
        drag(&mut c, pos2(240., 230.), pos2(230., 240.));
        {
            let s = c.strip.as_ref().unwrap();
            assert!(s.error.is_none(), "{:?}", s.error);
            let mut sides: Vec<usize> = s.marks.iter().map(|m| m.sides).collect();
            sides.sort_unstable();
            assert_eq!(sides, vec![3, 5], "one triangle and one pentagon");
            assert_eq!(s.preview.as_ref().unwrap().face_count(), 3);
        }
        assert_eq!(c.mesh().unwrap(), &original);

        // Apply builds the quad cells only, leaving the marked cells as a gap.
        let mut h = History::default();
        let mut mesh = original.clone();
        h.apply(&mut mesh, c.strip_edit(key).unwrap());
        assert_eq!(mesh.face_count(), 3);
        assert!(h.undo(&mut mesh));
        assert_eq!(mesh, original);
    }

    #[test]
    fn grid_divisions_subdivide_quads_and_apply() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let original = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_grid(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        for y in [230., 250., 270.] {
            drag(&mut c, pos2(200., y), pos2(300., y));
        }
        for x in [230., 250., 270.] {
            drag(&mut c, pos2(x, 200.), pos2(x, 300.));
        }
        assert_eq!(
            c.strip
                .as_ref()
                .unwrap()
                .preview
                .as_ref()
                .unwrap()
                .face_count(),
            4
        );

        // One division turns the four quads into a welded 5×5 lattice: 25
        // vertices, 16 quads. Apply builds them and undoes cleanly.
        let mut s = c.strip.take().unwrap();
        s.divisions = 1;
        s.rebuild(&c);
        let preview = s.preview.as_ref().unwrap();
        assert_eq!((preview.vertex_count(), preview.face_count()), (25, 16));
        c.strip = Some(s);
        assert_eq!(c.mesh().unwrap(), &original);

        let mut h = History::default();
        let mut mesh = original.clone();
        h.apply(&mut mesh, c.strip_edit(key).unwrap());
        assert_eq!((mesh.vertex_count(), mesh.face_count()), (25, 16));
        assert!(h.undo(&mut mesh));
        assert_eq!(mesh, original);
    }

    #[test]
    fn strip_applicable_matches_the_apply_gate() {
        let mut c = Canvas::new(None);
        let ctx = egui::Context::default();
        let m = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(m);
        let key = (c.revision(), 0);

        // No strip open: never applicable.
        assert!(!c.strip_applicable(key));

        // Open but empty (no preview yet): not applicable — Enter must not
        // consume and discard an empty, still-editable strip.
        c.open_grid(key).unwrap();
        assert!(!c.strip_applicable(key));
        c.close_strip();

        // After a valid grid is drawn, applicable — but only for the matching
        // source, matching the stale-reference guard in `strip_edit`.
        c.stage_test_grid(&ctx, key);
        assert!(c.strip.as_ref().unwrap().preview.is_some());
        assert!(c.strip_applicable(key));
        assert!(!c.strip_applicable((key.0 + 1, key.1)));
    }

    #[test]
    fn contours_edit_selects_and_deletes_a_loop_but_never_a_point() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let mut original = RawMesh::new("Cylinder");
        for z in [-1., 0., 1.] {
            for i in 0..32 {
                let (s, c) = (std::f32::consts::TAU * i as f32 / 32.).sin_cos();
                original.add_vertex([c, s, z]);
            }
        }
        for base in [0, 32] {
            for i in 0..32 {
                let j = (i + 1) % 32;
                original.add_face(&[base + i, base + j, base + j + 32, base + i + 32]);
            }
        }
        c.camera.set_view(StandardView::Front);
        c.camera.projection = Projection::Parallel;
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_contours(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };

        // Three sections → three loops bridged into two quad bands.
        frame(&mut c, vec![]);
        drag(&mut c, pos2(10., 200.), pos2(490., 200.));
        drag(&mut c, pos2(10., 250.), pos2(490., 250.));
        drag(&mut c, pos2(10., 300.), pos2(490., 300.));
        let s = c.strip.as_ref().unwrap();
        assert_eq!(s.paths.len(), 3, "{:?}", s.error);
        let faces3 = s.preview.as_ref().unwrap().face_count();
        assert!(faces3 > 0);

        // Edit mode: a click selects a whole loop (the select interaction runs
        // for Contours too).
        c.strip.as_mut().unwrap().edit = true;
        frame(
            &mut c,
            vec![
                Event::PointerMoved(pos2(250., 250.)),
                button(pos2(250., 250.), true),
            ],
        );
        frame(&mut c, vec![button(pos2(250., 250.), false)]);
        assert!(
            c.strip.as_ref().unwrap().selected.is_some(),
            "a click selected a contour loop"
        );

        // A point-drag moves no ring vertex and starts no move: Contour loops
        // are derived, so only whole-loop edits are offered.
        let before = c.strip.as_ref().unwrap().paths.clone();
        drag(&mut c, pos2(250., 200.), pos2(270., 210.));
        assert!(c.strip.as_ref().unwrap().moving.is_none());
        assert_eq!(
            c.strip.as_ref().unwrap().paths,
            before,
            "no point moved in Contours edit mode"
        );

        // Delete the middle loop: two loops remain and the quad bridge rebuilds.
        let mut s = c.strip.take().unwrap();
        s.selected = Some(1);
        s.delete_selected(&c);
        assert_eq!(s.paths.len(), 2);
        assert_eq!(s.paths, vec![before[0].clone(), before[2].clone()]);
        assert!(s.preview.is_some());
        c.strip = Some(s);

        // Undo restores all three loops and the full preview.
        c.strip_undo();
        let s = c.strip.as_ref().unwrap();
        assert_eq!(s.paths.len(), 3);
        assert_eq!(s.preview.as_ref().unwrap().face_count(), faces3);
    }

    #[test]
    fn strip_from_stroke_edit_moves_points_and_deletes_strokes() {
        let mut c = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        c.rect = screen;
        let original = forge_mesh::test_meshes::quad_box(2.);
        c.set_mesh(original.clone());
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let key = (c.revision(), 0);
        c.open_strip(key).unwrap();
        let ctx = egui::Context::default();
        let frame = |canvas: &mut Canvas, events| {
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(screen),
                    events,
                    focused: true,
                    ..Default::default()
                },
                |ui| canvas.ui(ui),
            );
            output.textures_delta.clear();
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let drag = |c: &mut Canvas, a, b| {
            frame(c, vec![Event::PointerMoved(a), button(a, true)]);
            frame(c, vec![Event::PointerMoved(b)]);
            frame(c, vec![button(b, false)]);
        };
        frame(&mut c, vec![]);
        drag(&mut c, pos2(200., 250.), pos2(300., 250.));
        assert_eq!(c.strip.as_ref().unwrap().paths.len(), 1);
        assert!(c.strip.as_ref().unwrap().preview.is_some());

        // Edit mode: moving the end point reshapes the strip. Strip from Stroke
        // is hand-drawn, so per-point editing applies (unlike Contours). The end
        // is moved along the stroke so the strip stays valid.
        c.strip.as_mut().unwrap().edit = true;
        let before = c.strip.as_ref().unwrap().paths.clone();
        drag(&mut c, pos2(300., 250.), pos2(330., 250.));
        assert!(c.strip.as_ref().unwrap().moving.is_none());
        assert_ne!(
            c.strip.as_ref().unwrap().paths,
            before,
            "a point moved in Strip from Stroke edit mode"
        );
        assert!(c.strip.as_ref().unwrap().preview.is_some());

        // Undo restores the moved stroke.
        c.strip_undo();
        assert_eq!(c.strip.as_ref().unwrap().paths, before);

        // Select and delete the whole stroke, then undo restores it.
        c.strip.as_mut().unwrap().selected = Some(0);
        let mut s = c.strip.take().unwrap();
        s.delete_selected(&c);
        assert!(s.paths.is_empty());
        assert!(s.preview.is_none());
        c.strip = Some(s);
        c.strip_undo();
        assert_eq!(c.strip.as_ref().unwrap().paths, before);
        assert!(c.strip.as_ref().unwrap().preview.is_some());
    }
}
