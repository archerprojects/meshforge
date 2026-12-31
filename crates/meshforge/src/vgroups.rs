//! MeshForge — the vertex group panel | v1.0.0 | Thursday 31 December 2026
//!
//! The **Vertex Groups** tab's panel, as Blender 4.0.2's vertex group
//! window (`graphics-suite-lead/UI_STANDARD.md` §1.1–1.2, v1.6; suite
//! directives SD-MF-011, SD-MF-014, SD-MF-015). Kept whole in this one
//! module, so SculptWerks can take it: it reads a [`RawMesh`] and hands back
//! an [`Edit`] or selection flips for the app to apply.
//!
//! * **The window:** the list in a framed, inset box, rows one UI unit high
//!   (20 px), the active group's row filled with the selection colour; each
//!   row its name and a padlock. One active group; a click makes a group
//!   active; a double-click renames it (Enter keeps, Esc cancels).
//! * **Beside the list:** + (an empty group, "Group", "Group.001"), −
//!   (deletes the active group), ▾ (the specials menu, §1.2), ▲ ▼ (move the
//!   active group; shown while one is active), drawn as icons a row high.
//! * **The list's foot:** the ▸ triangle opening the filter (name, Invert,
//!   Sort A to Z, Reverse) and the grip dragged to show more or fewer rows.
//!   The list shows 3 rows, or 5 while a group is active, until dragged.
//! * **Below:** Assign, Remove, Select, Deselect on the active group, and
//!   the Weight Assign gives.
//! * **The padlock** (Blender's `lock_weight`): while the active group is
//!   locked, Assign, Remove, Clear Active Group and Remove from All Groups
//!   refuse, "The Active Vertex Group Is Locked".
//! * **The bottom line** gives the procedure ([`VGroupPanel::hint`]).
//! * **Matched to SketchSmith 1.2.0's tab** (SD-MF-016, SD-MF-017; 0.0.54):
//!   rows striped, every other one lighter, empty striped rows filling the
//!   box; Blender's vertex group icon before each name; Assign · Remove and
//!   Select · Deselect as two joined pairs, each half the width; the Weight
//!   a full-width slider ([`weight_slider`]).

use egui::{Color32, Rect, Sense, Stroke, Ui, Vec2, pos2, vec2};
use forge_mesh::groups::{self, LockAll};
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection;

/// A row's height and the icon buttons' size: one UI unit.
const ROW: f32 = 20.0;

/// Every other row's shade (SketchSmith 1.8.0's, 9561ce9): in a dark theme white at
/// alpha 28, a little lighter; in a light theme black at alpha 16 (about
/// `#efefef` on the white box), a little darker.
fn stripe(ui: &Ui) -> Color32 {
    if ui.visuals().dark_mode {
        Color32::from_white_alpha(28)
    } else {
        Color32::from_black_alpha(16)
    }
}

/// The bottom-line message while the active group is locked.
pub const LOCKED: &str = "The Active Vertex Group Is Locked";

/// The panel's own state: the active group, renaming, and the list's look.
#[derive(Debug, Default)]
pub struct VGroupPanel {
    /// The active group.
    pub active: Option<usize>,
    renaming: Option<(usize, String)>,
    filter_open: bool,
    filter: String,
    invert: bool,
    sort_az: bool,
    reverse: bool,
    /// Rows shown, once the grip has been dragged.
    rows: Option<f32>,
}

/// What a frame of the panel asks the app to do.
#[derive(Default)]
pub struct Outcome {
    /// A change to the groups, one undo step.
    pub edit: Option<Edit>,
    /// A selection change (Select, Deselect).
    pub flips: Option<selection::Flips>,
    /// A message for the bottom line (a refusal).
    pub message: Option<&'static str>,
}

/// Which icon a button draws.
#[derive(Clone, Copy)]
enum Icon {
    Add,
    Remove,
    Specials,
    Up,
    Down,
}

impl VGroupPanel {
    /// Keeps the active group within the list, and takes the last group
    /// when there is none and groups exist (as Blender's active index).
    pub fn fit(&mut self, mesh: &RawMesh) {
        let n = mesh.vertex_groups().len();
        self.active = match self.active {
            Some(g) if g < n => Some(g),
            _ if n > 0 => Some(n - 1),
            _ => None,
        };
        if self.renaming.as_ref().is_some_and(|(g, _)| *g >= n) {
            self.renaming = None;
        }
    }

    /// The procedure, for the bottom line while the tab is open (§1.1).
    pub fn hint(&self, mesh: &RawMesh) -> &'static str {
        let groups = mesh.vertex_groups();
        let names: Vec<(usize, String, bool)> = groups
            .iter()
            .enumerate()
            .map(|(i, g)| (i, g.name.clone(), g.locked))
            .collect();
        let hidden = self
            .active
            .is_some_and(|g| !self.shown(&names).contains(&g));
        match self.active.and_then(|g| groups.get(g)) {
            None if groups.is_empty() => "Add a Group With +",
            None => "Click a Group to Make It Active",
            Some(_) if hidden => "Click a Group to Make It Active",
            Some(g) if g.locked => LOCKED,
            Some(_) if groups::selected_points(mesh).is_empty() => "Select Points, Then Assign",
            Some(_) => "Assign at the Weight, or Remove",
        }
    }

    /// Draws the panel for `mesh`; `weight` is the Weight Assign gives.
    pub fn show(&mut self, ui: &mut Ui, mesh: &RawMesh, weight: &mut f32) -> Outcome {
        self.fit(mesh);
        let mut out = Outcome::default();
        let names: Vec<(usize, String, bool)> = mesh
            .vertex_groups()
            .iter()
            .enumerate()
            .map(|(i, g)| (i, g.name.clone(), g.locked))
            .collect();
        let shown = self.shown(&names);
        let locked = self.active.is_some_and(|g| names[g].2);
        ui.horizontal_top(|ui| {
            let list_w = (ui.available_width() - ROW - 6.0).max(80.0);
            ui.vertical(|ui| {
                ui.set_width(list_w);
                self.list(ui, &names, &shown, list_w, mesh, &mut out);
                self.foot(ui, list_w);
            });
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 2.0;
                if icon_button(ui, Icon::Add, true)
                    .on_hover_text("Add a New Vertex Group to the Active Object")
                    .clicked()
                {
                    out.edit = Some(groups::add(mesh));
                    self.active = Some(names.len());
                }
                if icon_button(ui, Icon::Remove, self.active.is_some())
                    .on_hover_text("Delete the Active Vertex Group")
                    .clicked()
                    && let Some(g) = self.active
                {
                    out.edit = Some(groups::delete(mesh, &[g]));
                    self.active = g.checked_sub(1).or((names.len() > 1).then_some(0));
                }
                ui.add_space(ROW * 0.5);
                let r =
                    icon_button(ui, Icon::Specials, true).on_hover_text("Vertex Group Specials");
                egui::Popup::menu(&r).show(|ui| self.specials(ui, mesh, locked, &mut out));
                if let Some(g) = self.active {
                    ui.add_space(ROW * 0.5);
                    if icon_button(ui, Icon::Up, g > 0)
                        .on_hover_text("Move the Active Vertex Group Up in the List")
                        .clicked()
                    {
                        out.edit = Some(groups::move_group(mesh, g, true));
                        self.active = Some(g - 1);
                    }
                    if icon_button(ui, Icon::Down, g + 1 < names.len())
                        .on_hover_text("Move the Active Vertex Group Down in the List")
                        .clicked()
                    {
                        out.edit = Some(groups::move_group(mesh, g, false));
                        self.active = Some(g + 1);
                    }
                }
            });
        });
        if names.is_empty() {
            return out;
        }
        let active = self.active;
        let has = active.is_some();
        // Two joined pairs, each half the panel (Blender's aligned rows).
        let gap = 6.0;
        let button_w = (ui.available_width() - gap) / 4.0;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 0.0;
            ui.spacing_mut().button_padding.x = 1.0;
            let wide = |label: &'static str| egui::Button::new(label).min_size(vec2(button_w, 0.0));
            if ui
                .add_enabled(has, wide("Assign"))
                .on_hover_text("Assign the Selected Vertices to the Active Vertex Group")
                .clicked()
                && let Some(g) = active
            {
                if locked {
                    out.message = Some(LOCKED);
                } else {
                    out.edit = Some(groups::assign(mesh, g, *weight));
                }
            }
            if ui
                .add_enabled(has, wide("Remove"))
                .on_hover_text("Remove the Selected Vertices From the Active Vertex Group")
                .clicked()
                && let Some(g) = active
            {
                if locked {
                    out.message = Some(LOCKED);
                } else {
                    out.edit = Some(groups::remove(mesh, &[g]));
                }
            }
            ui.add_space(gap);
            if ui
                .add_enabled(has, wide("Select"))
                .on_hover_text("Select All the Vertices Assigned to the Active Vertex Group")
                .clicked()
                && let Some(g) = active
            {
                out.flips = Some(groups::select(mesh, &[g]));
            }
            if ui
                .add_enabled(has, wide("Deselect"))
                .on_hover_text("Deselect All Selected Vertices Assigned to the Active Vertex Group")
                .clicked()
                && let Some(g) = active
            {
                out.flips = Some(groups::deselect(mesh, &[g]));
            }
        });
        ui.add_space(2.0);
        if let Some(w) = weight_slider(ui, *weight) {
            *weight = w;
        }
        out
    }

    /// The groups in the order shown, after the filter options.
    fn shown(&self, names: &[(usize, String, bool)]) -> Vec<usize> {
        let f = self.filter.to_lowercase();
        let mut v: Vec<usize> = names
            .iter()
            .filter(|(_, n, _)| f.is_empty() || (n.to_lowercase().contains(&f) != self.invert))
            .map(|(i, _, _)| *i)
            .collect();
        if self.sort_az {
            v.sort_by(|&a, &b| names[a].1.cmp(&names[b].1));
        }
        if self.reverse {
            v.reverse();
        }
        v
    }

    /// The framed list.
    fn list(
        &mut self,
        ui: &mut Ui,
        names: &[(usize, String, bool)],
        shown: &[usize],
        width: f32,
        mesh: &RawMesh,
        out: &mut Outcome,
    ) {
        let rows = self
            .rows
            .unwrap_or(if self.active.is_some() { 5.0 } else { 3.0 });
        let visuals = ui.visuals().clone();
        egui::Frame::new()
            .fill(visuals.extreme_bg_color)
            .stroke(visuals.widgets.noninteractive.bg_stroke)
            .corner_radius(4.0)
            .inner_margin(2.0)
            .show(ui, |ui| {
                ui.set_width(width - 4.0);
                egui::ScrollArea::vertical()
                    .max_height(rows * ROW)
                    .min_scrolled_height(rows * ROW)
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        ui.spacing_mut().item_spacing.y = 0.0;
                        for (k, &g) in shown.iter().enumerate() {
                            self.row(ui, g, k, &names[g], mesh, out);
                        }
                        // Empty rows down to the box's foot, striped on.
                        for k in shown.len()..rows.floor() as usize {
                            let w = ui.available_width();
                            let (rect, _) = ui.allocate_exact_size(vec2(w, ROW), Sense::hover());
                            if k % 2 == 1 {
                                ui.painter().rect_filled(rect, 0.0, stripe(ui));
                            }
                        }
                    });
            });
    }

    /// One row: the name, the padlock.
    fn row(
        &mut self,
        ui: &mut Ui,
        g: usize,
        k: usize,
        (_, name, locked): &(usize, String, bool),
        mesh: &RawMesh,
        out: &mut Outcome,
    ) {
        let w = ui.available_width();
        let (rect, resp) = ui.allocate_exact_size(vec2(w, ROW), Sense::click());
        let active = self.active == Some(g);
        if active {
            ui.painter()
                .rect_filled(rect, 2.0, ui.visuals().selection.bg_fill);
        } else if k % 2 == 1 {
            ui.painter().rect_filled(rect, 0.0, stripe(ui));
        }
        let lock_rect = Rect::from_min_size(pos2(rect.right() - ROW, rect.top()), Vec2::splat(ROW));
        let text_colour = if active {
            ui.visuals().selection.stroke.color
        } else {
            ui.visuals().text_color()
        };
        let icon_rect =
            Rect::from_center_size(pos2(rect.left() + 12.0, rect.center().y), Vec2::splat(14.0));
        vertex_group_icon(ui.painter(), icon_rect, text_colour);
        let name_left = icon_rect.right() + 5.0;
        if let Some((at, text)) = &mut self.renaming
            && *at == g
        {
            let edit_rect = Rect::from_min_max(
                pos2(name_left, rect.top()),
                pos2(lock_rect.left() - 2.0, rect.bottom()),
            );
            let r = ui.put(edit_rect, egui::TextEdit::singleline(text));
            r.request_focus();
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.renaming = None;
            } else if r.lost_focus() {
                let new = text.trim().to_owned();
                if !new.is_empty() {
                    out.edit = Some(groups::rename(mesh, g, new));
                }
                self.renaming = None;
            }
        } else {
            ui.painter().text(
                pos2(name_left, rect.center().y),
                egui::Align2::LEFT_CENTER,
                name,
                egui::TextStyle::Body.resolve(ui.style()),
                text_colour,
            );
        }
        let lock = ui
            .interact(lock_rect, ui.id().with(("vgroup_lock", g)), Sense::click())
            .on_hover_text("Maintain the Relative Weights for the Group");
        padlock(ui, lock_rect, *locked, lock.hovered());
        if lock.clicked() {
            out.edit = Some(groups::set_locked(mesh, g, !locked));
        } else if resp.double_clicked() {
            self.active = Some(g);
            self.renaming = Some((g, name.clone()));
        } else if resp.clicked() {
            self.active = Some(g);
        }
    }

    /// The list's foot: the filter triangle and options, and the grip.
    fn foot(&mut self, ui: &mut Ui, width: f32) {
        let (rect, _) = ui.allocate_exact_size(vec2(width, ROW * 0.6), Sense::hover());
        let tri =
            Rect::from_center_size(pos2(rect.left() + 8.0, rect.center().y), Vec2::splat(10.0));
        let t = ui
            .interact(
                tri.expand(3.0),
                ui.id().with("vgroup_filter"),
                Sense::click(),
            )
            .on_hover_text("Filter Options");
        let c = ui.visuals().text_color();
        let p = if self.filter_open {
            vec![
                tri.left_top(),
                tri.right_top(),
                pos2(tri.center().x, tri.bottom()),
            ]
        } else {
            vec![
                tri.left_top(),
                pos2(tri.right(), tri.center().y),
                tri.left_bottom(),
            ]
        };
        ui.painter()
            .add(egui::Shape::convex_polygon(p, c, Stroke::NONE));
        if t.clicked() {
            self.filter_open = !self.filter_open;
        }
        // The grip: drag to show more or fewer rows.
        let grip = Rect::from_center_size(rect.center(), vec2(24.0, rect.height()));
        let g = ui
            .interact(grip, ui.id().with("vgroup_grip"), Sense::drag())
            .on_hover_cursor(egui::CursorIcon::ResizeVertical);
        for k in 0..3 {
            let y = grip.center().y - 2.0 + 2.0 * k as f32;
            ui.painter().line_segment(
                [pos2(grip.left() + 4.0, y), pos2(grip.right() - 4.0, y)],
                Stroke::new(1.0, c),
            );
        }
        if g.dragged() {
            let now = self
                .rows
                .unwrap_or(if self.active.is_some() { 5.0 } else { 3.0 });
            self.rows = Some((now + g.drag_delta().y / ROW).clamp(2.0, 30.0));
        }
        if self.filter_open {
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.filter)
                        .hint_text("Filter by Name")
                        .desired_width(width - 60.0),
                );
                ui.toggle_value(&mut self.invert, "Invert");
            });
            ui.horizontal(|ui| {
                ui.toggle_value(&mut self.sort_az, "Sort A to Z");
                ui.toggle_value(&mut self.reverse, "Reverse");
            });
        }
    }

    /// The specials menu, in Blender's order (§1.2).
    fn specials(&mut self, ui: &mut Ui, mesh: &RawMesh, locked: bool, out: &mut Outcome) {
        let n = mesh.vertex_groups().len();
        let active = self.active;
        if ui.button("Sort by Name").clicked() {
            out.edit = Some(groups::sort_by_name(mesh));
            self.active = None;
        }
        ui.separator();
        if ui
            .add_enabled(active.is_some(), egui::Button::new("Copy Vertex Group"))
            .clicked()
            && let Some(g) = active
        {
            out.edit = Some(groups::copy(mesh, g));
            self.active = Some(n);
        }
        ui.separator();
        if ui
            .add_enabled(active.is_some(), egui::Button::new("Mirror Vertex Group"))
            .clicked()
            && let Some(g) = active
        {
            out.edit = Some(groups::mirror(mesh, g));
        }
        ui.add_enabled(false, egui::Button::new("Mirror Vertex Group (Topology)"))
            .on_disabled_hover_text("Not Available Yet");
        ui.separator();
        if ui
            .add_enabled(n > 0, egui::Button::new("Remove from All Groups"))
            .clicked()
        {
            if locked {
                out.message = Some(LOCKED);
            } else {
                out.edit = Some(groups::remove_from_all(mesh));
            }
        }
        if ui
            .add_enabled(active.is_some(), egui::Button::new("Clear Active Group"))
            .clicked()
            && let Some(g) = active
        {
            if locked {
                out.message = Some(LOCKED);
            } else {
                out.edit = Some(groups::clear(mesh, g));
            }
        }
        if ui
            .add_enabled(n > 0, egui::Button::new("Delete All Unlocked Groups"))
            .clicked()
        {
            out.edit = Some(groups::delete_unlocked(mesh));
            self.active = None;
        }
        if ui
            .add_enabled(n > 0, egui::Button::new("Delete All Groups"))
            .clicked()
        {
            let all: Vec<usize> = (0..n).collect();
            out.edit = Some(groups::delete(mesh, &all));
            self.active = None;
        }
        ui.separator();
        for (label, how) in [
            ("Lock All", LockAll::Lock),
            ("Unlock All", LockAll::Unlock),
            ("Lock Invert All", LockAll::Invert),
        ] {
            if ui.add_enabled(n > 0, egui::Button::new(label)).clicked() {
                out.edit = Some(groups::lock_all(mesh, how));
            }
        }
    }
}

/// Blender's vertex group icon in `rect`: a small triangle of edges with a
/// point at each corner (as SketchSmith's).
fn vertex_group_icon(painter: &egui::Painter, rect: Rect, colour: Color32) {
    let r = rect.shrink(2.0);
    let (a, b, c) = (
        pos2(r.left(), r.bottom()),
        pos2(r.right(), r.bottom()),
        pos2(r.center().x, r.top()),
    );
    let stroke = Stroke::new(1.0, colour.gamma_multiply(0.7));
    painter.line_segment([a, b], stroke);
    painter.line_segment([b, c], stroke);
    painter.line_segment([c, a], stroke);
    for p in [a, b, c] {
        painter.rect_filled(Rect::from_center_size(p, vec2(3.0, 3.0)), 0.0, colour);
    }
}

/// A weight from where the pointer is along the slider: 0 to 1 in steps of
/// 0.001, as the value shows.
fn slider_weight(x: f32, rect: Rect) -> f32 {
    let w = ((x - rect.left()) / rect.width().max(1.0)).clamp(0.0, 1.0);
    (w * 1000.0).round() / 1000.0
}

/// Blender's Weight slider (SD-MF-017, as SketchSmith's `weight_slider`):
/// the full width, "Weight" at the left and the value at the right, filled
/// to the weight. A drag or a click sets the weight by where the pointer
/// is; a double-click types it (Enter applies, Esc cancels). Returns a new
/// weight when one is set.
fn weight_slider(ui: &mut Ui, weight: f32) -> Option<f32> {
    let typing_key = egui::Id::new("vertex_group_weight_typing");
    let size = vec2(ui.available_width(), ROW);
    let typing: Option<String> = ui.data_mut(|d| d.get_temp(typing_key));
    if let Some(mut text) = typing {
        let escaped = ui.input(|i| i.key_pressed(egui::Key::Escape));
        let edit = ui.add_sized(size, egui::TextEdit::singleline(&mut text));
        edit.request_focus();
        if edit.lost_focus() || escaped {
            ui.data_mut(|d| d.remove::<String>(typing_key));
            if !escaped
                && let Ok(w) = text.trim().replace(',', ".").parse::<f32>()
                && w.is_finite()
            {
                return Some(w.clamp(0.0, 1.0));
            }
        } else {
            ui.data_mut(|d| d.insert_temp(typing_key, text));
        }
        return None;
    }
    let (rect, response) = ui.allocate_exact_size(size, Sense::click_and_drag());
    let response = response.on_hover_text("Weight to Assign in Vertex Groups");
    let visuals = ui.style().interact(&response);
    let painter = ui.painter();
    painter.rect_filled(rect, 4.0, visuals.bg_fill);
    let filled = Rect::from_min_max(
        rect.min,
        pos2(
            rect.left() + rect.width() * weight.clamp(0.0, 1.0),
            rect.bottom(),
        ),
    );
    painter.rect_filled(
        filled,
        4.0,
        Color32::from_rgb(52, 112, 222).gamma_multiply(0.55),
    );
    painter.rect_stroke(rect, 4.0, visuals.bg_stroke, egui::StrokeKind::Inside);
    let text = ui.visuals().text_color();
    let font = egui::FontId::proportional(13.0);
    painter.text(
        rect.left_center() + vec2(8.0, 0.0),
        egui::Align2::LEFT_CENTER,
        "Weight",
        font.clone(),
        text,
    );
    painter.text(
        rect.right_center() - vec2(8.0, 0.0),
        egui::Align2::RIGHT_CENTER,
        format!("{weight:.3}"),
        font,
        text,
    );
    if response.double_clicked() {
        ui.data_mut(|d| d.insert_temp(typing_key, format!("{weight:.3}")));
        return None;
    }
    if (response.dragged() || response.clicked())
        && let Some(p) = response.interact_pointer_pos()
    {
        return Some(slider_weight(p.x, rect));
    }
    None
}

/// A square icon button a row high.
fn icon_button(ui: &mut Ui, icon: Icon, enabled: bool) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(
        Vec2::splat(ROW),
        if enabled {
            Sense::click()
        } else {
            Sense::hover()
        },
    );
    let v = ui.visuals();
    let w = if !enabled {
        &v.widgets.noninteractive
    } else if resp.is_pointer_button_down_on() {
        &v.widgets.active
    } else if resp.hovered() {
        &v.widgets.hovered
    } else {
        &v.widgets.inactive
    };
    ui.painter().rect(
        rect,
        3.0,
        w.weak_bg_fill,
        w.bg_stroke,
        egui::StrokeKind::Inside,
    );
    let c = if enabled {
        w.fg_stroke.color
    } else {
        v.weak_text_color()
    };
    let s = Stroke::new(1.6, c);
    let m = rect.center();
    let h = ROW * 0.28;
    let painter = ui.painter();
    match icon {
        Icon::Add => {
            painter.line_segment([pos2(m.x - h, m.y), pos2(m.x + h, m.y)], s);
            painter.line_segment([pos2(m.x, m.y - h), pos2(m.x, m.y + h)], s);
        }
        Icon::Remove => {
            painter.line_segment([pos2(m.x - h, m.y), pos2(m.x + h, m.y)], s);
        }
        Icon::Specials => triangle(painter, m, h, false, c),
        Icon::Up => triangle(painter, m, h, true, c),
        Icon::Down => triangle(painter, m, h, false, c),
    }
    resp
}

fn triangle(painter: &egui::Painter, m: egui::Pos2, h: f32, up: bool, c: Color32) {
    let (y0, y1) = if up {
        (m.y + h * 0.6, m.y - h * 0.6)
    } else {
        (m.y - h * 0.6, m.y + h * 0.6)
    };
    painter.add(egui::Shape::convex_polygon(
        vec![pos2(m.x - h, y0), pos2(m.x + h, y0), pos2(m.x, y1)],
        c,
        Stroke::NONE,
    ));
}

/// A padlock, shut when `locked`, its shackle lifted open when not.
fn padlock(ui: &Ui, rect: Rect, locked: bool, hovered: bool) {
    let v = ui.visuals();
    let c = if hovered {
        v.strong_text_color()
    } else {
        v.text_color()
    };
    let s = Stroke::new(1.4, c);
    let m = rect.center();
    let body = Rect::from_center_size(pos2(m.x, m.y + 2.5), vec2(9.0, 7.0));
    ui.painter().rect_filled(body, 1.0, c);
    let lift = if locked { 0.0 } else { 2.5 };
    let (l, r, top) = (
        body.left() + 1.5,
        body.right() - 1.5,
        body.top() - 5.0 - lift,
    );
    let right_foot = if locked {
        body.top()
    } else {
        body.top() - lift - 1.0
    };
    ui.painter()
        .line_segment([pos2(l, body.top()), pos2(l, top + 2.0)], s);
    ui.painter()
        .line_segment([pos2(r, right_foot), pos2(r, top + 2.0)], s);
    ui.painter()
        .line_segment([pos2(l, top + 2.0), pos2(m.x, top)], s);
    ui.painter()
        .line_segment([pos2(m.x, top), pos2(r, top + 2.0)], s);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn boxed() -> RawMesh {
        let mut m = RawMesh::new("box");
        for p in [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m
    }

    #[test]
    fn the_hints_follow_the_procedure() {
        let mut m = boxed();
        let mut p = VGroupPanel::default();
        p.fit(&m);
        assert_eq!(p.hint(&m), "Add a Group With +");
        m.insert_vertex_group(0, "Group".into());
        p.fit(&m);
        assert_eq!(p.active, Some(0), "the last group is made active");
        assert_eq!(p.hint(&m), "Select Points, Then Assign");
        m.set_point_selected(1, true);
        assert_eq!(p.hint(&m), "Assign at the Weight, or Remove");
        m.set_vertex_group_locked(0, true);
        assert_eq!(p.hint(&m), LOCKED);
        // A filter hiding the active group.
        p.filter = "zzz".into();
        assert_eq!(p.hint(&m), "Click a Group to Make It Active");
    }

    #[test]
    fn the_slider_sets_weights_in_thousandths() {
        let r = Rect::from_min_size(pos2(10.0, 0.0), vec2(200.0, ROW));
        assert_eq!(slider_weight(10.0, r), 0.0);
        assert_eq!(slider_weight(210.0, r), 1.0);
        assert_eq!(slider_weight(400.0, r), 1.0);
        assert_eq!(slider_weight(0.0, r), 0.0);
        assert_eq!(slider_weight(10.0 + 200.0 * 0.12345, r), 0.123);
    }

    #[test]
    fn the_filter_options_order_the_list() {
        let names: Vec<(usize, String, bool)> = ["b", "Rim", "a"]
            .iter()
            .enumerate()
            .map(|(i, n)| (i, n.to_string(), false))
            .collect();
        let mut p = VGroupPanel::default();
        assert_eq!(p.shown(&names), [0, 1, 2]);
        p.sort_az = true;
        assert_eq!(p.shown(&names), [1, 2, 0]);
        p.reverse = true;
        assert_eq!(p.shown(&names), [0, 2, 1]);
        p.filter = "r".into();
        p.sort_az = false;
        p.reverse = false;
        assert_eq!(p.shown(&names), [1]);
        p.invert = true;
        assert_eq!(p.shown(&names), [0, 2]);
    }
}
