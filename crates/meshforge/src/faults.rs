//! MeshForge — fault dots and the fault list | v1.0.0 | Thursday 31 December 2026
//!
//! Shows what the Inspector found (production notes §2 items 22 and 28,
//! §4.20), after Meshmixer's Inspector, its design fixed (§2 item 25):
//!
//! * **Inspect runs on its own** each time a mesh is shown, on a worker
//!   thread (`forge_repair::inspect`); the Inspect tool runs it again and
//!   shows its values in Operation Inputs, where a changed value runs it
//!   again.
//! * **Revised** (Overwatch, Tuesday 10 November 2026): the key leaves the
//!   top bar for the statistics overlay (`overlay.rs`), one line per kind
//!   ([`Faults::kind_lines`]), and **no dots show until a kind is chosen**:
//!   choosing a kind shows its dots, choosing it again or Esc hides them.
//!   Nothing shows every dot at once. What follows describes the key before
//!   this.
//! * **The fault key** (Overwatch, Monday 2 November 2026), until 0.0.40
//!   centred on the top bar, was a menu of one choice at a time: **All** first (every
//!   fault, the overview, chosen when a file opens), then each kind present,
//!   its coloured letter and count, in the order of the fixes
//!   ([`Kind::ALL`]) with a divider between fixes. Choosing a kind shows
//!   only that kind: every other kind's dots and outlines are hidden, and
//!   the shell opens its fix. Choosing it again, or All, or Esc, shows
//!   everything again. The hover text gives the counts, the fix, and a
//!   warning where an earlier fix still has faults (each fix clears faults
//!   further on). With nothing found it reads No Faults.
//! * **Fault dots** on the canvas: one per fault, a disc in its kind's
//!   colour with its letter, on a line standing off the surface from the
//!   fault's area (10 % of the mesh's size, as Meshmixer's pins), its
//!   outline drawn in the same colour through the mesh. Dots shown through
//!   the mesh, as Meshmixer's. Dots closer than [`MERGE_PX`] on screen
//!   merge into one dot with a count; clicking it zooms in until they part.
//!   View → Show fault dots hides the dots and outlines; the key stays.
//!
//! **Working through faults** (Overwatch, Monday 2 November 2026):
//!
//! 1. All shows every fault; 2. choosing a kind in the key shows only it;
//! 3. **Select All** in the step box takes only faults no bigger than the
//!    step's limit ([`Faults::select_up_to`]; a fault's size is its box's
//!    diagonal), for one Fix of the many small ones;
//! 4. the larger ones are worked one by one: **Review** steps through them,
//!    biggest first, or any dot is clicked. Each opens the **details card**
//!    beside its dot, the view zoomed to it: its kind, size, elements and
//!    fix, and **Fix** (this fault only), **Manual** (to repair by hand:
//!    the edit tools come with selection, M02), **Keep** (real detail).
//!
//! A fixed fault's dot goes at once, before the check that follows
//! confirms it. Kept and manual faults keep their colour, with a ✓ or ✎ on
//! the dot, so they can be found again; Select All passes them by. These
//! decisions are kept across key choices, steps, display changes, re-checks
//! (matched by kind and place, `Fault::same_as`) and undo; only another
//! file starts a fresh map.
//!
//! **Showing some kinds only** ([`Faults::show_only`]) is how the key's
//! choice and a Fuse step both narrow the canvas to the faults at hand.
//!
//! Colours: Open Edges blue, Over-Shared Edges and Non-Manifold Points red,
//! Small Components magenta, as in Meshmixer; the rest each their own.

use std::collections::HashMap;
use std::sync::mpsc::{Receiver, channel};

use egui::{Align2, Color32, FontId, Pos2, Sense, Stroke, Ui, Vec2};
use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;
use forge_repair::inspect::{Fault, Kind, Report, Values, inspect};

use crate::canvas::Canvas;

/// Dots closer than this on screen, in points, merge.
pub const MERGE_PX: f32 = 16.0;
/// A dot's radius, in points.
const DOT: f32 = 8.0;
/// A merged dot's radius, in points.
const MERGED_DOT: f32 = 10.0;
/// Most outline vertices sent to the GPU, over all faults.
const MAX_OUTLINE: usize = 2_000_000;

/// The colour of `kind`'s dots and outlines.
pub fn colour(kind: Kind) -> Color32 {
    match kind {
        Kind::OpenEdges => Color32::from_rgb(35, 105, 230),
        Kind::OverSharedEdges | Kind::NonManifoldPoints => Color32::from_rgb(215, 35, 35),
        Kind::SmallComponents => Color32::from_rgb(205, 35, 195),
        Kind::FlippedNormals => Color32::from_rgb(235, 135, 15),
        Kind::DuplicateFaces => Color32::from_rgb(0, 145, 145),
        Kind::ZeroAreaFaces => Color32::from_rgb(140, 90, 40),
        Kind::ZeroLengthEdges => Color32::from_rgb(120, 130, 0),
        Kind::NeedleTriangles => Color32::from_rgb(110, 70, 200),
        Kind::FoldedFaces => Color32::from_rgb(30, 140, 60),
        Kind::NonFlatFaces => Color32::from_rgb(90, 110, 140),
        Kind::SelfIntersections => Color32::from_rgb(195, 155, 0),
        Kind::ThinFaces => Color32::from_rgb(0, 160, 210),
        Kind::NotHollowed => Color32::from_rgb(120, 120, 120),
        Kind::DoubledSurface => Color32::from_rgb(230, 60, 120),
        // Undrained Cavities (SD-MF-005): a dark teal, apart from the rest.
        Kind::UndrainedCavities => Color32::from_rgb(0, 95, 85),
        // Thick Walls (SD-MF-009): a deep violet, apart from the rest.
        Kind::ThickWalls => Color32::from_rgb(75, 20, 120),
    }
}

/// What the fault key asked for this frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KeyAction {
    /// Show this kind only, or (`None`) none.
    Choose(Option<Kind>),
}

/// What the dots or the details card asked for this frame.
pub enum DotAction {
    /// Frame this box.
    Zoom(DVec3, DVec3),
    /// Fix this fault (its kind, and its box).
    Fix(Kind, (DVec3, DVec3)),
    /// Repair this fault by hand: select it (its box) and turn the select
    /// tool on, the view kept.
    Manual((DVec3, DVec3)),
    /// Turn on this tool, by its catalog name, the fault kept in view.
    Tool(&'static str),
}

/// The tools on the card for repairing by hand (Overwatch, Tuesday 10
/// November 2026: shown as if built; those not built yet are greyed): the
/// select tools, then the edit kit.
pub const MANUAL_TOOLS: [&str; 8] = [
    "Tweak",
    "Select Box",
    "Select Lasso",
    "Select Circle",
    "Delete",
    "Merge",
    "Make Face",
    "Dissolve",
];

/// A decision on a fault, made on its card.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Status {
    /// Real detail: left alone.
    Keep,
    /// To be repaired by hand.
    Manual,
}

/// A fault as remembered across checks: its kind and box.
type Mark = (Kind, (DVec3, DVec3));

/// The Inspector's state.
#[derive(Default)]
pub struct Faults {
    /// The last report, for the shown mesh.
    report: Option<Report>,
    /// A check running, if any.
    running: Option<Receiver<Report>>,
    /// Which faults are selected, by index in the report.
    selected: Vec<bool>,
    /// The Inspect tool is open: its values show in Operation Inputs.
    pub open: bool,
    /// Inspect has been clicked for the shown mesh: the checks run then,
    /// and again after each edit, until another file opens (Overwatch,
    /// Monday 9 November 2026; until then they ran on opening).
    pub inspected: bool,
    /// The kinds shown; the rest are hidden. `None`: none.
    shown: Option<Vec<Kind>>,
    /// Decisions made on cards, kept across checks.
    decisions: Vec<(Mark, Status)>,
    /// Faults fixed since the last check, hidden until it comes.
    fixed: Vec<Mark>,
    /// The fault whose card is open.
    card: Option<Mark>,
    /// The card just moved: frame its fault on the next frame.
    card_moved: bool,
    /// Faults still to review, biggest first.
    review: Vec<Mark>,
    /// The card is in its hand-repair mode: its tools show, and it stays.
    manual: bool,
    /// Faults the checks do not find, reported by a tool (Hollow's Not
    /// Hollowed), added to every report until cleared.
    extra: Vec<Fault>,
    /// What the last Surface Check found and added to the report, until
    /// it runs again or the mesh changes.
    check: Vec<Fault>,
}

impl Faults {
    /// Checks `mesh` with `values` on a worker; any check still running is
    /// dropped.
    pub fn start(&mut self, mesh: &RawMesh, values: Values) {
        let (send, receive) = channel();
        let mesh = mesh.clone();
        std::thread::spawn(move || {
            let started = std::time::Instant::now();
            // The dots work on the active object (§2 item 26): inspect it alone.
            // Faults are world-space, so no index lift is needed.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let report = inspect(scoped.as_ref().map_or(&mesh, |s| s.mesh()), &values);
            log::info!(
                "inspect: {} faults, {} shells in {} ms",
                report.faults.len(),
                report.shells,
                started.elapsed().as_millis()
            );
            let _ = send.send(report);
        });
        self.running = Some(receive);
    }

    /// Forgets everything: no mesh is shown.
    pub fn clear(&mut self) {
        self.report = None;
        self.running = None;
        self.selected.clear();
        self.shown = None;
        self.decisions.clear();
        self.fixed.clear();
        self.card = None;
        self.review.clear();
        self.extra.clear();
        self.check.clear();
        self.inspected = false;
    }

    /// Adds `faults` (none clears them) to this report and every one after,
    /// in the key's order, until set again.
    pub fn set_extra(&mut self, faults: Vec<Fault>) {
        if let Some(report) = &mut self.report {
            let kinds: Vec<Kind> = self.extra.iter().map(|f| f.kind).collect();
            report.faults.retain(|f| !kinds.contains(&f.kind));
            report.faults.extend(faults.iter().cloned());
            report
                .faults
                .sort_by_key(|f| Kind::ALL.iter().position(|k| *k == f.kind));
            self.selected = vec![false; report.faults.len()];
        }
        self.extra = faults;
    }

    /// Puts Surface Check's `faults` in the report in place of its last
    /// ones; one the report already holds is not added twice. With no
    /// report yet, they make one.
    pub fn set_check(&mut self, faults: Vec<Fault>) {
        let report = self.report.get_or_insert_with(Report::default);
        let old = std::mem::take(&mut self.check);
        for f in &old {
            if let Some(i) = report.faults.iter().position(|g| g == f) {
                report.faults.remove(i);
            }
        }
        self.check = add_new(report, faults);
        report
            .faults
            .sort_by_key(|f| Kind::ALL.iter().position(|k| *k == f.kind));
        self.selected = vec![false; report.faults.len()];
    }

    /// Takes a finished check. Returns whether a new report arrived.
    pub fn poll(&mut self) -> bool {
        let Some(report) = self.running.as_ref().and_then(|r| r.try_recv().ok()) else {
            return false;
        };
        self.running = None;
        let mut report = report;
        report.faults.extend(self.extra.iter().cloned());
        let check = std::mem::take(&mut self.check);
        self.check = add_new(&mut report, check);
        report
            .faults
            .sort_by_key(|f| Kind::ALL.iter().position(|k| *k == f.kind));
        self.selected = vec![false; report.faults.len()];
        self.report = Some(report);
        self.fixed.clear();
        true
    }

    /// The fault `mark` stands for in the last report, if it is still there.
    fn find(&self, mark: &Mark) -> Option<usize> {
        self.report
            .as_ref()?
            .faults
            .iter()
            .position(|f| f.same_as(mark.0, mark.1))
    }

    /// The mark of fault `i`.
    fn mark(&self, i: usize) -> Option<Mark> {
        let f = self.report.as_ref()?.faults.get(i)?;
        Some((f.kind, f.bounds))
    }

    /// The decision on fault `i`, if any.
    pub fn status(&self, i: usize) -> Option<Status> {
        let f = self.report.as_ref()?.faults.get(i)?;
        self.decisions
            .iter()
            .find(|(m, _)| f.same_as(m.0, m.1))
            .map(|(_, s)| *s)
    }

    /// Whether fault `i` was fixed since the last check.
    fn is_fixed(&self, i: usize) -> bool {
        self.report
            .as_ref()
            .is_some_and(|r| self.fixed.iter().any(|m| r.faults[i].same_as(m.0, m.1)))
    }

    /// Whether fault `i` waits for a fix: shown, not fixed, no decision.
    fn open_fault(&self, i: usize) -> bool {
        self.report
            .as_ref()
            .is_some_and(|r| self.live(r.faults[i].kind))
            && !self.is_fixed(i)
            && self.status(i).is_none()
    }

    /// Sets (or with `None` lifts) the decision on the fault `mark`.
    fn decide(&mut self, mark: Mark, status: Option<Status>) {
        self.decisions
            .retain(|(m, _)| !(m.0 == mark.0 && boxes_meet(m.1, mark.1)));
        if let Some(s) = status {
            self.decisions.push((mark, s));
        }
    }

    /// Selects the faults of `kinds` no bigger than `limit` mm that wait for
    /// a fix, and nothing else. Returns how many.
    pub fn select_up_to(&mut self, kinds: &[Kind], limit: f64) -> usize {
        let Some(report) = &self.report else { return 0 };
        let pick: Vec<bool> = (0..report.faults.len())
            .map(|i| {
                let f = &report.faults[i];
                kinds.contains(&f.kind) && f.size() <= limit && self.open_fault(i)
            })
            .collect();
        self.selected = pick;
        self.selected.iter().filter(|s| **s).count()
    }

    /// Faults of `kinds` waiting for a fix: how many within `limit` mm, and
    /// how many larger.
    pub fn split_counts(&self, kinds: &[Kind], limit: f64) -> (usize, usize) {
        let Some(report) = &self.report else {
            return (0, 0);
        };
        let mut counts = (0, 0);
        for (i, f) in report.faults.iter().enumerate() {
            if kinds.contains(&f.kind) && self.open_fault(i) {
                if f.size() <= limit {
                    counts.0 += 1;
                } else {
                    counts.1 += 1;
                }
            }
        }
        counts
    }

    /// Hides the selected faults until the next check: they were fixed.
    pub fn mark_selected_fixed(&mut self) {
        let marks: Vec<Mark> = (0..self.selected.len())
            .filter(|&i| self.selected[i])
            .filter_map(|i| self.mark(i))
            .collect();
        self.fixed.extend(marks);
        self.selected.fill(false);
    }

    /// Hides the fault `mark` until the next check: it was fixed.
    pub fn mark_fixed(&mut self, mark: (Kind, (DVec3, DVec3))) {
        self.fixed.push(mark);
    }

    /// Starts reviewing the faults of `kinds` larger than `limit` mm,
    /// biggest first: the first one's card opens.
    pub fn start_review(&mut self, kinds: &[Kind], limit: f64) {
        let Some(report) = &self.report else { return };
        let mut larger: Vec<usize> = (0..report.faults.len())
            .filter(|&i| {
                kinds.contains(&report.faults[i].kind)
                    && report.faults[i].size() > limit
                    && self.open_fault(i)
            })
            .collect();
        larger.sort_by(|a, b| {
            report.faults[*b]
                .size()
                .total_cmp(&report.faults[*a].size())
        });
        self.review = larger.iter().filter_map(|&i| self.mark(i)).collect();
        self.next_card();
    }

    /// Opens the card of the next fault under review still waiting, or
    /// closes the card when none is left.
    pub fn next_card(&mut self) {
        self.card = None;
        self.manual = false;
        while !self.review.is_empty() {
            let mark = self.review.remove(0);
            if self.find(&mark).is_some_and(|i| self.open_fault(i)) {
                self.card = Some(mark);
                self.card_moved = true;
                return;
            }
        }
    }

    /// Faults left to review.
    #[cfg(test)]
    pub fn reviewing(&self) -> usize {
        self.review.len() + usize::from(self.card.is_some())
    }

    /// Closes the card and stops reviewing. Returns whether one was open.
    pub fn close_card(&mut self) -> bool {
        // In its hand-repair mode, Esc only leaves that mode.
        if std::mem::take(&mut self.manual) {
            return true;
        }
        self.review.clear();
        self.card.take().is_some()
    }

    /// Shows only `kinds`, or none with `None`. Selected faults of
    /// hidden kinds are let go.
    pub fn show_only(&mut self, kinds: Option<Vec<Kind>>) {
        self.shown = kinds;
        // A card whose kind is now hidden closes with it.
        if let (Some(shown), Some((kind, _))) = (&self.shown, self.card)
            && !shown.contains(&kind)
        {
            self.card = None;
            self.manual = false;
        }
        if let Some(report) = &self.report {
            for (s, f) in self.selected.iter_mut().zip(&report.faults) {
                *s &= self.shown.as_ref().is_some_and(|k| k.contains(&f.kind));
            }
        }
    }

    /// The one kind shown, if the key has one chosen.
    pub fn chosen(&self) -> Option<Kind> {
        match self.shown.as_deref() {
            Some([k]) => Some(*k),
            _ => None,
        }
    }

    /// Whether `kind` is shown.
    fn live(&self, kind: Kind) -> bool {
        self.shown.as_ref().is_some_and(|k| k.contains(&kind))
    }

    /// Faults left for fixes before `kind`'s: how many, and the first such
    /// fix, for the key's warning.
    pub fn earlier(&self, kind: Kind) -> Option<(usize, &'static str)> {
        let report = self.report.as_ref()?;
        let before: Vec<&forge_repair::inspect::Fault> = report
            .faults
            .iter()
            .filter(|f| f.kind.stage() < kind.stage())
            .collect();
        let first = before.iter().map(|f| f.kind).min_by_key(|k| k.stage())?;
        Some((before.len(), first.fix()))
    }

    /// Selects every fault of `kinds`, and nothing else.
    pub fn select_kinds(&mut self, kinds: &[Kind]) {
        if let Some(report) = &self.report {
            for (s, f) in self.selected.iter_mut().zip(&report.faults) {
                *s = kinds.contains(&f.kind);
            }
        }
    }

    /// The boxes round the selected faults.
    pub fn selected_regions(&self) -> Vec<(DVec3, DVec3)> {
        self.report.as_ref().map_or_else(Vec::new, |r| {
            r.faults
                .iter()
                .zip(&self.selected)
                .filter(|(_, s)| **s)
                .map(|(f, _)| f.bounds)
                .collect()
        })
    }

    /// Faults of `kinds` in the last report.
    pub fn count_kinds(&self, kinds: &[Kind]) -> usize {
        self.report.as_ref().map_or(0, |r| {
            r.faults.iter().filter(|f| kinds.contains(&f.kind)).count()
        })
    }

    /// Points that sit exactly on another, from the last report.
    pub fn joinable(&self) -> Option<usize> {
        self.report.as_ref().map(|r| r.joinable)
    }

    /// Whether a check is running.
    pub fn busy(&self) -> bool {
        self.running.is_some()
    }

    /// Faults of `kind` in the last report, once a report is in.
    pub fn count(&self, kind: Kind) -> Option<usize> {
        self.report.as_ref().map(|r| r.count(kind).0)
    }

    /// Shells in the last report, once a report is in.
    pub fn shells(&self) -> Option<usize> {
        self.report.as_ref().map(|r| r.shells)
    }

    /// The outline lines of every fault, coloured by kind: segments and
    /// their colours (linear RGBA).
    pub fn outlines(&self) -> Vec<([DVec3; 2], [f32; 4])> {
        let Some(report) = &self.report else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for (_, f) in report
            .faults
            .iter()
            .enumerate()
            .filter(|(i, f)| self.live(f.kind) && !self.is_fixed(*i))
        {
            let c = egui::Rgba::from(colour(f.kind)).to_array();
            for s in &f.segments {
                if out.len() * 2 >= MAX_OUTLINE {
                    return out;
                }
                if s[0] != s[1] {
                    out.push((*s, c));
                }
            }
        }
        out
    }

    /// The faults found, in the statistics overlay: one line per kind, in
    /// the order of the fixes, its coloured dot and letter, count and fix;
    /// a click shows that kind's dots (and only those), again hides them.
    /// Under the chosen kind, `diagnosis` says what its faults mean. Lines
    /// in the overlay's grey; returns what was chosen.
    pub fn kind_lines(
        &mut self,
        ui: &mut Ui,
        diagnosis: &dyn Fn(Kind) -> Option<String>,
    ) -> Option<KeyAction> {
        let grey = Color32::from_gray(60);
        let text = |t: String| egui::RichText::new(t).size(12.0).color(grey);
        if !self.inspected {
            ui.label(text("Not Inspected · Inspect & Repair Tab: Inspect".into()));
            return None;
        }
        if self.busy() {
            ui.label(text("Inspecting…".into()));
            return None;
        }
        let report = self.report.as_ref()?;
        if report.faults.is_empty() {
            ui.horizontal(|ui| {
                badge(ui, Color32::from_rgb(60, 170, 70), "✔");
                ui.label(text("No Faults".into()));
            });
            return None;
        }
        let chosen = self.chosen();
        let mut action = None;
        for kind in Kind::ALL {
            let (n, elements) = report.count(kind);
            if n == 0 {
                continue;
            }
            let on = chosen == Some(kind);
            let warning = self
                .earlier(kind)
                .map(|(m, fix)| format!("\n{fix} First: {m} Faults Left Before These"))
                .unwrap_or_default();
            let r = entry(ui, on, |ui| {
                badge(ui, colour(kind), kind.letter());
                ui.label(text(format!("{} {n} · {}", kind.name(), short_fix(kind))));
            })
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .on_hover_text(format!(
                "{n} Faults, {elements} {}{}\nFix: {}{warning}\n{}",
                title(kind.elements()),
                self.decided_text(kind),
                kind.fix(),
                if on {
                    "Click Again Hides These"
                } else {
                    "Click Shows These On The Model"
                }
            ));
            if r.clicked() {
                action = Some(KeyAction::Choose((!on).then_some(kind)));
            }
            if on && let Some(d) = diagnosis(kind) {
                ui.horizontal(|ui| {
                    ui.add_space(22.0);
                    ui.label(text(d).italics());
                });
            }
        }
        action
    }

    /// The last report, once one is in.
    pub fn report(&self) -> Option<&Report> {
        self.report.as_ref()
    }

    /// " · 2 Kept, 1 Manual" for `kind`'s decided faults, or nothing.
    fn decided_text(&self, kind: Kind) -> String {
        let Some(report) = &self.report else {
            return String::new();
        };
        let (mut kept, mut manual) = (0, 0);
        for (i, f) in report.faults.iter().enumerate() {
            if f.kind == kind {
                match self.status(i) {
                    Some(Status::Keep) => kept += 1,
                    Some(Status::Manual) => manual += 1,
                    None => {}
                }
            }
        }
        match (kept, manual) {
            (0, 0) => String::new(),
            _ => format!(" · {kept} Kept, {manual} Manual"),
        }
    }

    /// Draws the dots over the canvas, and the open details card, and
    /// handles clicks on them. `ui` is the canvas's; `has_fix` says whether
    /// a kind's fix is built.
    pub fn dots(
        &mut self,
        ui: &mut Ui,
        canvas: &Canvas,
        has_fix: &dyn Fn(Kind) -> bool,
    ) -> Option<DotAction> {
        // A card that just moved frames its fault.
        if std::mem::take(&mut self.card_moved)
            && let Some(i) = self.card.and_then(|m| self.find(&m))
        {
            let b = self.report.as_ref()?.faults[i].bounds;
            return Some(DotAction::Zoom(b.0, b.1));
        }
        let mut action = self.card_ui(ui, canvas, has_fix);
        let report = self.report.as_ref()?;
        // Each fault's line, from its area to its dot.
        let all: Vec<(usize, Pos2, Pos2)> = report
            .faults
            .iter()
            .enumerate()
            .filter_map(|(i, f)| {
                let (from, to) = canvas.dot_line(f.anchor, f.outward)?;
                canvas.rect().contains(to).then_some((i, from, to))
            })
            .collect();
        // Kinds not shown, and faults just fixed, are hidden.
        let placed: Vec<(usize, Pos2, Pos2)> = all
            .into_iter()
            .filter(|&(i, _, _)| self.live(report.faults[i].kind) && !self.is_fixed(i))
            .collect();
        // Merge dots that sit close, by a grid of MERGE_PX cells.
        let mut clusters: Vec<(Pos2, Vec<usize>)> = Vec::new();
        let mut grid: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        let cell = |p: Pos2| {
            (
                (p.x / MERGE_PX).floor() as i32,
                (p.y / MERGE_PX).floor() as i32,
            )
        };
        for (k, &(_, _, to)) in placed.iter().enumerate() {
            let (cx, cy) = cell(to);
            let near = (-1..=1)
                .flat_map(|dx| (-1..=1).map(move |dy| (cx + dx, cy + dy)))
                .filter_map(|c| grid.get(&c))
                .flatten()
                .copied()
                .find(|&c| clusters[c].0.distance(to) < MERGE_PX);
            match near {
                Some(c) => clusters[c].1.push(k),
                None => {
                    grid.entry((cx, cy)).or_default().push(clusters.len());
                    clusters.push((to, vec![k]));
                }
            }
        }
        let painter = ui.painter_at(canvas.rect());
        let font = FontId::proportional(11.0);
        let card = self.card.and_then(|m| self.find(&m));
        for (c, (at, members)) in clusters.iter().enumerate() {
            let first = &report.faults[placed[members[0]].0];
            let kinds_differ = members
                .iter()
                .any(|&m| report.faults[placed[m].0].kind != first.kind);
            let fill = if kinds_differ {
                Color32::from_gray(90)
            } else {
                colour(first.kind)
            };
            let line = Stroke::new(1.5, fill);
            for &m in members.iter().take(32) {
                painter.line_segment([placed[m].1, *at], line);
            }
            let merged = members.len() > 1;
            let radius = if merged { MERGED_DOT } else { DOT };
            let selected = members
                .iter()
                .any(|&m| self.selected[placed[m].0] || card == Some(placed[m].0));
            painter.circle_filled(*at, radius, fill);
            painter.circle_stroke(
                *at,
                radius,
                Stroke::new(
                    if selected { 2.5 } else { 1.0 },
                    if selected {
                        Color32::BLACK
                    } else {
                        Color32::WHITE
                    },
                ),
            );
            let label = if merged {
                members.len().to_string()
            } else {
                first.kind.letter().to_owned()
            };
            painter.text(
                *at,
                Align2::CENTER_CENTER,
                label,
                font.clone(),
                Color32::WHITE,
            );
            // A decided fault keeps its colour, with its mark on the rim.
            if !merged && let Some(s) = self.status(placed[members[0]].0) {
                let rim = *at + Vec2::new(radius * 0.8, -radius * 0.8);
                painter.circle_filled(rim, 5.5, Color32::WHITE);
                // Drawn, not typed: the UI font has neither ✓ nor ✎.
                let ink = Stroke::new(1.5, Color32::BLACK);
                let p = |x: f32, y: f32| rim + Vec2::new(x, y);
                if s == Status::Keep {
                    painter.line_segment([p(-3.0, 0.0), p(-1.0, 2.5)], ink);
                    painter.line_segment([p(-1.0, 2.5), p(3.0, -2.5)], ink);
                } else {
                    painter.line_segment([p(-2.5, 2.5), p(2.5, -2.5)], ink);
                    painter.line_segment([p(-3.0, 3.0), p(-2.0, 3.0)], ink);
                }
            }
            let hit = egui::Rect::from_center_size(*at, Vec2::splat(radius * 2.0));
            let r = ui.interact(hit, ui.id().with(("fault_dot", c)), Sense::click());
            let r = if merged {
                r.on_hover_text(format!("{} Faults · Click Zooms In", members.len()))
            } else {
                r.on_hover_text(format!(
                    "{}: {} {}, {:.2} mm · Click For Details",
                    first.kind.name(),
                    first.elements,
                    title(first.kind.elements()),
                    first.size()
                ))
            };
            if r.clicked() {
                if merged {
                    let (mut lo, mut hi) = first.bounds;
                    for &m in members {
                        let b = report.faults[placed[m].0].bounds;
                        lo = lo.min(b.0);
                        hi = hi.max(b.1);
                    }
                    action = Some(DotAction::Zoom(lo, hi));
                } else {
                    // One fault: its card opens, the view framing it.
                    self.review.clear();
                    self.card = Some((first.kind, first.bounds));
                    self.card_moved = true;
                }
            }
        }
        action
    }

    /// The details card of the fault whose card is open, beside its dot.
    fn card_ui(
        &mut self,
        ui: &mut Ui,
        canvas: &Canvas,
        has_fix: &dyn Fn(Kind) -> bool,
    ) -> Option<DotAction> {
        let mark = self.card?;
        let Some(i) = self.find(&mark) else {
            // Gone since: the check that followed its fix confirmed it.
            self.next_card();
            return None;
        };
        let f = self.report.as_ref()?.faults[i].clone();
        let status = self.status(i);
        let at = canvas
            .dot_line(f.anchor, f.outward)
            .map_or(canvas.rect().center(), |(_, to)| to);
        let left = self.review.len();
        let mut action = None;
        let mut choice: Option<Option<Option<Status>>> = None;
        let mut next = false;
        let mut close = false;
        let mut back = false;
        let manual_mode = self.manual;
        egui::Area::new(egui::Id::new("fault_card"))
            .fixed_pos(at + Vec2::new(16.0, -12.0))
            .order(egui::Order::Foreground)
            .constrain_to(canvas.rect())
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.set_width(230.0);
                    ui.horizontal(|ui| {
                        badge(ui, colour(f.kind), f.kind.letter());
                        ui.strong(f.kind.name());
                        if ui.small_button("×").on_hover_text("Close · Esc").clicked() {
                            close = true;
                        }
                    });
                    ui.label(format!(
                        "Size {:.2} mm · {} {}",
                        f.size(),
                        f.elements,
                        title(f.kind.elements())
                    ));
                    ui.label(format!("Fix: {}", f.kind.fix()));
                    match status {
                        Some(Status::Keep) => ui.weak("Kept As Detail"),
                        Some(Status::Manual) => ui.weak("To Repair By Hand"),
                        None => ui.weak("Waiting For A Fix"),
                    };
                    if left > 0 {
                        ui.weak(format!("{left} More To Review"));
                    }
                    ui.horizontal(|ui| {
                        let fixable = has_fix(f.kind);
                        if ui
                            .add_enabled(fixable, egui::Button::new("Fix"))
                            .on_hover_text("Fixes This Fault Only · One Undo Step")
                            .on_disabled_hover_text("No Fix Built For This Yet")
                            .clicked()
                        {
                            action = Some(DotAction::Fix(f.kind, f.bounds));
                        }
                        let manual = status == Some(Status::Manual);
                        if ui
                            .selectable_label(manual_mode, "Manual")
                            .on_hover_text("Repair By Hand Here: The Fault Stays In View")
                            .clicked()
                        {
                            if manual_mode {
                                back = true;
                            } else {
                                if !manual {
                                    choice = Some(Some(Some(Status::Manual)));
                                }
                                action = Some(DotAction::Manual(f.bounds));
                            }
                        }
                        let keep = status == Some(Status::Keep);
                        if ui
                            .selectable_label(keep, "Keep")
                            .on_hover_text("Real Detail: Bulk Fixes Pass It By")
                            .clicked()
                        {
                            choice = Some(Some((!keep).then_some(Status::Keep)));
                        }
                        if ui.button("Next").clicked() {
                            next = true;
                        }
                    });
                    if manual_mode {
                        ui.separator();
                        ui.weak("Repair By Hand");
                        ui.horizontal_wrapped(|ui| {
                            for name in MANUAL_TOOLS {
                                let built = crate::commands::command(name).is_some();
                                let size = Vec2::splat(26.0);
                                let r = ui.add_enabled(built, egui::Button::new("").min_size(size));
                                let colour = if built {
                                    ui.visuals().widgets.inactive.fg_stroke.color
                                } else {
                                    ui.visuals()
                                        .widgets
                                        .inactive
                                        .fg_stroke
                                        .color
                                        .gamma_multiply(0.4)
                                };
                                crate::icons::paint(ui.painter(), r.rect, name, colour);
                                let r = r
                                    .on_hover_text(name)
                                    .on_disabled_hover_text(format!("{name} — not available yet"));
                                if r.clicked() {
                                    action = Some(DotAction::Tool(name));
                                }
                            }
                        });
                        if ui
                            .button("Back")
                            .on_hover_text("Back To The Step · Esc")
                            .clicked()
                        {
                            back = true;
                        }
                    }
                });
            });
        if let Some(Some(s)) = choice {
            self.decide(mark, s);
            // Keep moves on; Manual stays, so the fault keeps its focus.
            next = s == Some(Status::Keep);
        }
        if matches!(action, Some(DotAction::Manual(_))) {
            self.manual = true;
        }
        if back {
            self.manual = false;
        }
        if close {
            self.manual = false;
            self.close_card();
        } else if next {
            self.next_card();
        }
        action
    }
}

/// Whether two boxes meet, allowing for 1 % of their size.
fn boxes_meet(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> bool {
    let slack = DVec3::splat(0.01 * ((a.1 - a.0).length() + (b.1 - b.0).length()) + 1e-6);
    a.0.cmple(b.1 + slack).all() && a.1.cmpge(b.0 - slack).all()
}

/// One choice of the key's menu, laid out by `add`, filled when `on`.
fn entry(ui: &mut Ui, on: bool, add: impl FnOnce(&mut Ui)) -> egui::Response {
    let fill = if on {
        ui.visuals().selection.bg_fill
    } else {
        Color32::TRANSPARENT
    };
    egui::Frame::new()
        .fill(fill)
        .corner_radius(4)
        .inner_margin(egui::Margin::symmetric(4, 1))
        .show(ui, |ui| {
            ui.horizontal(add);
        })
        .response
        .interact(Sense::click())
}

/// A small disc in `fill` with `letter` on it, laid out in `ui`.
fn badge(ui: &mut Ui, fill: Color32, letter: &str) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(16.0), Sense::hover());
    ui.painter().circle_filled(rect.center(), 7.5, fill);
    ui.painter().text(
        rect.center(),
        Align2::CENTER_CENTER,
        letter,
        FontId::proportional(10.0),
        Color32::WHITE,
    );
}

/// A kind's fix in a word or two, for its line.
fn short_fix(kind: Kind) -> &'static str {
    match kind.stage() {
        0 => "Weld",
        1 => "Degenerate",
        2 => "Remove Small Components",
        3 => "Split",
        4 => "Zip, Fill",
        5 => "Orient",
        6 => "Improve Triangles",
        7 => "Resolve",
        8 => "Manual",
        9 => "Thicken Walls",
        _ => "Hollow",
    }
}

/// "edges" → "Edges".
fn title(word: &str) -> String {
    let mut c = word.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

/// Adds those of `faults` that `report` does not hold already; returns
/// those added.
fn add_new(report: &mut Report, faults: Vec<Fault>) -> Vec<Fault> {
    let added: Vec<Fault> = faults
        .into_iter()
        .filter(|f| !report.faults.iter().any(|g| g.same_as(f.kind, f.bounds)))
        .collect();
    report.faults.extend(added.iter().cloned());
    added
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_kind_has_its_own_letter() {
        let mut letters: Vec<&str> = Kind::ALL.iter().map(|k| k.letter()).collect();
        letters.sort_unstable();
        letters.dedup();
        assert_eq!(letters.len(), Kind::ALL.len());
        assert_eq!(colour(Kind::OpenEdges), Color32::from_rgb(35, 105, 230));
        assert_eq!(title("faces"), "Faces");
    }

    #[test]
    fn nothing_is_inspected_until_asked_and_a_new_file_forgets() {
        let mut f = Faults::default();
        assert!(!f.inspected, "a file opens unchecked");
        f.inspected = true;
        f.clear();
        assert!(!f.inspected, "another file starts unchecked");
    }

    #[test]
    fn a_report_arrives_and_selects_nothing() {
        let mut f = Faults::default();
        let mut m = RawMesh::new("open quad");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2, 3]);
        f.start(&m, Values::default());
        while !f.poll() {
            std::thread::yield_now();
        }
        assert!(!f.busy());
        assert_eq!(f.selected, [false]);
        assert!(
            f.outlines().is_empty(),
            "nothing shows until a kind is chosen"
        );
        f.show_only(Some(vec![Kind::OpenEdges]));
        assert_eq!(f.outlines().len(), 4);
        f.clear();
        assert!(f.outlines().is_empty() && f.shells().is_none());
    }

    /// A report of one small and one large Open Edges fault, as if checked.
    fn two_faults() -> Faults {
        let mut f = Faults::default();
        let mut m = RawMesh::new("two");
        for (x, s) in [(0.0f32, 0.5f32), (10.0, 5.0)] {
            let a = m.add_vertex([x, 0.0, 0.0]);
            let b = m.add_vertex([x + s, 0.0, 0.0]);
            let c = m.add_vertex([x, s, 0.0]);
            m.add_face(&[a, b, c]);
        }
        f.start(&m, Values::default());
        while !f.poll() {
            std::thread::yield_now();
        }
        // Since 0.0.39 nothing shows until a kind is chosen.
        f.show_only(Some(vec![Kind::OpenEdges]));
        f
    }

    #[test]
    fn select_all_stops_at_the_limit() {
        let mut f = two_faults();
        let o = [Kind::OpenEdges];
        assert_eq!(f.split_counts(&o, 1.0), (1, 1));
        assert_eq!(f.select_up_to(&o, 1.0), 1);
        f.mark_selected_fixed();
        assert_eq!(f.split_counts(&o, 1.0), (0, 1), "the fixed one is hidden");
        f.start_review(&o, 1.0);
        assert_eq!(f.reviewing(), 1);
    }

    #[test]
    fn a_card_closes_when_its_kind_is_hidden() {
        let mut f = two_faults();
        let o = [Kind::OpenEdges];
        f.start_review(&o, 0.0);
        assert!(f.card.is_some(), "a card opens");
        // All hides nothing: the card stays.
        f.show_only(None);
        assert!(f.card.is_some());
        f.show_only(Some(vec![Kind::OpenEdges]));
        assert!(f.card.is_some(), "its own kind keeps it");
        f.show_only(Some(vec![Kind::SelfIntersections]));
        assert!(f.card.is_none(), "another kind closes it");
    }

    #[test]
    fn decisions_hold_and_bulk_passes_them_by() {
        let mut f = two_faults();
        let o = [Kind::OpenEdges];
        let small = (0..3)
            .filter_map(|i| f.mark(i))
            .find(|m| m.0 == Kind::OpenEdges && m.1.1.x < 1.0)
            .unwrap();
        f.decide(small, Some(Status::Keep));
        assert_eq!(f.select_up_to(&o, 100.0), 1, "the kept one is passed by");
        // A new check of the same mesh keeps the decision.
        let report = f.report.clone();
        f.report = report;
        assert_eq!(f.split_counts(&o, 100.0), (1, 0));
        f.decide(small, None);
        assert_eq!(f.split_counts(&o, 100.0), (2, 0));
    }
}
