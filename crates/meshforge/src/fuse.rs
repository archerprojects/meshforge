//! MeshForge — Fuse, the step box | v1.0.0 | Thursday 31 December 2026
//!
//! Fuse is the repair command (production notes §2 items 21 and 22): its
//! steps run one at a time, in order, over the faults present. Built so far:
//! **Weld** (`forge_repair::weld`), then **Degenerate**
//! (`forge_repair::degenerate`: slivers cleared, the surface moved by less
//! than the Degenerate Distance), then **Remove Small Components**
//! (`forge_repair::components`; a Clean tool, run in the same box, third
//! in the order of the fixes, §2 item 21), then **Split**
//! (`forge_repair::split`: faces deleted where the surface is not manifold,
//! the holes left for Fill, small pieces cut loose deleted too), then
//! **Zip** (`forge_repair::zip`: cracks narrower than the Zip Distance
//! closed, T-vertices split and the sides joined), then **Fill**, Flat or
//! Faired (`forge_repair::fill`: holes closed over their own rings, rims
//! turned back over a hole opened; Faired refined and blended into the
//! surface), then **Orient** (`forge_repair::orient`: faces turned to
//! agree, pieces found inside out by ray casting turned whole), then
//! **Improve Triangles** for Folded Faces and Needle Triangles
//! (`forge_repair::improve`: folded edges turned, folded points moved,
//! within the Fold Distance; needles' short edges collapsed within the
//! Needle Distance; a Generate
//! tool, run in the same box, before Resolve Self-Intersections in the
//! order of the fixes), then **Make Planar Faces** (`forge_repair::planar`:
//! bent faces split into triangles, or flattened within the Planar
//! Distance; a Repair tool, run in the same box), then **Resolve
//! Self-Intersections** (`forge_repair::resolve`: crossings cut exactly,
//! the solid's outer skin kept, groups that cannot come out whole left as
//! they were; run on a worker, as it takes long on scan-size meshes).
//! **Next** goes on to the next step built that has faults.
//!
//! The **step box** sits in the canvas's bottom corner beside Operation
//! Inputs. It opens from the Fuse tool, or when the fault key's choice is a
//! kind it fixes; only the kinds at hand are shown (`faults.rs`); the canvas can be orbited,
//! panned and zoomed, while other tools are blocked. The step's value (Weld
//! Distance, Degenerate Distance, Zip Distance, Fold Distance) is typed in Operation
//! Inputs.
//!
//! In the box: the step's faults and what else it will do (points to join,
//! loose points), and **Select All**, **Fix** (the selected dots' areas;
//! one undo step), **Next** and **Close**. Weld's, Degenerate's and Zip's
//! Select All take the whole mesh: they change the surface by no more than
//! their distance and cannot lose detail; Orient's too, as it moves no
//! point. The other steps' Select All stops at a
//! size limit ([`Step::limited`], typed in Operation Inputs, default 1 % of
//! the model's size; for Fill, the Max Hole Size, default 0.1 mm), and
//! **Review** works through the larger faults one by one, each on its
//! details card (`faults.rs`). The shell carries out what is clicked
//! ([`FuseAction`]).

use egui::{Align2, Button, Ui};
use forge_repair::inspect::Kind;

use crate::faults::Faults;

/// A step of the step box, in the order of the fixes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Points within the Weld Distance joined.
    Weld,
    /// Slivers under the Degenerate Distance cleared.
    Degenerate,
    /// Small pieces deleted.
    RemoveSmall,
    /// Faces deleted where the surface is not manifold.
    Split,
    /// Cracks closed within the Zip Distance.
    Zip,
    /// Holes closed.
    Fill,
    /// Faces turned to agree and face outward.
    Orient,
    /// Folds unfolded within the Fold Distance.
    Improve,
    /// Bent faces split, or flattened within the Planar Distance.
    Planar,
    /// Crossings cut and the solid's outer skin kept.
    Resolve,
}

impl Step {
    /// Every step built, in the order of the fixes.
    pub const ALL: [Step; 10] = [
        Step::Weld,
        Step::Degenerate,
        Step::RemoveSmall,
        Step::Split,
        Step::Zip,
        Step::Fill,
        Step::Orient,
        Step::Improve,
        Step::Planar,
        Step::Resolve,
    ];

    /// The step's name as shown.
    pub fn name(self) -> &'static str {
        match self {
            Step::Weld => "Weld",
            Step::Degenerate => "Degenerate",
            Step::RemoveSmall => "Remove Small Components",
            Step::Split => "Split",
            Step::Zip => "Zip",
            Step::Fill => "Fill",
            Step::Orient => "Orient",
            Step::Improve => "Improve Triangles",
            Step::Planar => "Make Planar Faces",
            Step::Resolve => "Resolve Self-Intersections",
        }
    }

    /// The box's title: Fuse's steps under Fuse, the Clean and Generate
    /// tools by name.
    pub fn title(self) -> String {
        match self {
            Step::Weld
            | Step::Degenerate
            | Step::Split
            | Step::Zip
            | Step::Fill
            | Step::Orient
            | Step::Resolve => {
                format!("Fuse · {}", self.name())
            }
            Step::RemoveSmall | Step::Improve | Step::Planar => self.name().to_owned(),
        }
    }

    /// The step that fixes `kind`, if built.
    pub fn for_kind(kind: Kind) -> Option<Step> {
        Step::ALL.into_iter().find(|s| s.kinds().contains(&kind))
    }

    /// Whether Select All stops at a size limit, larger faults reviewed
    /// one by one: every step that could lose detail.
    pub fn limited(self) -> bool {
        !matches!(
            self,
            Step::Weld | Step::Degenerate | Step::Zip | Step::Orient | Step::Planar
        )
    }

    /// The steps after this one, in order.
    pub fn after(self) -> impl Iterator<Item = Step> {
        Step::ALL
            .into_iter()
            .skip_while(move |s| *s != self)
            .skip(1)
    }

    /// The kinds of fault the step fixes.
    pub fn kinds(self) -> &'static [Kind] {
        match self {
            Step::Weld => &[Kind::ZeroLengthEdges, Kind::DuplicateFaces],
            Step::Degenerate => &[Kind::ZeroAreaFaces],
            Step::RemoveSmall => &[Kind::SmallComponents],
            Step::Split => &[Kind::OverSharedEdges, Kind::NonManifoldPoints],
            Step::Zip | Step::Fill => &[Kind::OpenEdges],
            Step::Orient => &[Kind::FlippedNormals],
            Step::Improve => &[Kind::FoldedFaces, Kind::NeedleTriangles],
            Step::Planar => &[Kind::NonFlatFaces],
            Step::Resolve => &[Kind::SelfIntersections],
        }
    }
}

/// What was clicked in the step box.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FuseAction {
    /// Select every dot of the step, and the whole mesh for Fix.
    SelectAll,
    /// Fix the selection (or the whole mesh after Select All).
    Fix,
    /// Go on to the next step.
    Next,
    /// Work through the faults over the limit, one by one.
    Review,
    /// Close Fuse.
    Close,
}

/// Fuse's state.
#[derive(Debug, Default)]
pub struct Fuse {
    /// The step open, if Fuse is open.
    pub step: Option<Step>,
    /// Split-only shortcut, independent of the saved planar preference.
    pub split_only: bool,
    /// Select All was clicked: Fix works on the whole mesh.
    pub whole: bool,
    /// Loose points in the shown mesh, counted when it last changed.
    pub loose: usize,
    /// Each step's size limit as typed, in mm; `None` uses the default.
    pub limits: [Option<f64>; Step::ALL.len()],
}

impl Fuse {
    /// Whether Fuse is open.
    pub fn open(&self) -> bool {
        self.step.is_some()
    }

    /// The step box, in the canvas's bottom corner at `corner` (beside
    /// Operation Inputs), pinned by `pivot`. Returns what was clicked.
    pub fn step_box(
        &mut self,
        ctx: &egui::Context,
        corner: egui::Pos2,
        pivot: Align2,
        faults: &Faults,
        counts: Option<(usize, usize)>,
    ) -> Option<FuseAction> {
        let step = self.step?;
        let mut action = None;
        egui::Area::new(egui::Id::new("fuse_step_box"))
            .fixed_pos(corner)
            .pivot(pivot)
            .order(egui::Order::Middle)
            .show(ctx, |ui| {
                egui::Frame::new()
                    .fill(ui.visuals().panel_fill)
                    .stroke(ui.visuals().widgets.noninteractive.bg_stroke)
                    .inner_margin(6.0)
                    .show(ui, |ui| {
                        ui.set_width(230.0);
                        if self.split_only {
                            ui.strong("Split Non-Planar Faces");
                        } else {
                            ui.strong(step.title());
                        }
                        if faults.busy() {
                            ui.weak("Inspecting…");
                        }
                        lines(ui, step, faults, self.loose);
                        if let Some((within, larger)) = counts {
                            ui.label(format!("Up To Limit: {within} · Larger: {larger}"));
                        }
                        ui.horizontal(|ui| {
                            let busy = faults.busy();
                            if ui
                                .add_enabled(!busy, Button::new("Select All"))
                                .on_hover_text(if step.limited() {
                                    "Selects The Dots Up To The Size Limit"
                                } else {
                                    "Selects Every Dot Of This Step, And The Whole Mesh"
                                })
                                .clicked()
                            {
                                action = Some(FuseAction::SelectAll);
                            }
                            let can_fix =
                                !busy && (self.whole || !faults.selected_regions().is_empty());
                            if ui
                                .add_enabled(can_fix, Button::new("Fix"))
                                .on_hover_text("Fixes The Selection · One Undo Step")
                                .on_disabled_hover_text("Select Dots, Or Select All")
                                .clicked()
                            {
                                action = Some(FuseAction::Fix);
                            }
                            if let Some((_, larger)) = counts
                                && ui
                                    .add_enabled(!busy && larger > 0, Button::new("Review"))
                                    .on_hover_text("Works Through The Larger Ones, Biggest First")
                                    .clicked()
                            {
                                action = Some(FuseAction::Review);
                            }
                            if ui.button("Next").clicked() {
                                action = Some(FuseAction::Next);
                            }
                            if ui.button("Close").clicked() {
                                action = Some(FuseAction::Close);
                            }
                        });
                    });
            });
        action
    }
}

/// The step's counts, one per line.
fn lines(ui: &mut Ui, step: Step, faults: &Faults, loose: usize) {
    let n = faults.count_kinds(step.kinds());
    let letters: Vec<&str> = step.kinds().iter().map(|k| k.letter()).collect();
    ui.label(format!("Faults ({}): {n}", letters.join(", ")));
    ui.weak("Select Dots Or Select All, Then Fix");
    if step == Step::Weld {
        if let Some(j) = faults.joinable() {
            ui.label(format!("Points To Join: {j}"));
        }
        ui.label(format!("Loose Points: {loose}"));
    }
    if step == Step::RemoveSmall
        && let Some(n) = faults.shells()
    {
        ui.label(format!("Pieces: {n} · The Biggest Always Stays"));
    }
    if step == Step::Split {
        ui.label("Faces Are Removed · Holes Left Are Closed By Fill");
        ui.weak("Small Pieces Cut Loose Go Too");
    }
    if step == Step::Degenerate {
        ui.label("Slivers Cleared · The Surface Moves Less Than The Distance");
    }
    if step == Step::Zip {
        ui.label("Cracks Closed · No Point Moves Further Than The Distance");
        ui.weak("Holes Left Are Closed By Fill");
    }
    if step == Step::Fill {
        ui.label("Each Hole Closed Over Its Own Edge");
        ui.weak("Faired Adds Points And Blends Into The Surface");
    }
    if step == Step::Orient {
        ui.label("Faces Turned To Agree · Pieces Inside Out Turned Whole");
        ui.weak("No Point Moves");
    }
    if step == Step::Improve {
        ui.label("Folds: Edges Turned, Points Moved · Within The Fold Distance");
        ui.label("Needles: Short Edges Collapsed · Within The Needle Distance");
    }
    if step == Step::Planar {
        ui.label("Split: Cut Into Triangles · No Point Moves");
        ui.label("Flatten: Corners Onto The Face · Within The Planar Distance");
    }
    if step == Step::Resolve {
        ui.label("Crossings Cut Exactly · The Solid's Outer Skin Kept");
        ui.weak("Groups That Cannot Come Out Whole Are Left");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_follow_the_order_of_the_fixes() {
        assert_eq!(
            Step::for_kind(Kind::SmallComponents),
            Some(Step::RemoveSmall)
        );
        assert_eq!(Step::for_kind(Kind::OverSharedEdges), Some(Step::Split));
        assert_eq!(Step::for_kind(Kind::NonManifoldPoints), Some(Step::Split));
        assert_eq!(Step::for_kind(Kind::OpenEdges), Some(Step::Zip));
        assert_eq!(Step::for_kind(Kind::FlippedNormals), Some(Step::Orient));
        assert_eq!(Step::Orient.title(), "Fuse · Orient");
        assert!(!Step::Orient.limited());
        assert_eq!(
            Step::Weld.after().collect::<Vec<_>>(),
            [
                Step::Degenerate,
                Step::RemoveSmall,
                Step::Split,
                Step::Zip,
                Step::Fill,
                Step::Orient,
                Step::Improve,
                Step::Planar,
                Step::Resolve
            ]
        );
        assert_eq!(Step::Improve.after().count(), 2);
        assert_eq!(Step::Planar.after().count(), 1);
        assert_eq!(Step::Resolve.after().count(), 0);
        assert_eq!(Step::Resolve.title(), "Fuse · Resolve Self-Intersections");
        assert_eq!(Step::for_kind(Kind::SelfIntersections), Some(Step::Resolve));
        assert!(Step::Resolve.limited());
        assert_eq!(Step::Planar.title(), "Make Planar Faces");
        assert_eq!(Step::for_kind(Kind::NonFlatFaces), Some(Step::Planar));
        assert!(!Step::Planar.limited());
        assert_eq!(Step::Improve.title(), "Improve Triangles");
        assert_eq!(Step::Fill.title(), "Fuse · Fill");
        assert_eq!(Step::RemoveSmall.title(), "Remove Small Components");
        assert_eq!(Step::Split.title(), "Fuse · Split");
        let stages: Vec<u8> = Step::ALL.iter().map(|s| s.kinds()[0].stage()).collect();
        assert!(stages.windows(2).all(|w| w[0] <= w[1]));
        assert_eq!(Step::Zip.title(), "Fuse · Zip");
        assert!(!Step::Zip.limited());
    }

    #[test]
    fn weld_fixes_what_joining_points_removes() {
        assert_eq!(Step::Weld.name(), "Weld");
        assert_eq!(
            Step::Weld.kinds(),
            [Kind::ZeroLengthEdges, Kind::DuplicateFaces]
        );
        assert_eq!(Step::for_kind(Kind::ZeroAreaFaces), Some(Step::Degenerate));
        assert_eq!(Step::for_kind(Kind::FoldedFaces), Some(Step::Improve));
        assert!(!Step::Degenerate.limited());
        let f = Fuse::default();
        assert!(!f.open() && !f.whole);
    }
}
