//! MeshForge — UI layout shell | v1.0.0 | Thursday 31 December 2026
//!
//! The application layout:
//!
//! * **Top bar** — File, Edit, View and Help menus, opening downward (only
//!   settings sit in menus; operations sit in the panels); the save status
//!   at the right end: Save Version, the file name and a dot (red never
//!   saved, yellow unsaved changes, green saved).
//! * **Bottom bar** — the display switch (Wireframe, Solid, Solid + Edges;
//!   Flat, Smooth or Matcap shading; X-Ray) at the end opposite
//!   Operation Inputs, and the status line: hints and messages, terse and
//!   capitalised.
//! * **Operations Bar** — a slim strip on the right or left window edge
//!   (View menu), in the canvas's background colour: the
//!   tabs from its top, one per procedure (Inspect, Clean & Repair,
//!   Generate), and at its foot, beside Operation Inputs, the camera icons
//!   running up from the View Pie in the corner: Perspective / Parallel,
//!   Orbit, Pan, Zoom.
//!   A tab opens its panel over the canvas edge when the pointer rests on it
//!   or it is clicked; one panel shows at a time; clicking the open tab
//!   closes it.
//! * **Panels** — titled groups of tool buttons, an icon or a short label
//!   each; the Select group is pinned at every panel's foot, just above
//!   Operation Inputs, one arrangement shared by all tabs (`UI_STANDARD.md`
//!   §3.1). View → Customise Toolbars lets buttons be dragged between groups
//!   or to the Hidden tray, groups be moved up and down, and groups float
//!   over the canvas as toolbars; the Select group and each tab keep their
//!   own arrangements in `settings.toml` (`panel_layout.rs`).
//! * **Operation Inputs** — a fixed box in the canvas's bottom corner on the
//!   Operations Bar's side, collapsed to its title while nothing needs values;
//!   the open tool's values are typed there (Inspect's, so far).
//! * **Fuse** — the repair steps, one at a time, in a step box beside
//!   Operation Inputs (`fuse.rs`); each Fix is one undo step, and an edit
//!   marks the file unsaved. Undo and Redo are in the Select group, and on Ctrl+Z and Ctrl+Y.
//! * **Selection** — the Select group's Tweak, Select Box, Select Lasso and
//!   Select Circle (`select.rs`), with each tool's mode and the circle's
//!   diameter in Operation Inputs; Select All, Select None and Invert. Each
//!   change of selection is one undo step and leaves the file saved.
//! * **Vertex groups** — their own **Vertex Groups** tab, last on the
//!   Operations Bar (SD-MF-014), the panel drawn as Blender 4.0.2's window
//!   (`vgroups.rs`, SD-MF-011, SD-MF-015); the Select group's Groups button
//!   opens the tab, and the procedure shows on the bottom line while it is
//!   open. View → Vertex Group Weights draws the active group's weights,
//!   with Zero Weights (None, Active, All). Hollow preserves the active
//!   group. Each change is one undo step and marks the file unsaved.
//! * **Hollow** — Generate → Mesh (`hollow.rs`): Wall Thickness and Grid
//!   Size in Operation Inputs, the picked vertex groups preserved; Preview
//!   on a worker, then Apply or Cancel; Not Hollowed (H) dots for the
//!   faces left solid.
//! * **Thicken Walls** — Generate → Mesh, and T in the fault key
//!   (`thicken.rs`): a table of vertex groups in Operation Inputs; Preview
//!   on a worker, then Apply or Cancel.
//! * **Thicken Shell** — Generate → Mesh (`thicken.rs`): an open sheet
//!   thickened by vertex group, one Side for the sheet; Preview, Apply,
//!   Cancel.
//! * **Statistics overlay** (Overwatch, Tuesday 10 November 2026, as
//!   SketchSmith's Statistics): plain lines in the canvas's top corner away
//!   from the Operations Bar: the mesh's name, Faces, Points and Shells, its
//!   size and (closed) volume (`forge_analyse::statistics`, worked out on a
//!   worker when the shape changes); after Inspect, one line per fault kind
//!   (`faults.rs`), a click showing that kind's dots and its diagnosis
//!   (`fixplan.rs`); and Run Fixes With Minimum Degradation. View → Show
//!   Statistics turns it on and off. The fault key no longer sits on the top
//!   bar.
//! * **Inspect** — runs when the Inspect tool is clicked (Overwatch, Monday
//!   9 November 2026: a file opens on a clean canvas, the key reading Not
//!   Inspected), then again after each edit until another file opens; its
//!   fault dots are drawn over the canvas and its key is the statistics
//!   overlay's lines, one per kind (`faults.rs`). Fuse, Remove Small Components and Hollow ask for it
//!   first.
//! * **Objects box** — the list of objects, collapsible, in the opposite
//!   bottom corner, above the display switch (View → Show Objects box).
//! * **Preferences** — Edit → Preferences…: units, autosave, the
//!   printer's Minimum Wall (Thin Faces and Hollow use it),
//!   and the list of every action with its key (`keys.rs`).
//! * **File** — New, Open…, Open Recent, Save (numbered copies beside the file),
//!   Save As…, Export…, Quit (`files.rs`); the status line says what
//!   happened. The top bar's Save Version button saves as File → Save does,
//!   and the save status shows the current file: a green dot once opened or
//!   saved, red with no file.
//! * **Keys** — a tap of right Ctrl opens the last panel or hides the open
//!   one; a tap of right Alt opens the view pie at the cursor.
//!
//! Commands not built yet are greyed, with the hover text "not available
//! yet". Settings and the recent-files list are loaded at start and saved
//! on quit.

use std::sync::Arc;

use egui::{Align, Button, CentralPanel, Layout, Panel, ScrollArea, Ui, Vec2};
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection;
use forge_render::camera::Projection;

use crate::APP_NAME;
use crate::canvas::{Canvas, NavTool};
use crate::commands::{self, Command, TABS, ToolSlot};
use crate::faults::{DotAction, Faults, KeyAction};

/// Only commit a worker's edits to the exact mesh it started with.
struct ChainJob {
    result: std::sync::mpsc::Receiver<anyhow::Result<Vec<(Step, Edit, Recorded)>>>,
    started: std::time::Instant,
    source: (u64, u64),
    object: u32,
    routine: Option<String>,
}

/// What a click in the statistics overlay asked for.
enum Overlay {
    /// Show this kind's dots only, or none.
    Choose(Option<Kind>),
    /// Run Fixes With Minimum Degradation.
    Chain,
}
use crate::files::{Event, Files};
use crate::fuse::{Fuse, FuseAction, Step};
mod slide_loop;
mod voxel;
use crate::hollow::{DEFAULT_WALL, HollowTool, first_fix};

/// Thicken Walls' and Thicken Shell's starting thickness, mm, when no
/// Minimum Wall is set: the old Minimum Wall default.
const START_THICKNESS: f64 = 1.0;
use crate::icons;
use crate::keys::{self, TapKey};
use crate::panel_layout::{GroupLayout, PanelLayout};
use crate::paths::AppPaths;
use crate::recent::Recent;
use crate::remesh::{Measured, Outcome, RemeshRow, RemeshTool, Setting};
use crate::routines::{Recorded, Recorder, Routine};
use crate::select::{SelectTool, mode_label};
use crate::settings::SelectMode;
use crate::settings::{DisplayMode, PanelSide, Settings, Shading, Units};
use crate::surface_check::SurfaceTool;
use crate::thicken::{ShellTool, ThickenTool, justify_name, role_name, rule_name};
use forge_mesh::history::History;
use forge_repair::inspect::Kind;

/// Side of a panel's tool button, in points.
const TOOL_BUTTON_SIZE: f32 = 34.0;
/// Side of an icon button on the Operations Bar strip, in points.
const STRIP_BUTTON_SIZE: f32 = 26.0;
/// Where a newly floated toolbar appears (points), staggered per group.
const FLOAT_X: f32 = 120.0;
/// See [`FLOAT_X`].
const FLOAT_Y: f32 = 80.0;
/// Offset between newly floated toolbars, per group index.
const FLOAT_STAGGER: f32 = 24.0;
/// Width of a floating toolbar, in points.
const FLOAT_WIDTH: f32 = 200.0;
/// Width of the Operations Bar.
const TAB_BAR_WIDTH: f32 = 30.0;
/// How far a tab reaches onto the canvas, in points.
const TAB_PROTRUDE: f32 = 4.0;
/// Space between tabs, in points.
const TAB_GAP: f32 = 6.0;
/// Space before and after a tab's text, in points.
const TAB_TEXT_PAD: f32 = 10.0;
/// Corner radius of a tab's canvas side.
const TAB_RADIUS: u8 = 4;
/// A closed tab's fill.
const TAB_FILL: egui::Color32 = egui::Color32::from_gray(153);
/// A closed tab's fill under the pointer.
const TAB_HOVER: egui::Color32 = egui::Color32::from_gray(176);
/// A closed tab's text.
const TAB_TEXT: egui::Color32 = egui::Color32::from_gray(26);
/// How long the pointer rests on a tab before its panel opens.
const TAB_HOVER_SECS: f64 = 0.25;
/// A click this soon after the pointer opened a tab keeps it open.
const TAB_CLICK_GRACE_SECS: f64 = 0.6;
/// Panel slide time.
const PANEL_SLIDE_SECS: f32 = 0.15;
/// Panel width, in points.
const PANEL_WIDTH: f32 = 250.0;
/// How long a status-line message shows, in seconds.
const MESSAGE_SECS: f64 = 6.0;
/// The save-status dot for a file never saved.
const NEVER_SAVED: egui::Color32 = egui::Color32::from_rgb(220, 50, 47);
/// The save-status dot for unsaved changes.
const UNSAVED: egui::Color32 = egui::Color32::from_rgb(230, 180, 30);
/// The save-status dot for a file as opened or last saved.
const SAVED: egui::Color32 = egui::Color32::from_rgb(60, 170, 70);

/// A Thickness measurement and the lift it was measured with.
type ThicknessResult = (forge_analyse::thickness::Thickness, f64);

/// Which curvature the Curvature map draws (M08).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CurvMode {
    /// Mean curvature, 1/mm.
    Mean,
    /// Gaussian curvature as the angle deficit.
    Gaussian,
}

/// UI state for the layout shell.
pub struct Shell {
    paths: AppPaths,
    settings: Settings,
    recent: Recent,
    canvas: Canvas,
    quit_requested: bool,
    /// Autosave and crash recovery (`autosave.rs`, SD-MF-006).
    autosave: crate::autosave::Autosave,
    /// The mesh state last copied (revision, history changes).
    autosaved: Option<(u64, u64)>,
    /// Only mark the exact revision published by the worker as saved.
    autosaving: Option<(u64, u64)>,
    recovery_original: Option<crate::autosave::Recovery>,
    /// When the next copy falls due.
    autosave_due: Option<std::time::Instant>,
    /// Copies crashed sessions left, waiting for the recovery question.
    recover: Vec<crate::autosave::Recovery>,
    /// The window was asked to close; the File menu decides on the next
    /// frame (it may ask to save first).
    close_requested: bool,
    show_about: bool,
    /// The icon for Help → About, once loaded.
    about_icon: Option<egui::TextureHandle>,
    show_preferences: bool,
    /// While Preferences → Keys is capturing a chord live, the action being
    /// armed. Its next key press becomes the binding; `None` means not
    /// capturing. While it is `Some`, the global shortcut keys are suppressed
    /// so the pressed chord is captured, not dispatched.
    capturing_chord: Option<String>,
    /// The panel arrangements: the Select group's, then each tab's
    /// (`commands::layout_name`).
    layouts: Vec<PanelLayout>,
    /// View → Customise Toolbars is on.
    customising: bool,
    /// The Operations Bar's rectangle this frame.
    strip: egui::Rect,
    /// Each tab's rectangle and label this frame, in tab order.
    tab_layout: Vec<(egui::Rect, Arc<egui::Galley>)>,
    /// The tab whose panel is showing or sliding away.
    shown_tab: u8,
    /// The tab under the pointer and since when (seconds), for opening on a
    /// resting pointer.
    tab_hover: Option<(u8, f64)>,
    /// When a tab was last opened (seconds).
    tab_opened_at: f64,
    /// The File menu: the current file, and the work it runs.
    files: Files,
    /// A message for the status line, and when it was set (seconds).
    message: Option<(String, f64)>,
    /// The Inspector: its report, fault dots and key.
    faults: Faults,
    /// Fuse's step box and step.
    fuse: Fuse,
    /// The shown mesh's undo and redo.
    history: History,
    routines: Recorder,
    batch: crate::routines::BatchDialog,
    /// Resolve Self-Intersections running on a worker, if it is.
    resolving: Option<Resolving>,
    /// The Groups list is open in Operation Inputs.
    /// The Vertex Groups tab's panel (`vgroups.rs`).
    vgroups: crate::vgroups::VGroupPanel,
    /// The procedure hint last put on the bottom line.
    vgroup_hint: Option<&'static str>,
    /// Set Origin's choices are open in Operation Inputs.
    origin_open: bool,
    /// Export Canvas Image's window is open (SD-MF-007).
    image_open: bool,
    /// The Thickness map's values are open (SD-MF-008).
    thickness_open: bool,
    /// Measure is open (M08): point-to-point distance.
    measure_open: bool,
    /// Draw Quads (M16) is open: clicks draw quads on the reference surface.
    draw_quads_open: bool,
    /// Section is open (M08): the cross-section at a plane.
    section_open: bool,
    /// Section's plane normal axis: 0 = X, 1 = Y, 2 = Z.
    section_axis: u8,
    /// The section last shown — cursor, axis, area, perimeter; recomputed when
    /// the cursor or axis changes.
    section_shown: Option<([f64; 3], u8, f64, f64)>,
    /// Smooth's run (M12).
    smooth_tool: Slow,
    /// Unsharp Mask's run (Modify; forge-modify).
    unsharp_tool: Slow,
    /// Deform's run (Modify; forge-modify ARAP / Laplacian edit).
    deform_tool: Slow,
    /// Deform's handle vertex group (index into the active object's groups).
    deform_handle: Option<usize>,
    /// Deform's anchor vertex group, if any.
    deform_anchor: Option<usize>,
    /// Merge Detail's run (Modify; forge-modify Poisson merge / detail transfer).
    merge_tool: Slow,
    /// Merge Detail's donor object (shares the active object's topology).
    merge_donor: Option<u32>,
    /// Merge Detail's boundary/anchor vertex group, held as constraints.
    merge_boundary: Option<usize>,
    /// Transform's values are open (M02).
    transform_open: bool,
    /// Project's run (M16; SD-MF-008).
    project_tool: Slow,
    /// Bumped whenever previews are invalidated (clear, replacement, undo,
    /// redo); a running preview's token carries the value it had at launch (F02).
    preview_gen: u64,
    /// Align's values are open (M02).
    align_open: bool,
    /// Select by Condition's Operation Inputs are open (M02).
    select_by_condition_open: bool,
    /// Objects picked in the Objects box (Ctrl+click) for Combine.
    objects_picked: Vec<u32>,
    /// The object being renamed in the Objects box, and the text so far.
    object_renaming: Option<(u32, String)>,
    /// An Align preview is applied: the history's count when it was.
    align_preview: Option<u64>,
    /// Decimate's values are open, a Preview shown, one running (M12).
    decimate_open: bool,
    /// See `decimate_open`.
    decimate_previewing: bool,
    /// See `decimate_open`.
    decimate_running: Option<(
        std::sync::mpsc::Receiver<forge_remesh::decimate::Decimated>,
        std::time::Instant,
    )>,
    /// The mesh as opened: what Project pulls points back onto (Overwatch,
    /// Tuesday 24 November 2026).
    reference: Option<Arc<RawMesh>>,
    /// Transform's values, this session.
    transform: forge_mesh::transform::Transform,
    /// A Transform preview is applied: the history's count when it was,
    /// and the Pivot Point and 3D cursor it was made with.
    transform_preview: Option<(u64, crate::pivot::PivotPoint, [f64; 3])>,
    /// Plane Cut's values this session (M07, §4.7).
    plane_cut: crate::planecut::PlaneCutTool,
    /// Plane Cut's values are open in Operation Inputs.
    plane_cut_open: bool,
    /// The faces to cut, snapshotted when the tool opened: `Some` and non-empty
    /// means cut only these (the rest left whole); `None` cuts the whole active
    /// object.
    plane_cut_faces: Option<Vec<u32>>,
    /// A Plane Cut preview is applied: the history's count when it was, and
    /// the 3D cursor and values it was made with.
    plane_cut_preview: Option<(u64, [f64; 3], crate::planecut::PlaneCutTool)>,
    /// Mirror's values this session (M07, §4.7).
    mirror: crate::mirror::MirrorTool,
    /// Mirror's values are open in Operation Inputs.
    mirror_open: bool,
    /// The faces to mirror, snapshotted when the tool opens; None = whole object.
    mirror_faces: Option<Vec<u32>>,
    /// A Mirror preview is applied: the history's count when it was, and the
    /// 3D cursor and values it was made with.
    mirror_preview: Option<(u64, [f64; 3], crate::mirror::MirrorTool)>,
    /// Erase and Fill's values this session (M07, §4.7).
    erase_fill: crate::erase::EraseFillTool,
    /// Erase and Fill's values are open in Operation Inputs.
    erase_fill_open: bool,
    /// The faces to erase, snapshotted when the tool opened.
    erase_fill_faces: Vec<u32>,
    /// An Erase and Fill preview is applied: the history's count when it was,
    /// and whether it was Faired.
    erase_fill_preview: Option<(u64, bool)>,
    /// Merge Flat's values this session (M07, §4.7).
    merge_flat: crate::merge_flat::MergeFlatTool,
    /// Merge Flat's values are open in Operation Inputs.
    merge_flat_open: bool,
    /// The faces to merge, snapshotted when the tool opens; None = whole object.
    merge_flat_faces: Option<Vec<u32>>,
    /// A Merge Flat preview is applied: the history's count when it was, and
    /// the values it was made with.
    merge_flat_preview: Option<(u64, crate::merge_flat::MergeFlatTool)>,
    /// Bridge is open in Operation Inputs.
    bridge_open: bool,
    /// The edges to bridge, snapshotted when the tool opened.
    bridge_edges: Vec<[u32; 2]>,
    /// A Bridge preview is applied: the history's count when it was.
    bridge_preview: Option<u64>,
    /// Denoise's run (M12).
    denoise_tool: Slow,
    /// Its Minimum, mm, once typed this session.
    thickness_minimum: Option<f64>,
    /// A measurement running (its result and the lift it was measured
    /// with): the mesh revision it is for, and when begun.
    thickness_running: Option<(
        std::sync::mpsc::Receiver<ThicknessResult>,
        u64,
        f64,
        std::time::Instant,
    )>,
    /// The last measurement's summary, while its map is shown.
    thickness_summary: Option<String>,
    /// The Curvature map is open (M08).
    curvature_open: bool,
    /// Which curvature it draws.
    curvature_mode: CurvMode,
    /// The curvature last drawn (mesh revision, mode), to redraw on a change.
    curvature_shown: Option<(u64, CurvMode)>,
    /// The Curvature map's summary, while shown.
    curvature_summary: Option<String>,
    /// The triangle-quality map is open (M08).
    quality_open: bool,
    /// The quality last drawn (mesh revision), to redraw on a change.
    quality_shown: Option<u64>,
    /// The triangle-quality map's summary, while shown.
    quality_summary: Option<String>,
    /// Compare is open (M08): deviation from a reference object.
    compare_open: bool,
    /// The reference object chosen to compare against.
    compare_ref: Option<u32>,
    /// The comparison last drawn (mesh revision, reference), to redraw.
    compare_shown: Option<(u64, u32)>,
    /// Compare's summary, while shown.
    compare_summary: Option<String>,
    features: crate::features::Features,
    /// Subdivide is open (M12).
    subdivide_open: bool,
    /// Subdivide's scheme.
    subdivide_scheme: forge_remesh::subdivide::Scheme,
    /// Subdivide's passes (1–3).
    subdivide_iterations: u32,
    /// A Subdivide Preview is shown, waiting on Apply or Cancel.
    subdivide_previewing: bool,
    /// A Subdivide running on a worker.
    subdivide_running: Option<(
        std::sync::mpsc::Receiver<forge_remesh::subdivide::Subdivided>,
        std::time::Instant,
    )>,
    /// Triangles to Quads is open (M12).
    tris_quads_open: bool,
    /// Its fold tolerance, degrees.
    tris_quads_angle: f64,
    /// A Triangles to Quads Preview is shown, waiting on Apply or Cancel.
    tris_quads_previewing: bool,
    /// A Triangles to Quads running on a worker.
    tris_quads_running: Option<(
        std::sync::mpsc::Receiver<forge_remesh::tri_quads::ToQuads>,
        std::time::Instant,
    )>,
    /// Quad Remesh is open (M15).
    quad_remesh_open: bool,
    /// Final topology for Preview and Apply.
    quad_output: forge_remesh::quad::QuadOutput,
    /// Quad Remesh targets a face count (else an edge length).
    quad_remesh_by_count: bool,
    /// Its target output count.
    quad_remesh_count: u64,
    /// Its Target Edge Length (mm).
    quad_remesh_length: f64,
    /// Its Feature Angle (degrees).
    quad_remesh_angle: f64,
    /// Its Variant seed.
    quad_remesh_variant: u64,
    /// Adaptive Size (M15 feature 2): the quads follow the curvature.
    quad_remesh_adaptive: bool,
    /// Read session paint when sizing the field.
    quad_use_density: bool,
    quad_use_guides: bool,
    quad_use_poles: bool,
    quad_guide_strength: f64,
    /// Adaptive Size Strength, 0–1.
    quad_remesh_strength: f64,
    /// Symmetry (M15 feature 3): mirror the result exactly across each enabled
    /// axis plane through the origin — [x, y, z].
    quad_remesh_symmetry: [bool; 3],
    /// Keep Groups (M15): hold vertex-group boundaries as feature creases.
    quad_remesh_keep_groups: bool,
    /// Smooth Groups (degrees): crease a group boundary only where its dihedral
    /// is at least this; 0 creases every boundary.
    quad_remesh_smooth_groups: f64,
    /// Freeze Border (M15): on a selection, hold the border square.
    quad_remesh_freeze_border: bool,
    /// A Quad Remesh Preview is shown, waiting on Apply or Cancel.
    quad_remesh_previewing: bool,
    /// A Quad Remesh running on a worker.
    quad_remesh_running: Option<(
        std::sync::mpsc::Receiver<Result<forge_remesh::quad::QuadRemeshed, &'static str>>,
        std::time::Instant,
    )>,
    /// An image being written on a worker: what to say when done.
    image_writing: Option<std::sync::mpsc::Receiver<Result<String, String>>>,
    /// The 3D cursor's fields are open in Operation Inputs.
    cursor_open: bool,
    voxel: voxel::Tool,
    slide: Option<slide_loop::Tool>,
    /// Hollow's state.
    hollow: HollowTool,
    /// Thicken Walls' state.
    thicken: ThickenTool,
    /// Thicken Shell's state.
    shell: ShellTool,
    /// Surface Check's state.
    surface: SurfaceTool,
    /// Remesh's state.
    remesh: RemeshTool,
    /// This frame's phases and their times, ms, for the slow-frame log
    /// (diagnostic, 0.0.47).
    pub frame_times: Vec<(&'static str, f64)>,
    /// The frame's time, seconds, for messages set outside `ui`.
    now: f64,
    /// The shown mesh's figures, and the mesh revision they are of.
    stats: Option<(u64, forge_analyse::statistics::Statistics)>,
    /// Figures being worked out on a worker, for a revision.
    stats_running: Option<(
        u64,
        std::sync::mpsc::Receiver<forge_analyse::statistics::Statistics>,
    )>,
    /// Run Fixes With Minimum Degradation running on a worker, and when it
    /// began.
    chain: Option<ChainJob>,
}

/// Resolve Self-Intersections on a worker: its result to come, the mesh's
/// size when it began (a result for a changed mesh is dropped), and what to
/// mark fixed when it lands.
struct Resolving {
    record: Recorded,
    result: std::sync::mpsc::Receiver<Result<forge_repair::resolve::Resolved, &'static str>>,
    size: (usize, usize),
    marks: ResolveMarks,
    started: std::time::Instant,
}

/// What a finished Resolve marks fixed.
enum ResolveMarks {
    /// The selected dots.
    Selected,
    /// One fault, from its details card.
    One(Kind, (forge_geom::DVec3, forge_geom::DVec3)),
}

/// What is dragged while customising: a tool, by name.
#[derive(Debug, Clone)]
struct DragTool(String);

/// A change to a panel layout, collected while drawing and applied after.
enum PanelChange {
    /// Move a tool into a group, before a button (or at the end).
    Move(String, usize, Option<usize>),
    /// Hide a tool.
    Hide(String),
    /// Move a group up (`-1`) or down (`+1`).
    Shift(usize, isize),
    /// Float a group at a position, or dock it back in the panel.
    Float(usize, Option<[f32; 2]>),
}

impl Shell {
    /// Creates the shell, loading the settings, the recent-files list and the
    /// panel layouts, and drawing the canvas with the painter's GPU context.
    pub fn new(paths: AppPaths, render_state: Option<egui_wgpu::RenderState>) -> Self {
        let settings = Settings::load(&paths.config);
        let recent = Recent::load(&paths.state);
        log::info!("settings loaded; {} recent files", recent.files.len());
        let layouts = (0..commands::layout_count())
            .map(|i| {
                let defaults = commands::defaults(i);
                match settings.panel_layouts.get(commands::layout_name(i)) {
                    Some(saved) => {
                        let mut layout = saved.clone();
                        layout.reconcile(&defaults);
                        layout
                    }
                    None => PanelLayout::from_defaults(&defaults),
                }
            })
            .collect();
        // Autosave (SD-MF-006): this session's lock, and copies crashed
        // sessions left.
        let autosave = crate::autosave::Autosave::start(&paths.state);
        let recover = autosave.crashed();
        Self {
            autosave,
            recover,
            autosaved: None,
            autosaving: None,
            recovery_original: None,
            autosave_due: None,
            paths,
            settings,
            recent,
            canvas: Canvas::new(render_state),
            quit_requested: false,
            close_requested: false,
            show_about: false,
            about_icon: None,
            show_preferences: false,
            capturing_chord: None,
            layouts,
            customising: false,
            strip: egui::Rect::NOTHING,
            tab_layout: Vec::new(),
            shown_tab: 0,
            tab_hover: None,
            tab_opened_at: 0.0,
            files: Files::new(),
            message: None,
            faults: Faults::default(),
            fuse: Fuse::default(),
            history: History::default(),
            routines: Recorder::default(),
            batch: Default::default(),
            resolving: None,
            vgroups: Default::default(),
            vgroup_hint: None,
            origin_open: false,
            image_open: false,
            thickness_open: false,
            measure_open: false,
            draw_quads_open: false,
            section_open: false,
            section_axis: 0,
            section_shown: None,
            smooth_tool: Slow::default(),
            unsharp_tool: Slow::default(),
            deform_tool: Slow::default(),
            deform_handle: None,
            deform_anchor: None,
            merge_tool: Slow::default(),
            merge_donor: None,
            merge_boundary: None,
            transform_open: false,
            project_tool: Slow::default(),
            preview_gen: 0,
            decimate_open: false,
            align_open: false,
            select_by_condition_open: false,
            objects_picked: Vec::new(),
            object_renaming: None,
            align_preview: None,
            decimate_previewing: false,
            decimate_running: None,
            reference: None,
            transform: Default::default(),
            transform_preview: None,
            plane_cut: crate::planecut::PlaneCutTool::default(),
            plane_cut_open: false,
            plane_cut_faces: None,
            plane_cut_preview: None,
            mirror: crate::mirror::MirrorTool::default(),
            mirror_open: false,
            mirror_faces: None,
            mirror_preview: None,
            erase_fill: crate::erase::EraseFillTool::default(),
            erase_fill_open: false,
            erase_fill_faces: Vec::new(),
            erase_fill_preview: None,
            merge_flat: crate::merge_flat::MergeFlatTool::default(),
            merge_flat_open: false,
            merge_flat_faces: None,
            merge_flat_preview: None,
            bridge_open: false,
            bridge_edges: Vec::new(),
            bridge_preview: None,
            denoise_tool: Slow::default(),
            thickness_minimum: None,
            thickness_running: None,
            thickness_summary: None,
            curvature_open: false,
            curvature_mode: CurvMode::Mean,
            curvature_shown: None,
            curvature_summary: None,
            quality_open: false,
            quality_shown: None,
            quality_summary: None,
            compare_open: false,
            compare_ref: None,
            compare_shown: None,
            compare_summary: None,
            features: Default::default(),
            subdivide_open: false,
            subdivide_scheme: forge_remesh::subdivide::Scheme::Loop,
            subdivide_iterations: 1,
            subdivide_previewing: false,
            subdivide_running: None,
            tris_quads_open: false,
            tris_quads_angle: 40.0,
            tris_quads_previewing: false,
            tris_quads_running: None,
            quad_remesh_open: false,
            quad_output: Default::default(),
            quad_remesh_by_count: true,
            quad_remesh_count: 5000,
            quad_remesh_length: 1.0,
            quad_remesh_angle: 30.0,
            quad_remesh_variant: 0,
            quad_remesh_adaptive: false,
            quad_use_density: false,
            quad_use_guides: false,
            quad_use_poles: false,
            quad_guide_strength: 100.,
            quad_remesh_strength: 1.0,
            quad_remesh_symmetry: [false; 3],
            quad_remesh_keep_groups: false,
            quad_remesh_smooth_groups: 30.0,
            quad_remesh_freeze_border: true,
            quad_remesh_previewing: false,
            quad_remesh_running: None,
            image_writing: None,
            cursor_open: false,
            voxel: voxel::Tool::default(),
            slide: None,
            hollow: HollowTool::default(),
            surface: SurfaceTool::default(),
            remesh: RemeshTool::default(),
            frame_times: Vec::new(),
            thicken: ThickenTool::default(),
            shell: ShellTool::default(),
            now: 0.0,
            stats: None,
            stats_running: None,
            chain: None,
        }
    }

    /// Sets the window the file dialogs open over.
    pub fn set_dialog_parent(&mut self, parent: String) {
        self.batch.parent = parent.clone();
        self.files.set_dialog_parent(parent);
    }

    /// The window title.
    pub fn window_title(&self) -> String {
        APP_NAME.to_owned()
    }

    /// Closing the window: quits on the next frame, asking first if
    /// anything is unsaved.
    pub fn request_close(&mut self) {
        self.close_requested = true;
    }

    /// Returns whether Quit was chosen since the last call, and clears the
    /// request. Quitting saves the settings and the recent-files list.
    pub fn take_quit_request(&mut self) -> bool {
        let quit = std::mem::take(&mut self.quit_requested);
        if quit {
            self.settings.save(&self.paths.config);
            self.recent.save(&self.paths.state);
            self.autosave.finish();
        }
        quit
    }

    /// Lays out one frame.
    pub fn ui(&mut self, ui: &mut Ui) {
        let now = ui.input(|i| i.time);
        self.now = now;
        if std::mem::take(&mut self.close_requested) {
            self.files.quit(ui.ctx(), self.canvas.mesh());
        }
        self.frame_times.clear();
        let phase = std::time::Instant::now();
        // A .blend saved writes the object origin back (SD-MF-012 part two).
        self.files.origin = self.canvas.origin();
        self.files.revision = self.model_state();
        for event in self
            .files
            .poll(ui.ctx(), self.canvas.mesh(), self.model_state())
        {
            match event {
                Event::Show(mesh) => self.show_mesh(*mesh),
                Event::ImageWindow => self.image_open = true,
                Event::ExportImage(path, jpg) => self.export_image(path, jpg, ui.ctx()),
                Event::Clear => {
                    self.cancel_slide();
                    self.reset_voxel();
                    self.invalidate_previews();
                    self.hollow.running = None;
                    self.hollow.previewing = false;
                    self.thicken.running = None;
                    self.thicken.previewing = false;
                    self.shell.running = None;
                    self.shell.previewing = false;
                    self.canvas.clear();
                    self.faults.clear();
                    self.surface.running = None;
                    self.remesh.running = None;
                    self.remesh.previewing = false;
                    self.remesh.asking = None;
                    self.remesh.figures.clear();
                    self.canvas.set_overlay(Vec::new());
                    self.history.clear();
                    self.routines = Recorder::default();
                    self.chain = None;
                    self.resolving = None;
                    self.close_fuse();
                    self.fuse.limits = Default::default();
                }
                Event::Quit if self.batch.running() => {
                    self.say(
                        "Wait for Run Batch to finish before quitting".into(),
                        ui.ctx(),
                    );
                }
                Event::Quit => self.quit_requested = true,
                Event::Message(text) => {
                    log::info!("{text}");
                    self.message = Some((text, now));
                }
                Event::Recent(path) => {
                    self.recent.touch(&path);
                    self.recent.save(&self.paths.state);
                }
            }
        }
        if self
            .files
            .windows(ui.ctx(), &mut self.settings.file_units, self.canvas.mesh())
        {
            self.settings.save(&self.paths.config);
        }
        if let Some((_, since)) = self.message {
            let left = MESSAGE_SECS - (now - since);
            if left <= 0.0 {
                self.message = None;
            } else {
                ui.ctx()
                    .request_repaint_after(std::time::Duration::from_secs_f64(left));
            }
        }
        Panel::top("top_bar")
            .resizable(false)
            .show(ui, |ui| self.top_bar(ui));
        if self.slide.is_some()
            && !ui.ctx().egui_wants_keyboard_input()
            && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
        {
            self.cancel_slide();
        }
        // Enter confirms a slide tool's previewed edit, the Apply button's
        // action (§item 23), matching the strokes (0.0.207) and Patch Fill
        // (0.0.210). A focused value field keeps Enter, so the slider still
        // edits; Enter applies only when a preview is ready.
        if self.slide_ready()
            && !ui.ctx().egui_wants_keyboard_input()
            && ui.input(|i| {
                i.focused
                    && i.events.iter().any(|event| {
                        matches!(event, egui::Event::Key {
                            key: egui::Key::Enter, pressed: true, repeat: false, modifiers, ..
                        } if modifiers.is_none())
                    })
            })
        {
            ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Enter));
            self.apply_slide();
        }
        if self.voxel.open
            && !ui.ctx().egui_wants_keyboard_input()
            && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
        {
            self.cancel_voxel();
        }
        // Capture before the numeric editor consumes Enter, but read
        // the committed target after the operation panel has run.
        let draft_keys = self.quad_remesh_open
            && !self.canvas.guides.editing()
            && self.canvas.nav_tool() == NavTool::None;
        let draft_enter = draft_keys
            && ui.input(|i| {
                i.focused
                    && i.events.iter().any(|event| {
                        matches!(event, egui::Event::Key {
                    key: egui::Key::Enter, pressed: true, repeat: false, modifiers, ..
                } if modifiers.is_none())
                    })
            });
        let draft_escape = draft_keys
            && self.canvas.draft.active()
            && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape));
        if self.capturing_chord.is_some() {
            // While a chord is being captured live, it takes every key press:
            // the global shortcuts below stay suppressed so the pressed chord
            // is recorded, not dispatched, and Esc cancels capture.
            self.capture_chord(ui.ctx());
        } else {
            // Esc closes a fault's card first, then goes back to every fault,
            // unless something else took it.
            if self.canvas.nav_tool() == NavTool::None
                && ui.input(|i| i.key_pressed(egui::Key::Escape))
                && self.faults.close_card()
            {
                ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape));
            }
            if self.faults.chosen().is_some()
                && self.canvas.nav_tool() == NavTool::None
                && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
            {
                self.choose(None, ui.ctx());
            }
            self.undo_keys(ui.ctx());
            self.chord_keys(ui.ctx());
        }
        let ctx_image = ui.ctx().clone();
        self.image_window(&ctx_image);
        Panel::bottom("bottom_bar")
            .resizable(false)
            .show(ui, |ui| self.bottom_bar(ui));
        let bar = match self.settings.panel_side {
            PanelSide::Right => Panel::right("tab_bar"),
            PanelSide::Left => Panel::left("tab_bar"),
        };
        bar.resizable(false)
            .show_separator_line(false)
            .frame(egui::Frame::new().fill(egui::Color32::WHITE))
            .exact_size(TAB_BAR_WIDTH)
            .show(ui, |ui| self.tab_bar(ui));
        if self.faults.poll() {
            self.refresh_outlines();
        }
        let ctx = ui.ctx().clone();
        self.poll_resolve(&ctx);
        self.poll_hollow(&ctx);
        self.poll_voxel(&ctx);
        self.poll_thickness(&ctx);
        self.poll_smoothing(&ctx, false);
        self.poll_smoothing(&ctx, true);
        self.poll_unsharp(&ctx);
        self.poll_deform(&ctx);
        self.poll_merge(&ctx);
        self.poll_project(&ctx);
        self.poll_decimate(&ctx);
        self.poll_subdivide(&ctx);
        self.poll_tris_quads(&ctx);
        self.poll_quad_remesh(&ctx);
        self.poll_surface(&ctx);
        self.poll_remesh(&ctx);
        self.frame_times
            .push(("files and workers", phase.elapsed().as_secs_f64() * 1e3));
        let phase = std::time::Instant::now();
        self.poll_thicken(&ctx);
        self.poll_shell(&ctx);
        self.check_slide();
        if let Some(source) = self.canvas.patch_source() {
            if source != self.model_state() {
                self.canvas.close_patch();
                self.message = Some(("Reference changed · Patch cancelled".into(), self.now));
            } else if !ctx.egui_wants_keyboard_input()
                && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
            {
                self.canvas.close_patch();
            } else if !ctx.egui_wants_keyboard_input()
                && ctx.input(|i| {
                    i.focused
                        && i.events.iter().any(|event| {
                            matches!(event, egui::Event::Key {
                                key: egui::Key::Enter, pressed: true, repeat: false, modifiers, ..
                            } if modifiers.is_none())
                        })
                })
            {
                // Enter confirms the patch, the Apply button's action; §4.16 and
                // the §item 23 "Enter applies, Esc cancels" rule, matching the
                // stroke tools (0.0.207). A field with focus keeps Enter. The
                // source already equals model_state() in this branch.
                ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Enter));
                if let Some(edit) = self.canvas.patch_edit(source) {
                    self.apply_retopo(edit, "Patch Applied");
                }
            }
        }
        if let Some(source) = self.canvas.strip_source() {
            if source != self.model_state() {
                self.canvas.close_strip();
                self.message = Some(("Reference changed · Strokes cancelled".into(), self.now));
            } else if !ctx.egui_wants_keyboard_input()
                && ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape))
            {
                self.canvas.close_strip();
            } else if !ctx.egui_wants_keyboard_input()
                && self.canvas.strip_applicable(source)
                && ctx.input(|i| {
                    i.focused
                        && i.events.iter().any(|event| {
                            matches!(event, egui::Event::Key {
                                key: egui::Key::Enter, pressed: true, repeat: false, modifiers, ..
                            } if modifiers.is_none())
                        })
                })
            {
                // Enter confirms the stroke tools (Grid Strokes, Contours and
                // Strip from Stroke), the Apply button's action; §4.16. A field
                // with focus keeps Enter (egui_wants_keyboard_input), so strokes
                // stay editable until Enter. Consume it so the canvas and the
                // panel do not see it again this frame.
                ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Enter));
                self.apply_strip();
            }
        }
        // Enter confirms the drawn quads, the Apply button's action (§item 23),
        // matching the other interactive tools. Only when at least one quad is
        // finished and none is half-drawn; a focused field keeps Enter.
        if self.draw_quads_open {
            let (quads, pending) = self.canvas.draw_quads_tally();
            if quads > 0
                && pending == 0
                && !ctx.egui_wants_keyboard_input()
                && ctx.input(|i| {
                    i.focused
                        && i.events.iter().any(|event| {
                            matches!(event, egui::Event::Key {
                                key: egui::Key::Enter, pressed: true, repeat: false, modifiers, ..
                            } if modifiers.is_none())
                        })
                })
            {
                ctx.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Enter));
                self.apply_draw_quads();
            }
        }
        self.features.update(
            &mut self.canvas,
            self.history.feature_revision(),
            self.settings.features,
            &ctx,
        );
        self.canvas
            .prepare_brush(&self.history, self.settings.brush, &ctx);
        self.canvas
            .prepare_directions(&self.history, self.settings.features, &ctx);
        if let Some(edit) = self.canvas.guides.take_pin_edit() {
            self.apply_session_edit(edit);
            ctx.request_repaint();
        }
        let draft_key = (self.quad_remesh_open
            && !self.quad_remesh_previewing
            && self.quad_remesh_running.is_none())
        .then(|| {
            let mut options = self.quad_options();
            // This is the guide field on the source, before M15 mirroring.
            options.symmetry = [false; 3];
            crate::guides::DraftKey {
                shape: self.canvas.revision(),
                changes: self.history.changes(),
                options,
                features: self.settings.features,
            }
        });
        let enter = draft_enter && draft_key.is_some() && !ctx.egui_wants_keyboard_input();
        if enter {
            ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Enter));
        }
        self.canvas
            .prepare_draft(draft_key, enter, draft_escape, &ctx);
        let show_dots = self.settings.show_fault_dots;
        if let Some(tool) = self.canvas.select_tool() {
            let v = self.settings.select;
            let mode = match tool {
                SelectTool::Box => v.box_mode,
                SelectTool::Lasso => v.lasso_mode,
                SelectTool::Circle => v.circle_mode,
                SelectTool::Outline => v.outline_mode,
                SelectTool::Tweak | SelectTool::Loop | SelectTool::Ring => SelectMode::Set,
            };
            self.canvas
                .set_select_values(mode.mode(), v.circle_diameter);
        }
        let (canvas, faults) = (&mut self.canvas, &mut self.faults);
        let shown = CentralPanel::no_frame().show(ui, |ui| {
            canvas.ui(ui);
            if show_dots {
                faults.dots(ui, canvas, &|k| Step::for_kind(k).is_some())
            } else {
                None
            }
        });
        self.frame_times
            .push(("canvas and dots", phase.elapsed().as_secs_f64() * 1e3));
        self.frame_times
            .push(("  canvas input", self.canvas.times.0));
        self.frame_times
            .push(("  canvas draw", self.canvas.times.1));
        let phase = std::time::Instant::now();
        if let Some(edit) = self.canvas.guides.pending.take() {
            self.apply_session_edit(edit);
        }
        if let Some(edit) = self.canvas.brush.pending.take() {
            self.apply_session_edit(edit);
        }
        if let Some(toggled) = self.canvas.take_selection() {
            self.select_edit(toggled);
        }
        // A Tweak drag on the selection moved it (SD-MF-018): one undo step.
        // So is a snap pie move of the selection (SD-MF-012 part two).
        if let Some(edit) = self.canvas.take_move() {
            self.apply_move(edit);
        }
        // Drain holes placed or taken away on the canvas (SD-MF-005).
        if let Some(hole) = self.canvas.take_hole_placed() {
            self.hollow.holes.push(hole);
        }
        if let Some(i) = self.canvas.take_hole_removed()
            && i < self.hollow.holes.len()
        {
            self.hollow.holes.remove(i);
        }
        self.hollow.placing &= self.hollow.open && self.canvas.mesh().is_some();
        self.canvas.set_holes(
            self.hollow.placing,
            if self.hollow.open {
                [self.hollow.holes.clone(), self.hollow.proposed.clone()]
            } else {
                Default::default()
            },
            self.settings.drain_diameter / 2.0,
        );
        self.frame_times
            .push(("selection edit", phase.elapsed().as_secs_f64() * 1e3));
        if let Some(text) = self.canvas.take_message() {
            self.say(text, &ctx);
        }
        match shown.inner {
            Some(DotAction::Zoom(lo, hi)) => self.canvas.frame(lo, hi),
            Some(DotAction::Fix(kind, bounds)) => self.fix_one(kind, bounds, ui.ctx()),
            Some(DotAction::Manual(bounds)) => self.manual_repair(bounds),
            Some(DotAction::Tool(name)) => {
                if let Some(command) = commands::command(name) {
                    self.run(command);
                }
            }
            None => {}
        }
        let view = shown.response.rect;
        self.poll_stats();
        self.poll_chain(ui.ctx());
        if self.settings.show_statistics
            && self.canvas.mesh().is_some()
            && let Some(action) = self.statistics_overlay(ui, view)
        {
            match action {
                Overlay::Choose(kind) => self.choose(kind, ui.ctx()),
                Overlay::Chain => {
                    let ctx = ui.ctx().clone();
                    self.start_chain(&ctx);
                }
            }
        }
        self.canvas.set_show_axes(self.settings.show_axes);
        self.canvas.set_display(
            self.settings.display,
            self.settings.shading,
            self.settings.xray,
        );
        let shown = self
            .settings
            .show_weights
            .then_some(self.vgroups.active)
            .flatten();
        self.canvas
            .set_weight_group(shown, self.settings.zero_weights.into());
        self.vgroup_hint_line(ui.ctx());
        let phase = std::time::Instant::now();
        let inputs = self.operation_inputs_box(ui, view);
        self.frame_times
            .push(("operation inputs", phase.elapsed().as_secs_f64() * 1e3));
        let inputs_top = inputs.top();
        self.fuse_box(ui.ctx(), inputs);
        if self.settings.show_objects {
            self.objects_box(ui, view);
        }
        self.side_panel(ui, view, inputs_top);
        self.tabs_overlay(ui.ctx());
        self.floating_toolbars(ui);
        self.autosave_tick(ui.ctx());
        self.recovery_window(ui.ctx());
        self.about_window(ui);
        self.preferences_window(ui);
        self.batch.window(ui.ctx());
        if self.routines.run.is_open() {
            let target = match self.routine_blocked() {
                Some(reason) => Err(reason),
                None => self.canvas.mesh().ok_or("Open a mesh first"),
            };
            if let Some(routine) = self.routines.run.window(ui.ctx(), target) {
                self.start_routine(routine, ui.ctx());
            }
        }
        if let Some(msg) = self.routines.window(
            ui.ctx(),
            &self.history,
            &self.paths.data,
            self.chain.is_some() || self.resolving.is_some(),
        ) {
            self.say(msg, ui.ctx());
        }
    }

    // ----- top bar -----------------------------------------------------------

    /// The menus, the display icons and the save status.
    fn top_bar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let (files, canvas, recent) = (&mut self.files, &self.canvas, &self.recent.files);
            ui.menu_button("File", |ui| files.menu(ui, canvas.mesh(), recent));
            ui.menu_button("Edit", |ui| {
                if ui.button("Preferences…").clicked() {
                    self.show_preferences = true;
                }
            });
            ui.menu_button("View", |ui| self.view_menu(ui));
            ui.menu_button("Routines", |ui| {
                self.routines.menu(ui, &self.paths.data);
                if ui.button("Run Batch…").clicked() {
                    self.batch.open(&self.paths.data);
                    ui.close();
                }
            });
            ui.menu_button("Retopo", |ui| {
                self.draw_quads_menu(ui);
                for (label, cmd) in [
                    ("Grid Strokes", Command::GridStrokes),
                    ("Contours", Command::Contours),
                    ("Strip from Stroke", Command::StripFromStroke),
                ] {
                    let mut on = self.canvas.stroke_tool() == Some(cmd);
                    if ui.checkbox(&mut on, label).changed() {
                        self.run(cmd);
                        ui.close();
                    }
                }
                let mut insert = self
                    .slide
                    .as_ref()
                    .is_some_and(|tool| tool.command() == Command::InsertLoop);
                if ui
                    .checkbox(&mut insert, "Insert Loop")
                    .on_hover_text("Select a transverse edge on a quad strip")
                    .changed()
                {
                    self.run(Command::InsertLoop);
                    ui.close();
                }
                let mut relax = self
                    .slide
                    .as_ref()
                    .is_some_and(|tool| tool.command() == Command::RelaxOnSurface);
                if ui
                    .checkbox(&mut relax, "Relax on Surface")
                    .on_hover_text("Even out selected points or the active surface")
                    .changed()
                {
                    self.run(Command::RelaxOnSurface);
                    ui.close();
                }
                let mut patch = self.canvas.patch_source().is_some();
                if ui
                    .checkbox(&mut patch, "Patch Fill")
                    .on_hover_text("Select an edge of the hole first")
                    .changed()
                {
                    self.run(Command::PatchFill);
                    ui.close();
                }
            });
            ui.menu_button("Help", |ui| {
                if ui.button(format!("About {APP_NAME}")).clicked() {
                    self.show_about = true;
                }
            });
            // From the right: Save Version, the save dot, Statistics; the
            // display switch centred on the bar in the space between
            // (Overwatch, Tuesday 10 November 2026).
            let bar = ui.max_rect();
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                self.save_status(ui);
                ui.separator();
                let on = self.settings.show_statistics;
                if icon_toggle(ui, "Statistics", on, "Statistics: Show Or Hide The Overlay")
                    .clicked()
                {
                    self.settings.show_statistics = !on;
                    self.settings.save(&self.paths.config);
                }
                // The display switch, its width as last frame, centred on
                // the whole bar.
                let id = egui::Id::new("display_switch_width");
                let width: f32 = ui.ctx().data(|d| d.get_temp(id)).unwrap_or(0.0);
                let left = (bar.center().x - width * 0.5).max(bar.left());
                let rect = egui::Rect::from_min_max(
                    egui::pos2(left, bar.top()),
                    egui::pos2(left + width.max(1.0), bar.bottom()),
                );
                let mut child = ui.new_child(
                    egui::UiBuilder::new()
                        .max_rect(rect)
                        .layout(Layout::left_to_right(Align::Center)),
                );
                let start = child.cursor().left();
                if self.display_switch(&mut child) {
                    self.settings.save(&self.paths.config);
                }
                child.separator();
                if self.pivot_dropdown(&mut child) {
                    self.settings.save(&self.paths.config);
                }
                let used = child.min_rect().right() - start;
                if (used - width).abs() > 0.5 {
                    ui.ctx().data_mut(|d| d.insert_temp(id, used));
                    ui.ctx().request_repaint();
                }
            });
        });
    }

    /// Starts the shown mesh's figures on a worker when its shape has
    /// changed, and takes them when done.
    fn poll_stats(&mut self) {
        let revision = self.canvas.revision();
        if let Some((r, rx)) = &self.stats_running
            && let Ok(s) = rx.try_recv()
        {
            self.stats = Some((*r, s));
            self.stats_running = None;
        }
        let fresh = self.stats.as_ref().is_some_and(|(r, _)| *r == revision);
        let running = self
            .stats_running
            .as_ref()
            .is_some_and(|(r, _)| *r == revision);
        if !fresh
            && !running
            && let Some(mesh) = self.canvas.mesh()
        {
            let mesh = mesh.clone();
            let (send, receive) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                let _ = send.send(forge_analyse::statistics::statistics(&mesh));
            });
            self.stats_running = Some((revision, receive));
        }
    }

    /// The statistics overlay: see the module notes. Returns what a click
    /// asked for.
    fn statistics_overlay(&mut self, ui: &Ui, view: egui::Rect) -> Option<Overlay> {
        let right_side = self.settings.panel_side == PanelSide::Left;
        let (x, pivot, layout) = if right_side {
            (
                view.right() - 10.0,
                egui::Align2::RIGHT_TOP,
                Layout::top_down(Align::Max),
            )
        } else {
            (
                view.left() + 10.0,
                egui::Align2::LEFT_TOP,
                Layout::top_down(Align::Min),
            )
        };
        let grey = egui::Color32::from_gray(60);
        let text = |t: String| egui::RichText::new(t).size(12.0).color(grey);
        let name = self
            .canvas
            .mesh()
            .map_or_else(String::new, |m| m.name.clone());
        let stats = self
            .stats
            .as_ref()
            .filter(|(r, _)| *r == self.canvas.revision())
            .map(|(_, s)| *s);
        // The part's material profile (SD-MF-021), if the file gave one.
        let profile = self
            .files
            .current
            .as_ref()
            .and_then(|c| c.suite.as_ref())
            .map(|s| match s.part() {
                Some(p) => {
                    let wall =
                        |v: Option<f64>| v.map_or_else(|| "–".to_owned(), |v| format!("{v}"));
                    format!(
                        "Profile {} · Walls {} to {} mm",
                        p.name,
                        wall(p.min_wall_mm),
                        wall(p.max_wall_mm)
                    )
                }
                None if s.mixed => "Profile: None (Parts Differed)".to_owned(),
                None => "Profile: None".to_owned(),
            });
        let mesh_size = stats.map_or(0.0, |s| {
            (s.size[0] * s.size[0] + s.size[1] * s.size[1] + s.size[2] * s.size[2]).sqrt()
        });
        let (max_hole, small) = (
            self.settings.max_hole_size,
            self.settings.inspect.small_percent,
        );
        let estimate = self
            .faults
            .report()
            .filter(|_| self.faults.inspected && !self.faults.busy())
            .map(|r| (crate::fixplan::estimate(r, max_hole), r.faults.len()));
        let chain_running = self.chain.is_some();
        let routine_running = self.chain.as_ref().is_some_and(|job| job.routine.is_some());
        let mut action = None;
        let faults = &mut self.faults;
        egui::Area::new(egui::Id::new("statistics_overlay"))
            .fixed_pos(egui::pos2(x, view.top() + 8.0))
            .pivot(pivot)
            .order(egui::Order::Middle)
            .show(ui.ctx(), |ui| {
                ui.spacing_mut().item_spacing.y = 2.0;
                // One line each, never wrapped.
                ui.style_mut().wrap_mode = Some(egui::TextWrapMode::Extend);
                ui.with_layout(layout, |ui| {
                    ui.add(egui::Label::new(text(name)).selectable(false));
                    match stats {
                        Some(s) => {
                            let thousands = |n: usize| {
                                let t = n.to_string();
                                let mut out = String::new();
                                for (i, c) in t.chars().enumerate() {
                                    if i > 0 && (t.len() - i).is_multiple_of(3) {
                                        out.push(',');
                                    }
                                    out.push(c);
                                }
                                out
                            };
                            ui.label(text(format!(
                                "Faces {} · Points {} · Shells {}",
                                thousands(s.faces),
                                thousands(s.points),
                                s.shells
                            )));
                            let mut size = format!(
                                "X {:.1} · Y {:.1} · Z {:.1} mm",
                                s.size[0], s.size[1], s.size[2]
                            );
                            if let Some(v) = s.volume {
                                size += &format!(" · Volume {} mm³", thousands(v.abs().round() as usize));
                            }
                            ui.label(text(size));
                            if let Some(p) = &profile {
                                ui.label(text(p.clone()));
                            }
                        }
                        None => {
                            ui.label(text("Counting…".into()));
                        }
                    }
                    ui.add_space(6.0);
                    let report = faults.report().cloned();
                    let faces = stats.map_or(0, |s| s.faces);
                    let diagnosis = |k| {
                        report.as_ref().and_then(|r| {
                            crate::fixplan::diagnosis(k, r, faces, mesh_size, max_hole, small)
                        })
                    };
                    if let Some(KeyAction::Choose(kind)) = faults.kind_lines(ui, &diagnosis) {
                        action = Some(Overlay::Choose(kind));
                    }
                    if let Some((clears, of)) = estimate.filter(|(_, of)| *of > 0) {
                        ui.add_space(6.0);
                        if chain_running {
                            let message = if routine_running {
                                "Running Routine…"
                            } else {
                                "Running Fixes With Minimum Degradation…"
                            };
                            ui.label(text(message.into()));
                        } else {
                            let r = ui
                                .add(
                                    egui::Label::new(text(format!(
                                        "Run Fixes With Minimum Degradation · Clears About {clears} Of {of}"
                                    )))
                                    .sense(egui::Sense::click()),
                                )
                                .on_hover_cursor(egui::CursorIcon::PointingHand)
                                .on_hover_text(format!(
                                    "In Order, Each One Undo Step: {}\nStops Before Anything That Needs A Decision",
                                    crate::fixplan::CHAIN.map(Step::name).join(", ")
                                ));
                            if r.clicked() && clears > 0 {
                                action = Some(Overlay::Chain);
                            }
                        }
                    }
                });
            });
        action
    }

    fn routine_blocked(&self) -> Option<&'static str> {
        if self.chain.is_some() || self.resolving.is_some() {
            return Some("Wait for the running repair to finish");
        }
        if self.has_pending_preview()
            || self.slide.is_some()
            || self.canvas.patch_source().is_some()
            || self.canvas.strip_source().is_some()
            || self.canvas.draw_quads_tally() != (0, 0)
            || self.voxel.open
            || self.fuse.open()
        {
            return Some("Finish the active tool or preview first");
        }
        if self.decimate_running.is_some()
            || self.quad_remesh_running.is_some()
            || self.subdivide_running.is_some()
            || self.tris_quads_running.is_some()
            || self.remesh.running.is_some()
            || self.project_tool.running.is_some()
            || self.hollow.running.is_some()
            || self.thicken.running.is_some()
            || self.shell.running.is_some()
            || self.smooth_tool.running.is_some()
            || self.denoise_tool.running.is_some()
            || self.unsharp_tool.running.is_some()
            || self.deform_tool.running.is_some()
            || self.merge_tool.running.is_some()
        {
            return Some("Wait for the current operation to finish");
        }
        if let Some(m) = self.canvas.mesh() {
            let obj = m.active_object();
            if m.object_locked(obj) || !m.object_visible(obj) {
                return Some("Choose a visible unlocked object");
            }
            if !(0..m.face_count()).any(|f| m.is_live(f) && m.object_of(f) == obj) {
                return Some("Choose an object with faces");
            }
        }
        None
    }

    fn start_routine(&mut self, routine: Routine, ctx: &egui::Context) {
        if let Some(reason) = self.routine_blocked() {
            self.say(reason.into(), ctx);
            return;
        }
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let name = routine.name.clone();
        let object = mesh.active_object();
        let (send, result) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = send.send(routine.execute(mesh));
        });
        self.say(format!("Running Routine · {name}…"), ctx);
        self.chain = Some(ChainJob {
            result,
            source: self.model_state(),
            started: std::time::Instant::now(),
            object,
            routine: Some(name),
        });
        ctx.request_repaint();
    }

    /// Starts Run Fixes With Minimum Degradation on a worker.
    fn start_chain(&mut self, ctx: &egui::Context) {
        if self.chain.is_some() {
            return;
        }
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        self.close_fuse();
        let s = &self.settings;
        let values = crate::fixplan::ChainValues {
            weld: s.weld_distance,
            degenerate: s.degenerate_distance,
            zip: s.zip_distance,
            max_hole: s.max_hole_size,
            faired: s.fill_faired,
            improve: forge_repair::improve::Limits {
                fold: s.fold_distance,
                needle: s.needle_distance,
                ratio: s.inspect.needle_ratio,
            },
            inspect: self.inspect_values(),
        };
        let (send, receive) = std::sync::mpsc::channel();
        let settings = self.settings.clone();
        let object = mesh.active_object();
        std::thread::spawn(move || {
            let steps = crate::fixplan::run_chain(&mesh, &values)
                .into_iter()
                .map(|(step, edit)| (step, edit, Recorded::chain(step, &settings)))
                .collect();
            let _ = send.send(Ok(steps));
        });
        self.chain = Some(ChainJob {
            result: receive,
            started: std::time::Instant::now(),
            source: self.model_state(),
            object,
            routine: None,
        });
        ctx.request_repaint();
    }

    /// Takes a finished chain: each fix applied as its own undo step.
    fn poll_chain(&mut self, ctx: &egui::Context) {
        let Some(job) = self.chain.take() else { return };
        let result = match job.result.try_recv() {
            Ok(result) => result,
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                self.chain = Some(job);
                ctx.request_repaint_after(std::time::Duration::from_millis(150));
                return;
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                Err(anyhow::anyhow!("Repair worker stopped"))
            }
        };
        let steps = match result {
            Ok(steps) => steps,
            Err(e) => {
                self.say(format!("Repair failed · {e:#} · No changes applied"), ctx);
                return;
            }
        };
        if job.source != self.model_state()
            || self
                .canvas
                .mesh()
                .is_none_or(|m| m.active_object() != job.object)
            || (job.routine.is_some() && self.routine_blocked().is_some())
        {
            self.say(
                "Mesh or active tool changed · No repairs applied".into(),
                ctx,
            );
            return;
        }
        let secs = job.started.elapsed().as_secs_f64();
        let names: Vec<&str> = steps.iter().map(|(step, _, _)| step.name()).collect();
        log::info!("fix plan: {} in {secs:.1} s", names.join(", "));
        let mut changed = false;
        for (_, edit, record) in steps {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| {
                history.apply(m, edit);
                true
            }) {
                self.routines.record(history, record);
                changed = true;
            }
        }
        if changed {
            self.mesh_edited();
        }
        let text = if let Some(name) = job.routine {
            format!(
                "Routine · {name} · {} repairs applied · {secs:.1} s",
                names.len()
            )
        } else if names.is_empty() {
            "Run Fixes With Minimum Degradation: Nothing To Do".to_owned()
        } else {
            format!(
                "Fixed With Minimum Degradation: {} · {secs:.1} s · Each One Undo Step",
                names.join(", ")
            )
        };
        self.say(text, ctx);
    }

    fn view_menu(&mut self, ui: &mut Ui) {
        ui.label("Operations Bar Location");
        let before = self.settings.panel_side;
        ui.radio_value(&mut self.settings.panel_side, PanelSide::Right, "Right");
        ui.radio_value(&mut self.settings.panel_side, PanelSide::Left, "Left");
        if self.settings.panel_side != before {
            self.settings.save(&self.paths.config);
        }
        ui.separator();
        ui.checkbox(&mut self.customising, "Customise Toolbars")
            .on_hover_text("Drag buttons and groups; each tab keeps its own arrangement");
        if ui
            .button("Reset Toolbars")
            .on_hover_text("Restore the Select group and the open tab's default panel")
            .clicked()
        {
            self.reset_panel();
        }
        ui.separator();
        let before = (self.settings.show_axes, self.settings.show_objects);
        ui.checkbox(&mut self.settings.show_axes, "Show Axes");
        ui.checkbox(&mut self.settings.show_objects, "Show Objects box");
        // As Blender's edit-mode overlay (UI_STANDARD.md §1.3).
        if ui
            .checkbox(&mut self.settings.show_weights, "Vertex Group Weights")
            .on_hover_text("The Active Group's Weights: Blue 0, Green 0.5, Red 1")
            .changed()
        {
            self.settings.save(&self.paths.config);
        }
        ui.horizontal(|ui| {
            ui.label("Zero Weights");
            for (z, text, hover) in [
                (crate::settings::ZeroWeights::None, "None", ""),
                (
                    crate::settings::ZeroWeights::Active,
                    "Active",
                    "Show Vertices With No Weights in the Active Group",
                ),
                (
                    crate::settings::ZeroWeights::All,
                    "All",
                    "Show Vertices With No Weights in Any Group",
                ),
            ] {
                let r = ui.selectable_value(&mut self.settings.zero_weights, z, text);
                let r = if hover.is_empty() {
                    r
                } else {
                    r.on_hover_text(hover)
                };
                if r.changed() {
                    self.settings.save(&self.paths.config);
                }
            }
        });
        if ui
            .checkbox(&mut self.settings.show_statistics, "Show Statistics")
            .changed()
        {
            self.settings.save(&self.paths.config);
        }
        let dots = self.settings.show_fault_dots;
        ui.checkbox(&mut self.settings.show_fault_dots, "Show fault dots");
        if dots != self.settings.show_fault_dots {
            self.refresh_outlines();
        }
        if before != (self.settings.show_axes, self.settings.show_objects)
            || dots != self.settings.show_fault_dots
        {
            self.settings.save(&self.paths.config);
        }
    }

    /// The save status at the top bar's end, drawn right to left: Save
    /// Version, the file name, then the dot. Files open and save from F5.
    fn save_status(&mut self, ui: &mut Ui) {
        let mesh = self.canvas.mesh();
        if ui
            .add_enabled(
                self.files.can_save(mesh),
                Button::new(self.files.save_label("Save Version")),
            )
            .on_hover_text(self.files.save_tip())
            .on_disabled_hover_text("Open A File First")
            .clicked()
            && let Some(mesh) = mesh
        {
            self.files.save(ui.ctx(), mesh);
        }
        // The dot alone; its hover names the file (Overwatch, Tuesday 10
        // November 2026).
        let (colour, tip) = match &self.files.current {
            Some(c) => (
                if self.files.saved { SAVED } else { UNSAVED },
                format!(
                    "{}\n{}",
                    if self.files.saved {
                        "Saved"
                    } else {
                        "Unsaved Changes"
                    },
                    c.path.display()
                ),
            ),
            None => (NEVER_SAVED, "Untitled · Never Saved".to_owned()),
        };
        let size = ui.spacing().interact_size.y * 0.8;
        let (rect, response) = ui.allocate_exact_size(Vec2::splat(size), egui::Sense::hover());
        ui.painter()
            .circle_filled(rect.center(), size * 0.5, colour);
        response.on_hover_text(tip);
    }

    // ----- bottom bar --------------------------------------------------------

    fn bottom_bar(&mut self, ui: &mut Ui) {
        let hint = if self.customising {
            "Drag Buttons Within Or Between Groups, Or To Hidden · Done When Finished"
        } else if self.faults.chosen().is_some()
            && !self.fuse.open()
            && self.canvas.nav_tool() == NavTool::None
        {
            "Showing One Kind Only · Click It Again Or Esc Hides Its Dots"
        } else if self.fuse.open() && self.canvas.nav_tool() == NavTool::None {
            "Click Dots To Select · Select All Then Fix For The Whole Mesh · Next Moves On"
        } else if self.faults.open && self.canvas.nav_tool() == NavTool::None {
            "Click A Kind In Statistics To Show Its Dots · Click A Dot To Zoom · Values Rerun On Enter"
        } else {
            self.canvas.hint()
        };
        // The status line alone: the display switch is on the top bar.
        match &self.message {
            Some((text, _)) => ui.strong(text),
            None => ui.label(hint),
        };
    }

    /// The Pivot Point on the top bar (SD-MF-012): the current choice's icon
    /// with a drawn dropdown triangle, opening the five choices. Returns
    /// whether it changed.
    fn pivot_dropdown(&mut self, ui: &mut Ui) -> bool {
        let current = self.settings.pivot_point;
        let size = Vec2::new(
            ui.spacing().interact_size.y + 18.0,
            ui.spacing().interact_size.y + 4.0,
        );
        let (rect, response) = ui.allocate_exact_size(size, egui::Sense::click());
        let color = ui.visuals().widgets.inactive.fg_stroke.color;
        let w = ui.style().interact(&response);
        ui.painter().rect_filled(rect, 3.0, w.weak_bg_fill);
        let icon = egui::Rect::from_min_size(rect.min, Vec2::splat(rect.height()));
        icons::paint(ui.painter(), icon.shrink(2.0), current.label(), color);
        let t = egui::pos2(rect.right() - 8.0, rect.center().y);
        ui.painter().add(egui::Shape::convex_polygon(
            vec![
                egui::pos2(t.x - 4.0, t.y - 2.0),
                egui::pos2(t.x + 4.0, t.y - 2.0),
                egui::pos2(t.x, t.y + 3.0),
            ],
            color,
            egui::Stroke::NONE,
        ));
        let response = response.on_hover_text(format!(
            "Pivot Point: {} · . Opens Its Pie",
            current.label()
        ));
        let mut chosen = None;
        egui::Popup::menu(&response).show(|ui| {
            for p in crate::pivot::PivotPoint::ALL {
                ui.horizontal(|ui| {
                    let (r, _) = ui.allocate_exact_size(Vec2::splat(18.0), egui::Sense::hover());
                    icons::paint(ui.painter(), r, p.label(), color);
                    if ui.selectable_label(p == current, p.label()).clicked() {
                        chosen = Some(p);
                    }
                });
            }
        });
        if let Some(p) = chosen.or_else(|| self.canvas.take_pivot_choice()) {
            self.settings.pivot_point = p;
        }
        self.canvas.set_pivot(self.settings.pivot_point);
        self.settings.pivot_point != current
    }

    /// The display switch: mode, shading and X-Ray. Returns whether
    /// anything changed. Shading and X-Ray are greyed in Wireframe, which
    /// shows every edge anyway. Where the GPU (or a mesh too large for its
    /// buffers) allows only the plain display, everything but Solid and
    /// Flat is greyed.
    fn display_switch(&mut self, ui: &mut Ui) -> bool {
        const PLAIN: &str = "Not Available On This GPU";
        let full = self.canvas.full_display();
        let s = &mut self.settings;
        let before = (s.display, s.shading, s.xray);
        for (mode, icon, tip) in [
            (DisplayMode::Wireframe, "Display Wireframe", "Wireframe"),
            (DisplayMode::Solid, "Display Solid", "Solid"),
            (
                DisplayMode::SolidEdges,
                "Display Solid + Edges",
                "Solid + Edges",
            ),
        ] {
            let on = full || mode == DisplayMode::Solid;
            ui.add_enabled_ui(on, |ui| {
                if icon_toggle(ui, icon, s.display == mode, tip)
                    .on_disabled_hover_text(PLAIN)
                    .clicked()
                {
                    s.display = mode;
                }
            });
        }
        ui.separator();
        let shaded = s.display != DisplayMode::Wireframe;
        for (shading, icon, tip) in [
            (Shading::Flat, "Shade Flat", "Flat"),
            (Shading::Smooth, "Shade Smooth", "Smooth"),
            (Shading::Matcap, "Shade Matcap", "Matcap"),
        ] {
            let on = shaded && (full || shading == Shading::Flat);
            ui.add_enabled_ui(on, |ui| {
                let r = icon_toggle(ui, icon, s.shading == shading, tip);
                let r = if shaded {
                    r.on_disabled_hover_text(PLAIN)
                } else {
                    r
                };
                if r.clicked() {
                    s.shading = shading;
                }
            });
        }
        ui.separator();
        ui.add_enabled_ui(shaded && full, |ui| {
            let r = icon_toggle(
                ui,
                "X-Ray",
                s.xray,
                "X-Ray: See And Select Through The Mesh",
            );
            let r = if shaded {
                r.on_disabled_hover_text(PLAIN)
            } else {
                r
            };
            if r.clicked() {
                s.xray = !s.xray;
            }
        });
        before != (s.display, s.shading, s.xray)
    }

    // ----- Operations Bar ----------------------------------------------------

    /// The strip: the tabs' places from its top (the tabs are drawn by
    /// [`Self::tabs_overlay`]), and the camera icons at its foot, beside
    /// Operation Inputs, running up from the View Pie in the corner:
    /// Perspective / Parallel, Orbit, Pan, Zoom.
    fn tab_bar(&mut self, ui: &mut Ui) {
        let strip = ui.max_rect();
        self.strip = strip;
        let bottom = strip.top();
        ui.with_layout(Layout::bottom_up(Align::Center), |ui| {
            ui.add_space(TAB_GAP);
            let pie_tip = with_key(&self.settings.keys, "View Pie", keys::VIEW_PIE);
            if strip_button(ui, "View Pie", &pie_tip).clicked() {
                self.canvas.open_pie();
            }
            let (icon, tip) = match self.canvas.projection() {
                Projection::Perspective => ("Perspective", "Perspective · Click For Parallel"),
                Projection::Parallel => ("Parallel", "Parallel · Click For Perspective"),
            };
            if strip_button(ui, icon, tip).clicked() {
                self.canvas.toggle_projection();
            }
            for (name, tool) in [
                ("Orbit", NavTool::Orbit),
                ("Pan", NavTool::Pan),
                ("Zoom", NavTool::Zoom),
            ] {
                let on = self.canvas.nav_tool() == tool;
                if strip_toggle(ui, name, on).clicked() {
                    self.canvas.toggle_nav(tool);
                }
            }
        });
        let right = self.settings.panel_side == PanelSide::Right;
        // From the window edge to TAB_PROTRUDE past the strip's canvas edge.
        let (x0, x1) = if right {
            (strip.left() - TAB_PROTRUDE, strip.right())
        } else {
            (strip.left(), strip.right() + TAB_PROTRUDE)
        };
        let mut y = bottom + TAB_GAP * 2.0;
        self.tab_layout = TABS
            .iter()
            .map(|tab| {
                let galley = ui.painter().layout_no_wrap(
                    tab.name.to_string(),
                    egui::FontId::proportional(13.0),
                    egui::Color32::PLACEHOLDER,
                );
                let rect = egui::Rect::from_min_max(
                    egui::pos2(x0, y),
                    egui::pos2(x1, y + galley.size().x + 2.0 * TAB_TEXT_PAD),
                );
                y = rect.bottom() + TAB_GAP;
                (rect, galley)
            })
            .collect();
    }

    /// The tabs, drawn over the canvas edge: each runs from the window edge
    /// and reaches [`TAB_PROTRUDE`] onto the canvas; its corners are square
    /// on the window edge and rounded on the canvas side. Closed tabs are a
    /// mid grey on the strip's white, lighter under the pointer; the open tab
    /// takes its panel's colour, with no border on the canvas side, so it
    /// runs into the panel. Text reads top to bottom with the bar on the
    /// right and bottom to top on the left.
    ///
    /// Resting the pointer on a tab opens its panel (after
    /// [`TAB_HOVER_SECS`], so crossing the strip opens nothing); clicking a
    /// tab opens it at once, and clicking the open tab closes it.
    fn tabs_overlay(&mut self, ctx: &egui::Context) {
        if self.tab_layout.is_empty() {
            return;
        }
        let open = self.settings.panel_open.then_some(self.tab());
        let right = self.settings.panel_side == PanelSide::Right;
        let now = ctx.input(|i| i.time);
        let layout = self.tab_layout.clone();
        let mut hovered_tab = None;
        let mut clicked = None;
        // Painted on a foreground layer, with clicks read straight from the
        // pointer: an Area here would claim the pointer over its whole extent
        // and swallow clicks meant for the panel beside the tabs.
        let painter = ctx.layer_painter(egui::LayerId::new(
            egui::Order::Foreground,
            egui::Id::new("tab_overlay"),
        ));
        let (hover_pos, clicked_at) = ctx.input(|i| {
            (
                i.pointer.hover_pos(),
                i.pointer
                    .primary_clicked()
                    .then(|| i.pointer.interact_pos())
                    .flatten(),
            )
        });
        // Only when nothing above the tabs (a menu, a popup) has the pointer.
        let free = |p: egui::Pos2| {
            ctx.layer_id_at(p)
                .is_none_or(|l| l.order <= egui::Order::Foreground)
        };
        let visuals = ctx.global_style().visuals.clone();
        let panel_fill = visuals.panel_fill;
        let border = visuals.widgets.noninteractive.bg_stroke;
        let r = f32::from(TAB_RADIUS);
        let radius = egui::CornerRadius {
            nw: if right { TAB_RADIUS } else { 0 },
            sw: if right { TAB_RADIUS } else { 0 },
            ne: if right { 0 } else { TAB_RADIUS },
            se: if right { 0 } else { TAB_RADIUS },
        };
        for (i, (rect, galley)) in layout.into_iter().enumerate() {
            let tab = i as u8;
            let active = open == Some(tab);
            let hovered = hover_pos.is_some_and(|p| rect.contains(p) && free(p));
            if hovered {
                hovered_tab = Some(tab);
            }
            if clicked_at.is_some_and(|p| rect.contains(p) && free(p)) {
                clicked = Some((tab, active));
            }
            if active {
                painter.rect_filled(rect, radius, panel_fill);
                // Border along the top and bottom and round the canvas-side
                // corners; open along the tip, where the panel joins, and at
                // the window edge.
                let (edge, tip) = if right {
                    (rect.right(), rect.left() + 0.5)
                } else {
                    (rect.left(), rect.right() - 0.5)
                };
                let inward = if right { 1.0 } else { -1.0 };
                let cx = tip + inward * r;
                let mut top = vec![egui::pos2(edge, rect.top() + 0.5)];
                top.extend(tip_arc(
                    egui::pos2(cx, rect.top() + r),
                    r - 0.5,
                    right,
                    true,
                ));
                painter.add(egui::Shape::line(top, border));
                let mut bottom = vec![egui::pos2(edge, rect.bottom() - 0.5)];
                bottom.extend(tip_arc(
                    egui::pos2(cx, rect.bottom() - r),
                    r - 0.5,
                    right,
                    false,
                ));
                painter.add(egui::Shape::line(bottom, border));
            } else {
                let fill = if hovered { TAB_HOVER } else { TAB_FILL };
                painter.rect_filled(rect, radius, fill);
            }
            let colour = if active {
                egui::Color32::from_gray(20)
            } else {
                TAB_TEXT
            };
            // Read top to bottom on the right (a quarter turn clockwise),
            // bottom to top on the left (anticlockwise).
            let h = galley.size().y;
            let (pos, angle) = if right {
                (
                    egui::pos2(rect.center().x + h * 0.5, rect.top() + TAB_TEXT_PAD),
                    std::f32::consts::FRAC_PI_2,
                )
            } else {
                (
                    egui::pos2(rect.center().x - h * 0.5, rect.bottom() - TAB_TEXT_PAD),
                    -std::f32::consts::FRAC_PI_2,
                )
            };
            painter.add(egui::epaint::TextShape::new(pos, galley, colour).with_angle(angle));
        }
        if let Some((tab, active)) = clicked {
            // A click just after the pointer opened this tab keeps it open.
            let just_opened = active && now - self.tab_opened_at < TAB_CLICK_GRACE_SECS;
            if active && !just_opened {
                self.settings.panel_open = false;
            } else {
                self.open_tab_panel(tab, now);
            }
            self.settings.save(&self.paths.config);
        }
        // Opening on a resting pointer.
        match (hovered_tab, self.tab_hover) {
            (Some(tab), Some((t, since))) if t == tab => {
                let waited = now - since;
                if open != Some(tab) {
                    if waited >= TAB_HOVER_SECS {
                        self.open_tab_panel(tab, now);
                        self.settings.save(&self.paths.config);
                    } else {
                        ctx.request_repaint_after(std::time::Duration::from_secs_f64(
                            TAB_HOVER_SECS - waited,
                        ));
                    }
                }
            }
            (Some(tab), _) => {
                self.tab_hover = Some((tab, now));
                ctx.request_repaint_after(std::time::Duration::from_secs_f64(TAB_HOVER_SECS));
            }
            (None, _) => self.tab_hover = None,
        }
    }

    /// Opens tab `tab`'s panel (swapping out any other), noting when.
    fn open_tab_panel(&mut self, tab: u8, now: f64) {
        self.settings.panel_open = true;
        self.settings.panel_tab = tab;
        self.tab_opened_at = now;
    }

    /// The open tab, kept within the tabs there are.
    fn tab(&self) -> u8 {
        self.settings.panel_tab.min(TABS.len() as u8 - 1)
    }

    /// The open tab's panel. It slides out from under its tab's tip over the
    /// canvas ([`PANEL_SLIDE_SECS`]), and back in when it closes; it runs
    /// from the top of the canvas down to `bottom` (above Operation Inputs),
    /// and at least to the foot of its tab. Its border is left open where the
    /// tab joins it.
    fn side_panel(&mut self, ui: &mut Ui, view: egui::Rect, bottom: f32) {
        let open = self.settings.panel_open;
        if open {
            self.shown_tab = self.tab();
        }
        let out =
            ui.ctx()
                .animate_bool_with_time(egui::Id::new("panel_slide"), open, PANEL_SLIDE_SECS);
        let tab = usize::from(self.shown_tab);
        if out <= 0.0 || tab >= TABS.len() {
            return;
        }
        let right = self.settings.panel_side == PanelSide::Right;
        let joint = self.tab_layout.get(tab).map(|(r, _)| *r);
        // The panel's edge meets the tab's tip.
        let tip = match (joint, right) {
            (Some(j), true) => j.left(),
            (Some(j), false) => j.right(),
            (None, true) => view.right(),
            (None, false) => view.left(),
        };
        let travel = (1.0 - out) * PANEL_WIDTH;
        let (x, clip) = if right {
            (
                tip - PANEL_WIDTH + travel,
                egui::Rect::from_x_y_ranges(view.left()..=tip, view.y_range()),
            )
        } else {
            (
                tip - travel,
                egui::Rect::from_x_y_ranges(tip..=view.right(), view.y_range()),
            )
        };
        let reach = joint.map_or(0.0, |j| j.bottom() + TAB_GAP);
        let height = (bottom - view.top() - 20.0)
            .max(80.0)
            .max(reach - view.top());
        let fill = ui.visuals().panel_fill;
        let border = ui.visuals().widgets.noninteractive.bg_stroke;
        egui::Area::new(egui::Id::new("side_panel"))
            .fixed_pos(egui::pos2(x, view.top()))
            .order(egui::Order::Middle)
            .show(ui.ctx(), |ui| {
                ui.set_clip_rect(clip);
                let shown = egui::Frame::new()
                    .fill(fill)
                    .inner_margin(6.0)
                    .show(ui, |ui| {
                        ui.set_width(PANEL_WIDTH - 12.0);
                        ui.set_height(height);
                        self.panel_contents(ui, tab);
                    });
                // The border, inside the panel's edge, open along the tab.
                let r = shown.response.rect.shrink(0.5);
                let painter = ui.painter().clone();
                let (near, far) = if right {
                    (r.right(), r.left())
                } else {
                    (r.left(), r.right())
                };
                painter.line_segment([r.left_top(), r.right_top()], border);
                painter.line_segment([r.left_bottom(), r.right_bottom()], border);
                painter.line_segment(
                    [egui::pos2(far, r.top()), egui::pos2(far, r.bottom())],
                    border,
                );
                let gap = joint.map(|j| {
                    (
                        j.top() + f32::from(TAB_RADIUS),
                        j.bottom() - f32::from(TAB_RADIUS),
                    )
                });
                match gap {
                    Some((a, b)) => {
                        painter
                            .line_segment([egui::pos2(near, r.top()), egui::pos2(near, a)], border);
                        painter.line_segment(
                            [egui::pos2(near, b), egui::pos2(near, r.bottom())],
                            border,
                        );
                    }
                    None => {
                        painter.line_segment(
                            [egui::pos2(near, r.top()), egui::pos2(near, r.bottom())],
                            border,
                        );
                    }
                }
            });
    }

    /// Operation Inputs: a fixed box in the canvas's bottom corner on the
    /// panel side, apart from the panels so it shows with every panel closed;
    /// collapsed to its title while nothing needs values. Returns the box's
    /// rectangle.
    fn operation_inputs_box(&mut self, ui: &mut Ui, view: egui::Rect) -> egui::Rect {
        let right = self.settings.panel_side == PanelSide::Right;
        let (pivot, corner) = if right {
            (egui::Align2::RIGHT_BOTTOM, view.right_bottom())
        } else {
            (egui::Align2::LEFT_BOTTOM, view.left_bottom())
        };
        let r = egui::Area::new(egui::Id::new("operation_inputs_box"))
            .fixed_pos(corner)
            .pivot(pivot)
            .order(egui::Order::Middle)
            .show(ui.ctx(), |ui| {
                egui::Frame::new()
                    .fill(ui.visuals().panel_fill)
                    .stroke(ui.visuals().widgets.noninteractive.bg_stroke)
                    .inner_margin(6.0)
                    .show(ui, |ui| {
                        // Its far edge lines up with the panel's, which
                        // starts at the tab's tip, TAB_PROTRUDE onto the
                        // canvas (14: the margins and the stroke).
                        ui.set_width(PANEL_WIDTH + TAB_PROTRUDE - 14.0);
                        ui.strong("Operation Inputs");
                        if self.canvas.patch_source().is_some() {
                            if self.canvas.patch_controls(ui)
                                && let Some(edit) = self.canvas.patch_edit(self.model_state())
                            {
                                self.apply_retopo(edit, "Patch Applied");
                            }
                        } else if self.canvas.strip_source().is_some() {
                            if self.canvas.strip_controls(ui) {
                                self.apply_strip();
                            }
                        } else if self.slide.is_some() {
                            self.slide_inputs(ui);
                        } else if self.voxel.open {
                            self.voxel_inputs(ui);
                        } else if self.fuse.step == Some(Step::Weld) {
                            self.weld_inputs(ui);
                        } else if self.fuse.step == Some(Step::Degenerate) {
                            self.degenerate_inputs(ui);
                        } else if self.fuse.step == Some(Step::RemoveSmall) {
                            self.small_inputs(ui);
                        } else if self.fuse.step == Some(Step::Split) {
                            self.limit_input(ui, Step::Split);
                        } else if self.fuse.step == Some(Step::Zip) {
                            self.zip_inputs(ui);
                        } else if self.fuse.step == Some(Step::Fill) {
                            self.fill_inputs(ui);
                        } else if self.fuse.step == Some(Step::Orient) {
                            ui.weak("Nothing To Type");
                        } else if self.fuse.step == Some(Step::Resolve) {
                            self.limit_input(ui, Step::Resolve);
                        } else if self.fuse.step == Some(Step::Planar) {
                            self.planar_inputs(ui);
                        } else if self.fuse.step == Some(Step::Improve) {
                            self.improve_inputs(ui);
                        } else {
                            if self.hollow.open {
                                let ctx = ui.ctx().clone();
                                self.hollow_inputs(ui, &ctx);
                            }
                            if self.thicken.open {
                                let ctx = ui.ctx().clone();
                                self.thicken_inputs(ui, &ctx);
                            }
                            if self.shell.open {
                                let ctx = ui.ctx().clone();
                                self.shell_inputs(ui, &ctx);
                            }
                            if self.surface.open {
                                let ctx = ui.ctx().clone();
                                self.surface_inputs(ui, &ctx);
                            }
                            if self.remesh.open {
                                let ctx = ui.ctx().clone();
                                self.remesh_inputs(ui, &ctx);
                            }
                            if self.thickness_open {
                                self.thickness_inputs(ui);
                            }
                            if self.curvature_open {
                                self.curvature_inputs(ui);
                            }
                            if self.quality_open {
                                self.quality_inputs(ui);
                            }
                            if self.measure_open {
                                self.measure_inputs(ui);
                            }
                            if self.draw_quads_open {
                                self.draw_quads_inputs(ui);
                            }
                            if self.section_open {
                                self.section_inputs(ui);
                            }
                            if self.compare_open {
                                self.compare_inputs(ui);
                            }
                            if self.transform_open {
                                self.transform_inputs(ui);
                            }
                            if self.plane_cut_open {
                                self.plane_cut_inputs(ui);
                            }
                            if self.mirror_open {
                                self.mirror_inputs(ui);
                            }
                            if self.erase_fill_open {
                                self.erase_fill_inputs(ui);
                            }
                            if self.merge_flat_open {
                                self.merge_flat_inputs(ui);
                            }
                            if self.bridge_open {
                                self.bridge_inputs(ui);
                            }
                            if self.project_tool.open {
                                self.project_inputs(ui);
                            }
                            if self.decimate_open {
                                self.decimate_inputs(ui);
                            }
                            if self.canvas.guides.open {
                                let before = self.canvas.guides.reach;
                                self.canvas.paths_panel(ui);
                                if !self.canvas.guides.move_poles
                                    && (before != self.canvas.guides.reach
                                        || self.settings.show_poles
                                            != self.canvas.guides.preview.show_poles
                                        || self.settings.direction_preview
                                            != self.canvas.guides.preview.enabled)
                                {
                                    self.settings.show_poles =
                                        self.canvas.guides.preview.show_poles;
                                    self.settings.direction_preview =
                                        self.canvas.guides.preview.enabled;
                                    self.settings.path_reach = self.canvas.guides.reach;
                                    self.settings.save(&self.paths.config);
                                }
                                if let Some(edit) = self.canvas.guides.pending.take() {
                                    self.apply_session_edit(edit);
                                }
                            }
                            if self.canvas.brush.open {
                                self.brush_inputs(ui);
                            }
                            if self.features.open {
                                self.feature_inputs(ui);
                            }
                            if self.subdivide_open {
                                self.subdivide_inputs(ui);
                            }
                            if self.tris_quads_open {
                                self.tris_quads_inputs(ui);
                            }
                            if self.quad_remesh_open {
                                self.quad_remesh_inputs(ui);
                            }
                            if self.align_open {
                                self.align_inputs(ui);
                            }
                            if self.select_by_condition_open {
                                self.select_by_condition_inputs(ui);
                            }
                            if self.smooth_tool.open {
                                self.smoothing_inputs(ui, false);
                            }
                            if self.denoise_tool.open {
                                self.smoothing_inputs(ui, true);
                            }
                            if self.unsharp_tool.open {
                                self.unsharp_inputs(ui);
                            }
                            if self.deform_tool.open {
                                self.deform_inputs(ui);
                            }
                            if self.merge_tool.open {
                                self.merge_inputs(ui);
                            }
                            if self.origin_open {
                                self.set_origin_inputs(ui);
                            }
                            if self.cursor_open {
                                self.cursor_inputs(ui);
                            }
                            if let Some(tool) = self.canvas.select_tool() {
                                self.select_inputs(ui, tool);
                            } else if self.faults.open
                                && !self.surface.open
                                && !self.remesh.open
                                && !self.hollow.open
                                && !self.thicken.open
                                && !self.shell.open
                                && !self.origin_open
                                && !self.cursor_open
                                && !self.thickness_open
                                && !self.curvature_open
                                && !self.quality_open
                                && !self.measure_open
                                && !self.section_open
                                && !self.compare_open
                                && !self.smooth_tool.open
                                && !self.transform_open
                                && !self.plane_cut_open
                                && !self.mirror_open
                                && !self.erase_fill_open
                                && !self.merge_flat_open
                                && !self.bridge_open
                                && !self.project_tool.open
                                && !self.decimate_open
                                && !self.canvas.guides.open
                                && !self.canvas.brush.open
                                && !self.features.open
                                && !self.subdivide_open
                                && !self.tris_quads_open
                                && !self.quad_remesh_open
                                && !self.align_open
                                && !self.select_by_condition_open
                                && !self.denoise_tool.open
                                && !self.unsharp_tool.open
                                && !self.deform_tool.open
                                && !self.merge_tool.open
                            {
                                self.inspect_inputs(ui);
                            }
                        }
                    });
            });
        r.response.rect
    }

    /// A select tool's values: its mode (Box and Lasso five, Circle three,
    /// as Blender's), Select Circle's diameter, and the faces selected.
    fn select_inputs(&mut self, ui: &mut Ui, tool: SelectTool) {
        let v = &mut self.settings.select;
        let before = *v;
        ui.label(tool.name());
        let mode = match tool {
            SelectTool::Box => Some(&mut v.box_mode),
            SelectTool::Lasso => Some(&mut v.lasso_mode),
            SelectTool::Circle => Some(&mut v.circle_mode),
            SelectTool::Outline => Some(&mut v.outline_mode),
            SelectTool::Tweak | SelectTool::Loop | SelectTool::Ring => None,
        };
        if let Some(mode) = mode {
            ui.horizontal(|ui| {
                for &m in tool.modes() {
                    let (label, tip) = mode_label(m);
                    let on = mode.mode() == m;
                    if ui.selectable_label(on, label).on_hover_text(tip).clicked() {
                        *mode = SelectMode::from_mode(m);
                    }
                }
            });
        }
        if tool == SelectTool::Circle {
            egui::Grid::new("select_inputs")
                .num_columns(2)
                .spacing([12.0, 6.0])
                .show(ui, |ui| {
                    ui.label("Circle Diameter (px)");
                    ui.add(
                        number(&mut v.circle_diameter)
                            .range(2.0..=2000.0)
                            .speed(0.0),
                    )
                    .on_hover_text("The Brush's Size On Screen");
                    ui.end_row();
                });
        }
        if *v != before {
            self.settings.save(&self.paths.config);
        }
        if let Some(mesh) = self.canvas.mesh() {
            ui.weak(match self.canvas.select_kind() {
                selection::Kind::Vertices => {
                    format!("{} Vertices Selected", mesh.selected_point_count())
                }
                selection::Kind::Edges => format!("{} Edges Selected", mesh.selected_edges().len()),
                selection::Kind::Faces => format!("{} Faces Selected", mesh.selected_count()),
            });
        }
    }

    /// Hollow's Wall Thickness: as typed, else the Minimum Wall or 2 mm.
    fn hollow_wall(&self) -> f64 {
        self.settings
            .hollow_wall
            .unwrap_or_else(|| self.min_wall().unwrap_or(0.0).max(DEFAULT_WALL))
    }

    /// Hollow's values and buttons: see `hollow.rs`.
    fn hollow_inputs(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        ui.label("Hollow");
        let mut wall = self.hollow_wall();
        let mut grid = self.settings.hollow_grid;
        let min_wall = self.min_wall();
        egui::Grid::new("hollow_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Wall Thickness (mm)");
                ui.add(number(&mut wall).range(0.01..=1000.0).speed(0.0))
                    .on_hover_text("The Wall Left Inside The Outer Surface");
                ui.end_row();
                ui.label("Grid Size (mm)");
                ui.add(number(&mut grid).range(0.01..=100.0).speed(0.0))
                    .on_hover_text("Finer Follows The Surface Closer, Slower");
                ui.end_row();
            });
        if wall != self.hollow_wall() || grid != self.settings.hollow_grid {
            self.settings.hollow_wall = Some(wall);
            self.settings.hollow_grid = grid;
            self.settings.save(&self.paths.config);
        }
        if let Some(min_wall) = min_wall
            && wall < min_wall
        {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "Wall Thinner Than The Minimum ({min_wall} mm, {})",
                    self.wall_source()
                ),
            );
        }
        self.drain_inputs(ui);
        let preserved: Vec<String> = self
            .canvas
            .mesh()
            .map(|m| {
                self.vgroups
                    .active
                    .iter()
                    .filter_map(|&g| m.vertex_groups().get(g).map(|g| g.name.clone()))
                    .collect()
            })
            .unwrap_or_default();
        if preserved.is_empty() {
            ui.weak("Preserving None · Make A Group Active In Vertex Groups");
        } else {
            ui.weak(format!("Preserving {}", preserved.join(", ")));
        }
        let running = self.hollow.running.is_some();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_hollow(ctx);
            }
            if ui
                .add_enabled(self.hollow.previewing && !running, Button::new("Apply"))
                .on_hover_text("Keeps The Hollowed Part")
                .clicked()
            {
                self.hollow.previewing = false;
                self.say("Hollow Applied".into(), ctx);
            }
            if ui
                .add_enabled(self.hollow.previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_hollow();
            }
        });
        if running {
            ui.weak("Hollowing…");
        }
    }

    /// Hollow's drain holes (SD-MF-005): the diameter, Place Holes, Propose
    /// and its print direction, and the holes so far.
    fn drain_inputs(&mut self, ui: &mut Ui) {
        let s = &mut self.settings;
        let before = (s.drain_diameter, s.drain_propose, s.drain_direction);
        egui::Grid::new("drain_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Drain Hole Diameter (mm)");
                ui.add(number(&mut s.drain_diameter).range(0.1..=100.0).speed(0.0))
                    .on_hover_text("Each Hole's Width Across");
                ui.end_row();
                ui.label("Propose Holes");
                ui.horizontal(|ui| {
                    ui.checkbox(&mut s.drain_propose, "")
                        .on_hover_text("Two On Each Cavity: Its Lowest And Highest Points");
                    egui::ComboBox::from_id_salt("drain_direction")
                        .selected_text(format!(
                            "Down {}",
                            crate::hollow::DIRECTIONS[s.drain_direction.min(5)].0
                        ))
                        .show_ui(ui, |ui| {
                            for (i, (name, _)) in crate::hollow::DIRECTIONS.iter().enumerate() {
                                ui.selectable_value(
                                    &mut s.drain_direction,
                                    i,
                                    format!("Down {name}"),
                                );
                            }
                        })
                        .response
                        .on_hover_text("The Way Down As The Part Prints");
                });
                ui.end_row();
            });
        if (s.drain_diameter, s.drain_propose, s.drain_direction) != before {
            self.settings.save(&self.paths.config);
        }
        let small = self.settings.drain_diameter < self.settings.minimum_drain;
        if small {
            ui.colored_label(
                ui.visuals().warn_fg_color,
                format!(
                    "Smaller Than The Minimum Drain Hole ({} mm)",
                    self.settings.minimum_drain
                ),
            );
        }
        ui.horizontal(|ui| {
            let placing = self.hollow.placing;
            if ui
                .selectable_label(placing, "Place Holes")
                .on_hover_text("Click On The Surface To Add One · Right-Click One To Take It Away")
                .clicked()
            {
                self.hollow.placing = !placing;
            }
            if ui
                .add_enabled(!self.hollow.holes.is_empty(), Button::new("Clear Holes"))
                .clicked()
            {
                self.hollow.holes.clear();
            }
        });
        ui.weak(format!(
            "{} Placed · {} Proposed · Cut At Preview",
            self.hollow.holes.len(),
            self.hollow.proposed.len()
        ));
    }

    /// Runs Hollow on a worker for Preview, taking back a Preview shown.
    fn start_hollow(&mut self, ctx: &egui::Context) {
        if !self.faults.inspected {
            self.say("Hollow: Run Inspect First".into(), ctx);
            return;
        }
        if let Some(why) = first_fix(|k| self.faults.count(k)) {
            self.say(format!("Hollow: {why}"), ctx);
            return;
        }
        self.cancel_hollow();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let values = forge_rebuild::hollow::Values {
            wall: self.hollow_wall(),
            grid: self.settings.hollow_grid,
            preserved: self.vgroups.active.into_iter().collect(),
        };
        let s = &self.settings;
        let drains = crate::hollow::DrainValues {
            holes: self.hollow.holes.clone(),
            diameter: s.drain_diameter,
            minimum: s.minimum_drain,
            propose: s
                .drain_propose
                .then(|| crate::hollow::DIRECTIONS[s.drain_direction.min(5)].1),
            weld: s.weld_distance,
            degenerate: s.degenerate_distance,
        };
        self.hollow.proposed.clear();
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
            let mut done = crate::hollow::hollow_with_holes(work, &values, &drains);
            if let (Some(s), Ok(d)) = (&scoped, &mut done) {
                d.hollowed.edit = s.lift(&mesh, &d.hollowed.edit);
            }
            let _ = send.send(done);
        });
        self.hollow.running = Some((receive, std::time::Instant::now()));
        ctx.request_repaint();
    }

    /// Takes back a Preview shown, and drops one running.
    fn cancel_hollow(&mut self) {
        self.hollow.running = None;
        if std::mem::take(&mut self.hollow.previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Takes a finished Preview: applied as one undo step, its Not
    /// Hollowed faces shown as H dots.
    /// Surface Check's values: the scope and the Lock Distance, and the
    /// button that runs it.
    fn surface_inputs(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        ui.label("Surface Check");
        // Whether anything is selected: a count, not the scope itself,
        // which is worked out only when Check is clicked (0.0.49: it was
        // worked out over every face on every frame).
        let has_selection = self.canvas.mesh().is_some_and(|m| {
            m.selected_count() > 0 || !m.selected_edges().is_empty() || m.selected_point_count() > 0
        });
        if !has_selection {
            self.surface.selection = false;
        }
        ui.horizontal(|ui| {
            if ui
                .selectable_label(!self.surface.selection, "Whole Mesh")
                .clicked()
            {
                self.surface.selection = false;
            }
            ui.add_enabled_ui(has_selection, |ui| {
                if ui
                    .selectable_label(self.surface.selection, "Selection")
                    .on_hover_text(
                        "The Selected Faces, And Those Touching Selected Points Or Edges",
                    )
                    .on_disabled_hover_text("Nothing Selected")
                    .clicked()
                {
                    self.surface.selection = true;
                }
            });
        });
        let v = &mut self.settings.inspect;
        let before = *v;
        egui::Grid::new("surface_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Lock Distance (mm)");
                ui.add(number(&mut v.lock_distance).range(0.0001..=10.0).speed(0.0))
                    .on_hover_text(
                        "Surfaces Closer Than This Are Looked At · Raise It To Look Further",
                    );
                ui.end_row();
            });
        if *v != before {
            self.settings.save(&self.paths.config);
        }
        let running = self.surface.running.is_some();
        let mesh = self.canvas.mesh();
        if ui
            .add_enabled(!running && mesh.is_some(), Button::new("Check"))
            .clicked()
            && let Some(mesh) = mesh
        {
            let scope = if self.surface.selection {
                crate::surface_check::scope_faces(mesh)
            } else {
                None
            };
            let receive = crate::surface_check::start(
                mesh,
                scope,
                self.settings.inspect.lock_distance,
                self.inspect_values(),
            );
            self.surface.running = Some((receive, std::time::Instant::now()));
            self.say("Surface Check: Checking…".to_owned(), ctx);
        }
        if running {
            ui.weak("Checking…");
        }
    }

    /// Remesh's table and buttons: see `remesh.rs`.
    fn remesh_inputs(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        ui.label("Remesh");
        let names: Vec<String> = self.canvas.mesh().map_or_else(Vec::new, |m| {
            m.vertex_groups().iter().map(|g| g.name.clone()).collect()
        });
        let mut ungrouped = self.settings.remesh_ungrouped;
        let mut angle = self.settings.remesh_feature_angle;
        let mut min_crease = self.settings.remesh_min_crease;
        let mut shortest = self.settings.remesh_shortest;
        let mut longest = self.settings.remesh_longest;
        let mut measured = self.settings.remesh_measured;
        let mut output = self.settings.remesh_output;
        let mut weighting = self.settings.remesh_weighting;
        let mut variant = self.settings.remesh_variant;
        let before = (
            ungrouped, angle, min_crease, shortest, longest, measured, output, weighting, variant,
        );
        // The Selected row shows while anything is selected, starting on
        // Edge Length.
        let has_selection = self.canvas.mesh().is_some_and(|m| {
            m.selected_count() > 0 || !m.selected_edges().is_empty() || m.selected_point_count() > 0
        });
        if has_selection && !self.remesh.selected_set {
            self.remesh.selected.setting = Setting::EdgeLength;
            self.remesh.selected_set = true;
        }
        let row_ui = |ui: &mut Ui, id: &str, row: &mut RemeshRow| {
            egui::ComboBox::from_id_salt((id, "remesh"))
                .selected_text(row.setting.label())
                .width(96.0)
                .show_ui(ui, |ui| {
                    for s in [
                        Setting::Keep,
                        Setting::EdgeLength,
                        Setting::Tolerance,
                        Setting::Count,
                    ] {
                        ui.selectable_value(&mut row.setting, s, s.label());
                    }
                });
            match row.setting {
                Setting::Keep => {
                    ui.add_enabled(false, number(&mut row.length));
                }
                Setting::EdgeLength => {
                    ui.add(number(&mut row.length).range(0.0..=1000.0).speed(0.0))
                        .on_hover_text("mm · 0 Is Not Set: The Row's Faces Are Kept");
                }
                Setting::Tolerance => {
                    ui.add(number(&mut row.tolerance).range(0.0..=1000.0).speed(0.0))
                        .on_hover_text(
                            "mm Off The Original · 0 Is Not Set: The Row's Faces Are Kept",
                        );
                }
                Setting::Count => {
                    ui.add(number(&mut row.count).speed(0.0))
                        .on_hover_text("Faces · 0 Is Not Set: The Row's Faces Are Kept");
                }
            }
        };
        ScrollArea::vertical()
            .max_height(200.0)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                egui::Grid::new("remesh_table")
                    .num_columns(3)
                    .spacing([6.0, 4.0])
                    .show(ui, |ui| {
                        for h in ["Group", "Setting", "Value"] {
                            ui.weak(h);
                        }
                        ui.end_row();
                        if has_selection {
                            ui.label("Selected");
                            row_ui(ui, "selected", &mut self.remesh.selected);
                            ui.end_row();
                        }
                        for name in &names {
                            let row = self.remesh.rows.entry(name.clone()).or_default();
                            ui.label(name);
                            row_ui(ui, name, row);
                            ui.end_row();
                        }
                        ui.label("Ungrouped");
                        row_ui(ui, "ungrouped", &mut ungrouped);
                        ui.end_row();
                    });
            });
        ui.horizontal(|ui| {
            ui.label("Output");
            for (o, hover) in [
                (crate::remesh::Output::Tris, "Triangles"),
                (crate::remesh::Output::Quads, "Every Face A Quad"),
                (
                    crate::remesh::Output::Mixed,
                    "Quads, Tris Only Where Needed",
                ),
            ] {
                ui.selectable_value(&mut output, o, o.label())
                    .on_hover_text(hover);
            }
        });
        if output == crate::remesh::Output::Mixed {
            ui.horizontal(|ui| {
                ui.label("Weighting");
                ui.add(number(&mut weighting).range(0.0..=100.0).speed(0.0))
                    .on_hover_text("0 Merges Every Pair Of Triangles It Can · 100 Leaves Them");
            });
        }
        if output != crate::remesh::Output::Tris {
            ui.horizontal(|ui| {
                ui.label("Variant");
                ui.add(egui::DragValue::new(&mut variant).speed(0.0))
                    .on_hover_text(
                        "Another Number, Another Layout · The Same Number, The Same Result",
                    );
            });
        }
        ui.horizontal(|ui| {
            ui.label("Feature Angle (°)");
            ui.add(number(&mut angle).range(0.0..=180.0).speed(0.0))
                .on_hover_text("Edges Whose Faces Meet At More Than This Are Held As Creases");
            if angle <= 0.0 {
                ui.weak("Not Set · No Creases Held");
            }
        });
        ui.horizontal(|ui| {
            ui.label("Minimum Crease (mm)");
            ui.add(number(&mut min_crease).range(0.0..=1000.0).speed(0.0))
                .on_hover_text("Joined Creases Shorter Than This In All Are Not Held");
            if min_crease <= 0.0 {
                ui.weak("Not Set · Every Crease Held");
            }
        });
        // Tolerance and Count rows' values, shown while a row has one.
        let adaptive = |r: &RemeshRow| matches!(r.setting, Setting::Tolerance | Setting::Count);
        if adaptive(&ungrouped)
            || (has_selection && adaptive(&self.remesh.selected))
            || names
                .iter()
                .any(|n| self.remesh.rows.get(n).is_some_and(adaptive))
        {
            ui.horizontal(|ui| {
                ui.label("Shortest Edge (mm)");
                ui.add(number(&mut shortest).range(0.0..=1000.0).speed(0.0))
                    .on_hover_text("Tolerance And Count Rows Make No Edge Shorter");
                if shortest <= 0.0 {
                    ui.weak("Not Set · The Area's Median Edge");
                }
            });
            ui.horizontal(|ui| {
                ui.label("Longest Edge (mm)");
                ui.add(number(&mut longest).range(0.0..=100_000.0).speed(0.0))
                    .on_hover_text("Tolerance And Count Rows Make No Edge Longer");
                if longest <= 0.0 {
                    ui.weak("Not Set · No Limit");
                }
            });
            ui.horizontal(|ui| {
                ui.label("Measured");
                for (m, text, hover) in [
                    (
                        Measured::Worst,
                        "Worst",
                        "No Point Further Off Than The Tolerance",
                    ),
                    (
                        Measured::Average,
                        "Average",
                        "The Mean Distance Within The Tolerance",
                    ),
                ] {
                    ui.selectable_value(&mut measured, m, text)
                        .on_hover_text(hover);
                }
            });
        }
        if (
            ungrouped, angle, min_crease, shortest, longest, measured, output, weighting, variant,
        ) != before
        {
            self.settings.remesh_output = output;
            self.settings.remesh_weighting = weighting;
            self.settings.remesh_variant = variant;
            self.settings.remesh_ungrouped = ungrouped;
            self.settings.remesh_feature_angle = angle;
            self.settings.remesh_min_crease = min_crease;
            self.settings.remesh_shortest = shortest;
            self.settings.remesh_longest = longest;
            self.settings.remesh_measured = measured;
            self.settings.save(&self.paths.config);
        }
        let running = self.remesh.running.is_some();
        if let Some(estimate) = self.remesh.asking {
            ui.label(format!("About {estimate} Faces: Preview Anyway?"));
            ui.horizontal(|ui| {
                if ui.button("Preview").clicked() {
                    self.remesh.asking = None;
                    self.start_remesh(ctx, true);
                }
                if ui.button("No").clicked() {
                    self.remesh.asking = None;
                }
            });
        }
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_remesh(ctx, false);
            }
            if ui
                .add_enabled(self.remesh.previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.remesh.previewing = false;
                self.remesh.figures.clear();
                self.say("Remesh Applied".into(), ctx);
            }
            if ui
                .add_enabled(self.remesh.previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_remesh();
            }
        });
        if running {
            ui.weak("Remeshing…");
        }
        if !self.remesh.figures.is_empty() {
            egui::Grid::new("remesh_figures")
                .num_columns(6)
                .spacing([8.0, 2.0])
                .show(ui, |ui| {
                    for h in [
                        "Row",
                        "Faces",
                        "Tolerance",
                        "New Off Original: Worst · Mean",
                        "Original Off New: Worst · Mean",
                        "Edges: Min · Median · Max",
                    ] {
                        ui.weak(h);
                    }
                    ui.end_row();
                    for (name, f) in &self.remesh.figures {
                        ui.label(name);
                        ui.label(f.faces.to_string());
                        if f.tolerance > 0.0 {
                            ui.label(trimmed(round4(f.tolerance)));
                        } else {
                            ui.weak("—");
                        }
                        ui.label(format!(
                            "{} · {}",
                            trimmed(round4(f.worst)),
                            trimmed(round4(f.average))
                        ));
                        ui.label(format!(
                            "{} · {}",
                            trimmed(round4(f.back_worst)),
                            trimmed(round4(f.back_average))
                        ));
                        ui.label(format!(
                            "{} · {} · {}",
                            trimmed(round4(f.shortest)),
                            trimmed(round4(f.median)),
                            trimmed(round4(f.longest))
                        ));
                        ui.end_row();
                    }
                });
        }
    }

    /// Runs Remesh on a worker for Preview, taking back a Preview shown;
    /// above [`crate::remesh::ASK_ABOVE`] faces it asks first, unless
    /// `confirmed`.
    fn start_remesh(&mut self, ctx: &egui::Context, confirmed: bool) {
        self.cancel_remesh();
        log::info!("remesh: Preview clicked");
        let Some(mesh) = self.canvas.mesh().cloned() else {
            log::info!("remesh: no mesh");
            return;
        };
        let rows: Vec<RemeshRow> = mesh
            .vertex_groups()
            .iter()
            .map(|g| self.remesh.rows.get(&g.name).copied().unwrap_or_default())
            .collect();
        let scope = crate::surface_check::scope_faces(&mesh);
        let selected = scope.as_deref().map(|s| (s, self.remesh.selected));
        let (targets, face_row) =
            crate::remesh::face_rows(&mesh, &rows, self.settings.remesh_ungrouped, selected);
        log::info!(
            "remesh: rows {targets:?}, Ungrouped {:?}, faces taking a row {}",
            self.settings.remesh_ungrouped,
            face_row
                .iter()
                .filter(|&&r| targets.get(r as usize).is_some_and(|t| t.is_set()))
                .count()
        );
        if !targets.iter().any(|t| t.is_set()) {
            log::info!("remesh: stopped, no row has a value");
            self.say("Remesh: Give A Row A Value".into(), ctx);
            return;
        }
        let options = forge_remesh::isotropic::Options {
            feature_angle: self.settings.remesh_feature_angle,
            min_crease: self.settings.remesh_min_crease,
            bounds: forge_remesh::isotropic::Bounds {
                shortest: self.settings.remesh_shortest,
                longest: self.settings.remesh_longest,
            },
            measure: self.settings.remesh_measured.into(),
        };
        let quad = match self.settings.remesh_output {
            crate::remesh::Output::Tris => None,
            o => Some(forge_remesh::quad::Options {
                output: if o == crate::remesh::Output::Quads {
                    forge_remesh::quad::Output::Quads
                } else {
                    forge_remesh::quad::Output::Mixed
                },
                weighting: self.settings.remesh_weighting,
                variant: self.settings.remesh_variant,
                feature_angle: self.settings.remesh_feature_angle,
                adaptive: None,
                symmetry: [false; 3],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            }),
        };
        log::info!("remesh: {options:?}, quad {quad:?}");
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): remesh it alone, lift back.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
            let row_owned;
            let row: &[u32] = match &scoped {
                Some(s) => {
                    row_owned = s.sub_face_array(&face_row);
                    &row_owned
                }
                None => &face_row,
            };
            // Tolerance and Count rows read the curvature to estimate, so
            // the estimate is made here, off the window's thread.
            let estimate = if quad.is_some() {
                forge_remesh::quad::estimate(work, &targets, row, options)
            } else {
                forge_remesh::isotropic::estimate(work, &targets, row, options)
            };
            log::info!("remesh: estimate {estimate} faces");
            let outcome = if estimate > crate::remesh::ASK_ABOVE && !confirmed {
                Outcome::Ask(estimate)
            } else {
                let done = match quad {
                    Some(q) => forge_remesh::quad::remesh(work, &targets, row, q, options),
                    None => forge_remesh::isotropic::remesh(work, &targets, row, options),
                };
                match done {
                    Ok(mut done) => {
                        if let Some(s) = &scoped {
                            done.edit = s.lift(&mesh, &done.edit);
                        }
                        Outcome::Done(Box::new(done))
                    }
                    Err(why) => Outcome::Failed(why),
                }
            };
            let _ = send.send(outcome);
        });
        self.remesh.running = Some((receive, std::time::Instant::now()));
        self.say("Remesh: Remeshing…".into(), ctx);
    }

    /// Takes back a Preview shown, and drops one running.
    fn cancel_remesh(&mut self) {
        self.remesh.running = None;
        self.remesh.figures.clear();
        if std::mem::take(&mut self.remesh.previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Takes a finished Preview: applied as one undo step, with each row's
    /// figures.
    fn poll_remesh(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.remesh.running else {
            return;
        };
        let Ok(result) = running.try_recv() else {
            ctx.request_repaint_after(std::time::Duration::from_millis(200));
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.remesh.running = None;
        let done = match result {
            Outcome::Done(done) => *done,
            Outcome::Ask(estimate) => {
                self.remesh.asking = Some(estimate);
                self.say(format!("Remesh: About {estimate} Faces"), ctx);
                return;
            }
            Outcome::Failed(why) => {
                log::info!("remesh: {why}");
                self.say(format!("Remesh: {why}"), ctx);
                return;
            }
        };
        let mut names: Vec<String> = self.canvas.mesh().map_or_else(Vec::new, |m| {
            m.vertex_groups().iter().map(|g| g.name.clone()).collect()
        });
        names.push("Ungrouped".into());
        names.push("Selected".into());
        let faces: usize = done.rows.iter().map(|f| f.faces).sum();
        log::info!(
            "remesh: {faces} faces in {secs:.1} s, {} runs, {:?}",
            done.passes,
            done.rows
        );
        self.remesh.figures = names
            .into_iter()
            .zip(done.rows.iter().copied())
            .filter(|(_, f)| f.faces > 0)
            .collect();
        let history = &mut self.history;
        let edit = done.edit;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.remesh.previewing = true;
        }
        let runs = match done.over {
            Some(d) => {
                let by = match self.settings.remesh_measured {
                    Measured::Worst => "Worst",
                    Measured::Average => "Average",
                };
                format!(" · Tolerance Not Met: {by} {d:.3} mm")
            }
            None => String::new(),
        };
        let mut text =
            format!("Remesh Preview: {faces} Faces · {secs:.1} s{runs} · Apply Or Cancel");
        if done.open_edges > 0 {
            text += &format!(
                " · {} Open Or Over-Shared Edges: Run Fixes First",
                done.open_edges
            );
        }
        self.say(text, ctx);
    }

    /// Takes a finished Surface Check: its faults join the map, and the
    /// status line names the distance it used.
    fn poll_surface(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.surface.running else {
            return;
        };
        let Ok(done) = running.try_recv() else {
            ctx.request_repaint_after(std::time::Duration::from_millis(200));
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.surface.running = None;
        let places = done.faults.len();
        log::info!(
            "surface check: {places} faults at {} mm in {secs:.1} s",
            done.distance
        );
        self.faults.set_check(done.faults);
        self.refresh_outlines();
        let at = trimmed(done.distance);
        let text = match places {
            0 => format!("Surface Checked At {at} mm: No Faults · {secs:.1} s"),
            1 => format!("Surface Checked At {at} mm: 1 Place · {secs:.1} s"),
            n => format!("Surface Checked At {at} mm: {n} Places · {secs:.1} s"),
        };
        self.say(text, ctx);
    }

    fn poll_hollow(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.hollow.running else {
            return;
        };
        let Ok(result) = running.try_recv() else {
            ctx.request_repaint_after(std::time::Duration::from_millis(200));
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.hollow.running = None;
        let drained = match result {
            Ok(done) => done,
            Err(why) => {
                self.say(format!("Hollow: {why}"), ctx);
                return;
            }
        };
        self.hollow.proposed = drained.proposed;
        let (cut, refused) = (drained.cut, drained.refused);
        let done = drained.hollowed;
        log::info!(
            "hollow: {} cavities, {} dropped, {} not hollowed, {} points, {} faces, {} grid points in {secs:.1} s",
            done.cavities,
            done.dropped,
            done.not_hollowed.len(),
            done.edit.added_points.len(),
            done.edit.added_faces.len(),
            done.grid_points
        );
        let history = &mut self.history;
        let edit = done.edit;
        let changed = self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        });
        if changed {
            self.mesh_edited();
            self.hollow.previewing = done.cavities > 0;
        }
        let marks = self.canvas.mesh().map_or_else(Vec::new, |m| {
            forge_repair::inspect::face_faults(
                m,
                forge_repair::inspect::Kind::NotHollowed,
                &done.not_hollowed,
            )
        });
        let regions = marks.len();
        self.faults.set_extra(marks);
        self.refresh_outlines();
        let text = if done.cavities == 0 {
            "Hollow: Nothing Hollowed · Thinner Than Twice The Wall Everywhere".to_owned()
        } else {
            format!(
                "Hollow Preview: {} {} · {regions} Not Hollowed · {secs:.1} s · Apply Or Cancel",
                done.cavities,
                if done.cavities == 1 {
                    "Cavity"
                } else {
                    "Cavities"
                }
            )
        };
        let mut text = text;
        if cut > 0 {
            text.push_str(&format!(
                " · {cut} Drain {}",
                if cut == 1 { "Hole" } else { "Holes" }
            ));
        }
        if let Some(why) = refused.first() {
            text.push_str(&format!(" · {} Left Out: {why}", refused.len()));
        }
        self.say(text, ctx);
    }

    /// Thicken Walls' table and buttons: see `thicken.rs`.
    fn thicken_inputs(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        ui.label("Thicken Walls");
        let min_wall = self.min_wall().unwrap_or(START_THICKNESS);
        let names: Vec<String> = self.canvas.mesh().map_or_else(Vec::new, |m| {
            m.vertex_groups().iter().map(|g| g.name.clone()).collect()
        });
        let table_meld = self.settings.thicken_meld;
        let mut ungrouped = self.settings.thicken_ungrouped.row(min_wall);
        let before = ungrouped;
        // Each row's controls.
        let row_ui = |ui: &mut Ui, id: &str, row: &mut forge_rebuild::thicken::Row| {
            use forge_rebuild::thicken::{Justify, Role, Rule};
            egui::ComboBox::from_id_salt((id, "role"))
                .selected_text(role_name(row.role))
                .width(70.0)
                .show_ui(ui, |ui| {
                    for r in [Role::Off, Role::Keep, Role::Thicken] {
                        ui.selectable_value(&mut row.role, r, role_name(r));
                    }
                });
            let on = row.role == Role::Thicken;
            ui.add_enabled(
                on,
                number(&mut row.thickness).range(0.01..=1000.0).speed(0.0),
            );
            ui.add_enabled_ui(on, |ui| {
                egui::ComboBox::from_id_salt((id, "rule"))
                    .selected_text(rule_name(row.rule))
                    .width(70.0)
                    .show_ui(ui, |ui| {
                        for r in [Rule::AtLeast, Rule::Exactly] {
                            ui.selectable_value(&mut row.rule, r, rule_name(r));
                        }
                    });
            });
            ui.add_enabled_ui(on, |ui| {
                egui::ComboBox::from_id_salt((id, "justify"))
                    .selected_text(justify_name(row.justify))
                    .width(64.0)
                    .show_ui(ui, |ui| {
                        for j in [Justify::Centre, Justify::Out, Justify::In] {
                            ui.selectable_value(&mut row.justify, j, justify_name(j));
                        }
                    });
            });
            match row.meld {
                Some(mut m) => {
                    let mut clear = false;
                    ui.horizontal(|ui| {
                        ui.add(number(&mut m).range(0.0..=1000.0).speed(0.0));
                        clear = ui
                            .small_button("×")
                            .on_hover_text("Use The Table's Meld")
                            .clicked();
                    });
                    row.meld = (!clear).then_some(m);
                }
                None => {
                    if ui
                        .small_button("Table")
                        .on_hover_text("Uses The Table's Meld · Click To Set This Row's Own")
                        .clicked()
                    {
                        row.meld = Some(table_meld);
                    }
                }
            }
        };
        ScrollArea::vertical()
            .max_height(200.0)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                egui::Grid::new("thicken_table")
                    .num_columns(6)
                    .spacing([6.0, 4.0])
                    .show(ui, |ui| {
                        for h in ["Group", "Role", "mm", "Rule", "Side", "Meld"] {
                            ui.weak(h);
                        }
                        ui.end_row();
                        for name in &names {
                            let row = self.thicken.rows.entry(name.clone()).or_insert(
                                forge_rebuild::thicken::Row {
                                    thickness: min_wall,
                                    ..forge_rebuild::thicken::Row::default()
                                },
                            );
                            ui.label(name);
                            row_ui(ui, name, row);
                            ui.end_row();
                        }
                        ui.label("Ungrouped");
                        row_ui(ui, "ungrouped", &mut ungrouped);
                        ui.end_row();
                    });
            });
        let mut meld = table_meld;
        ui.horizontal(|ui| {
            ui.label("Meld (mm)");
            ui.add(number(&mut meld).range(0.0..=1000.0).speed(0.0))
                .on_hover_text("Moves Fade To Nothing Over This Distance · 0 For A Sharp Edge");
        });
        if ungrouped != before || meld != table_meld {
            self.settings.thicken_ungrouped = crate::settings::ThickenRow::from_row(ungrouped);
            self.settings.thicken_meld = meld;
            self.settings.save(&self.paths.config);
        }
        let running = self.thicken.running.is_some();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_thicken(ctx);
            }
            if ui
                .add_enabled(self.thicken.previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.thicken.previewing = false;
                self.say("Thicken Walls Applied".into(), ctx);
            }
            if ui
                .add_enabled(self.thicken.previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_thicken();
            }
        });
        if running {
            ui.weak("Thickening…");
        }
    }

    /// Runs Thicken Walls on a worker for Preview, taking back a Preview
    /// shown.
    fn start_thicken(&mut self, ctx: &egui::Context) {
        self.cancel_thicken();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let min_wall = self.min_wall().unwrap_or(START_THICKNESS);
        let rows = mesh
            .vertex_groups()
            .iter()
            .map(|g| self.thicken.rows.get(&g.name).copied().unwrap_or_default())
            .collect();
        let values = forge_rebuild::thicken::Values {
            rows,
            ungrouped: self.settings.thicken_ungrouped.row(min_wall),
            meld: self.settings.thicken_meld,
        };
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
            let mut done = forge_rebuild::thicken::thicken(work, &values);
            if let (Some(s), Ok(t)) = (&scoped, &mut done) {
                t.edit = s.lift(&mesh, &t.edit);
            }
            let _ = send.send(done);
        });
        self.thicken.running = Some((receive, std::time::Instant::now()));
        ctx.request_repaint();
    }

    /// Takes back a Preview shown, and drops one running.
    fn cancel_thicken(&mut self) {
        self.thicken.running = None;
        if std::mem::take(&mut self.thicken.previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Takes a finished Preview: applied as one undo step.
    fn poll_thicken(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.thicken.running else {
            return;
        };
        let Ok(result) = running.try_recv() else {
            ctx.request_repaint_after(std::time::Duration::from_millis(200));
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.thicken.running = None;
        let done = match result {
            Ok(done) => done,
            Err(why) => {
                self.say(format!("Thicken Walls: {why}"), ctx);
                return;
            }
        };
        log::info!(
            "thicken: {} places moved, largest {:.3} mm, {} between kept surfaces, in {secs:.1} s",
            done.moved,
            done.largest,
            done.between_keeps
        );
        if done.moved == 0 {
            let text = if done.between_keeps > 0 {
                format!(
                    "Thicken Walls: Nothing To Move · {} Places Between Kept Surfaces Left Thin",
                    done.between_keeps
                )
            } else {
                "Thicken Walls: Every Wall Already Fits".to_owned()
            };
            self.say(text, ctx);
            return;
        }
        let history = &mut self.history;
        let edit = done.edit;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.thicken.previewing = true;
        }
        let mut text = format!(
            "Thicken Walls Preview: {} Places Moved, Up To {:.3} mm · {secs:.1} s · Apply Or Cancel",
            done.moved, done.largest
        );
        if done.between_keeps > 0 {
            text += &format!(" · {} Between Kept Surfaces Left Thin", done.between_keeps);
        }
        self.say(text, ctx);
    }

    /// Thicken Shell's table and buttons: see `thicken.rs`.
    fn shell_inputs(&mut self, ui: &mut Ui, ctx: &egui::Context) {
        use forge_rebuild::shell::Row;
        ui.label("Thicken Shell");
        let min_wall = self.min_wall().unwrap_or(START_THICKNESS);
        let names: Vec<String> = self.canvas.mesh().map_or_else(Vec::new, |m| {
            m.vertex_groups().iter().map(|g| g.name.clone()).collect()
        });
        let table_meld = self.settings.shell_meld;
        let mut ungrouped = self.settings.shell_thickness.unwrap_or(min_wall);
        let meld_cell = |ui: &mut Ui, meld: &mut Option<f64>| match *meld {
            Some(mut m) => {
                let mut clear = false;
                ui.horizontal(|ui| {
                    ui.add(number(&mut m).range(0.0..=1000.0).speed(0.0));
                    clear = ui
                        .small_button("×")
                        .on_hover_text("Use The Table's Meld")
                        .clicked();
                });
                *meld = (!clear).then_some(m);
            }
            None => {
                if ui
                    .small_button("Table")
                    .on_hover_text("Uses The Table's Meld · Click To Set This Row's Own")
                    .clicked()
                {
                    *meld = Some(table_meld);
                }
            }
        };
        ScrollArea::vertical()
            .max_height(200.0)
            .auto_shrink([false, true])
            .show(ui, |ui| {
                egui::Grid::new("shell_table")
                    .num_columns(4)
                    .spacing([6.0, 4.0])
                    .show(ui, |ui| {
                        for h in ["Group", "Use", "mm", "Meld"] {
                            ui.weak(h);
                        }
                        ui.end_row();
                        for name in &names {
                            let row = self.shell.rows.entry(name.clone()).or_insert(None);
                            ui.label(name);
                            let mut on = row.is_some();
                            if ui
                                .checkbox(&mut on, "")
                                .on_hover_text("This Group Sets Its Own Thickness")
                                .changed()
                            {
                                *row = on.then_some(Row {
                                    thickness: min_wall,
                                    meld: None,
                                });
                            }
                            match row {
                                Some(r) => {
                                    ui.add(
                                        number(&mut r.thickness).range(0.01..=1000.0).speed(0.0),
                                    );
                                    meld_cell(ui, &mut r.meld);
                                }
                                None => {
                                    ui.weak("—");
                                    ui.weak("—");
                                }
                            }
                            ui.end_row();
                        }
                        ui.label("Ungrouped");
                        ui.weak("");
                        ui.add(number(&mut ungrouped).range(0.01..=1000.0).speed(0.0))
                            .on_hover_text("Every Point In No Group Above");
                        ui.weak("Table");
                        ui.end_row();
                    });
            });
        let mut meld = table_meld;
        let mut inward = self.settings.shell_in;
        ui.horizontal(|ui| {
            ui.label("Side");
            ui.selectable_value(&mut inward, false, "Out")
                .on_hover_text("The New Surface Along The Normals");
            ui.selectable_value(&mut inward, true, "In")
                .on_hover_text("The New Surface Against The Normals");
            ui.label("Meld (mm)");
            ui.add(number(&mut meld).range(0.0..=1000.0).speed(0.0))
                .on_hover_text("Thicknesses Blend Over This Distance At Group Borders");
        });
        if Some(ungrouped) != self.settings.shell_thickness.or(Some(min_wall))
            || meld != table_meld
            || inward != self.settings.shell_in
        {
            self.settings.shell_thickness = Some(ungrouped);
            self.settings.shell_meld = meld;
            self.settings.shell_in = inward;
            self.settings.save(&self.paths.config);
        }
        let running = self.shell.running.is_some();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_shell(ctx);
            }
            if ui
                .add_enabled(self.shell.previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.shell.previewing = false;
                self.say("Thicken Shell Applied".into(), ctx);
            }
            if ui
                .add_enabled(self.shell.previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_shell();
            }
        });
        if running {
            ui.weak("Thickening…");
        }
    }

    /// Runs Thicken Shell on a worker for Preview, taking back a Preview
    /// shown.
    fn start_shell(&mut self, ctx: &egui::Context) {
        self.cancel_shell();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let min_wall = self.min_wall().unwrap_or(START_THICKNESS);
        let rows = mesh
            .vertex_groups()
            .iter()
            .map(|g| self.shell.rows.get(&g.name).copied().flatten())
            .collect();
        let values = forge_rebuild::shell::Values {
            rows,
            ungrouped: forge_rebuild::shell::Row {
                thickness: self.settings.shell_thickness.unwrap_or(min_wall),
                meld: None,
            },
            meld: self.settings.shell_meld,
            side: if self.settings.shell_in {
                forge_rebuild::shell::Side::In
            } else {
                forge_rebuild::shell::Side::Out
            },
        };
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
            let mut done = forge_rebuild::shell::shell(work, &values);
            if let (Some(s), Ok(sh)) = (&scoped, &mut done) {
                sh.edit = s.lift(&mesh, &sh.edit);
            }
            let _ = send.send(done);
        });
        self.shell.running = Some((receive, std::time::Instant::now()));
        ctx.request_repaint();
    }

    /// Takes back a Preview shown, and drops one running.
    fn cancel_shell(&mut self) {
        self.shell.running = None;
        if std::mem::take(&mut self.shell.previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Takes a finished Preview: applied as one undo step.
    fn poll_shell(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.shell.running else {
            return;
        };
        let Ok(result) = running.try_recv() else {
            ctx.request_repaint_after(std::time::Duration::from_millis(200));
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.shell.running = None;
        let done = match result {
            Ok(done) => done,
            Err(why) => {
                self.say(format!("Thicken Shell: {why}"), ctx);
                return;
            }
        };
        log::info!(
            "shell: {} rims, {} rim faces, {} points added, in {secs:.1} s",
            done.rims,
            done.rim_faces,
            done.edit.added_points.len()
        );
        let history = &mut self.history;
        let edit = done.edit;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.shell.previewing = true;
        }
        self.say(
            format!(
                "Thicken Shell Preview: {} {} · {secs:.1} s · Apply Or Cancel",
                done.rims,
                if done.rims == 1 { "Rim" } else { "Rims" }
            ),
            ctx,
        );
    }

    /// Applies a change of groups as one undo step; the file is unsaved.
    fn group_edit(&mut self, edit: Edit) {
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        self.canvas.edit_marks(|m| {
            history.apply(m, edit);
            true
        });
        self.files.saved = false;
    }

    /// Manual on a fault's card: the faces in its box (`bounds`, widened a
    /// little) become the selection, and Tweak is turned on; the view, the
    /// fault's dot and its card stay.
    fn manual_repair(&mut self, bounds: (forge_geom::DVec3, forge_geom::DVec3)) {
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let slack = forge_geom::DVec3::splat((bounds.1 - bounds.0).length() * 0.05 + 1e-6);
        let (lo, hi) = (bounds.0 - slack, bounds.1 + slack);
        let found: Vec<u32> = (0..mesh.face_count())
            .filter(|&f| mesh.is_live(f))
            .filter(|&f| {
                let c = mesh.face(f);
                let centre = c
                    .iter()
                    .map(|&v| {
                        let p = mesh.positions()[v as usize];
                        forge_geom::DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
                    })
                    .sum::<forge_geom::DVec3>()
                    / c.len() as f64;
                centre.cmpge(lo).all() && centre.cmple(hi).all()
            })
            .map(|f| f as u32)
            .collect();
        let flips = selection::change(
            mesh,
            &selection::Found::Faces(found),
            forge_mesh::selection::Mode::Set,
        );
        self.select_edit(flips);
        if self.canvas.select_tool() != Some(crate::select::SelectTool::Tweak) {
            self.canvas.toggle_select(crate::select::SelectTool::Tweak);
        }
    }

    /// Applies a change of selection, `flips`, as one undo step. The file
    /// stays as saved: a selection is not kept in it.
    /// Applies an object edit (Combine, Separate, Rename, active) as one
    /// undo step; the shape is unchanged.
    fn object_edit(&mut self, edit: forge_mesh::history::Edit) {
        let history = &mut self.history;
        if self.canvas.edit_visibility(|m| {
            history.apply(m, edit);
            true
        }) {
            self.files.saved = false;
        }
    }

    fn select_edit(&mut self, flips: selection::Flips) {
        if flips.is_empty() {
            return;
        }
        let history = &mut self.history;
        self.canvas.edit_marks(|m| {
            history.apply(m, flips.into_edit());
            true
        });
    }

    /// Inspect's values, typed; a change runs the checks again.
    fn inspect_inputs(&mut self, ui: &mut Ui) {
        let (wall, source) = (self.min_wall(), self.wall_source());
        let v = &mut self.settings.inspect;
        let before = *v;
        egui::Grid::new("inspect_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Small Components (%)");
                ui.add(number(&mut v.small_percent).range(0.0..=100.0).speed(0.0))
                    .on_hover_text("A Shell Under This Share Of The Total Area");
                ui.end_row();
                ui.label("Needle Ratio");
                ui.add(number(&mut v.needle_ratio).range(1.0..=10_000.0).speed(0.0))
                    .on_hover_text("Longest Edge Over Shortest");
                ui.end_row();
                ui.label("Non-Flat Tolerance (°)");
                ui.add(number(&mut v.non_flat_degrees).range(0.0..=90.0).speed(0.0))
                    .on_hover_text("How Far A Face Of Four Or More Corners May Bend");
                ui.end_row();
                ui.label("Minimum Wall (mm)");
                ui.label(match wall {
                    Some(w) => format!("{} · {source}", trimmed(w)),
                    None => "Not Set · Thin Faces Off".to_owned(),
                })
                .on_hover_text(
                    "Thin Faces Marks Thinner Walls · The Part's Profile, Else Edit: Preferences",
                );
                ui.end_row();
                ui.label("Shells");
                ui.label(
                    self.faults
                        .shells()
                        .map_or_else(String::new, |n| n.to_string()),
                );
                ui.end_row();
            });
        if *v != before {
            self.settings.save(&self.paths.config);
            self.inspect_again();
        }
    }

    /// Opens the step box on `step`, showing only its kinds.
    fn open_step(&mut self, step: Step) {
        self.fuse.split_only = false;
        self.fuse.step = Some(step);
        self.fuse.whole = false;
        self.fuse.loose = self.canvas.mesh().map_or(0, |m| m.loose_point_count());
        self.faults.show_only(Some(step.kinds().to_vec()));
        self.refresh_outlines();
    }

    /// Remove Small Components' values, typed: the share of area (the same
    /// as Inspect's, so the dots and the fix agree; a change runs the checks
    /// again) and Select All's size limit.
    fn small_inputs(&mut self, ui: &mut Ui) {
        self.limit_input(ui, Step::RemoveSmall);
        let before = self.settings.inspect.small_percent;
        ui.horizontal(|ui| {
            ui.label("Small Components (%)");
            ui.add(
                number(&mut self.settings.inspect.small_percent)
                    .range(0.0..=100.0)
                    .speed(0.0),
            )
            .on_hover_text("A Piece Under This Share Of The Total Area Goes");
        });
        if self.settings.inspect.small_percent != before {
            self.settings.save(&self.paths.config);
            self.inspect_again();
        }
    }

    /// Select All's size limit for `step`, typed.
    fn limit_input(&mut self, ui: &mut Ui, step: Step) {
        let mut limit = self.limit(step);
        ui.horizontal(|ui| {
            ui.label("Select All Up To (mm)");
            if ui
                .add(
                    number(&mut limit)
                        .range(0.0..=100_000.0)
                        .max_decimals(3)
                        .speed(0.0),
                )
                .on_hover_text("Larger Ones Are Reviewed One By One · Default 1 % Of The Model")
                .changed()
            {
                let index = Step::ALL.iter().position(|s| *s == step).unwrap_or(0);
                self.fuse.limits[index] = Some(limit);
            }
        });
    }

    /// Fill's kind, Flat or Faired, and its Max Hole Size, typed: Select
    /// All takes holes up to it.
    fn fill_inputs(&mut self, ui: &mut Ui) {
        let faired = self.settings.fill_faired;
        ui.horizontal(|ui| {
            ui.label("Fill");
            ui.selectable_value(&mut self.settings.fill_faired, false, "Flat")
                .on_hover_text("Triangles Over The Hole's Own Edge · No Point Added");
            ui.selectable_value(&mut self.settings.fill_faired, true, "Faired")
                .on_hover_text("Points Added And Blended Into The Surface Round The Hole");
        });
        if self.settings.fill_faired != faired {
            self.settings.save(&self.paths.config);
        }
        let before = self.settings.max_hole_size;
        ui.horizontal(|ui| {
            ui.label("Max Hole Size (mm)");
            ui.add(
                number(&mut self.settings.max_hole_size)
                    .range(0.0..=100_000.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text(
                "Select All Takes Holes Up To This · Larger Ones Are Reviewed One By One",
            );
        });
        if self.settings.max_hole_size != before {
            self.settings.save(&self.paths.config);
        }
    }

    /// Improve Triangles' Fold Distance and size limit, typed.
    fn improve_inputs(&mut self, ui: &mut Ui) {
        self.limit_input(ui, Step::Improve);
        let before = self.settings.fold_distance;
        ui.horizontal(|ui| {
            ui.label("Fold Distance (mm)");
            ui.add(
                number(&mut self.settings.fold_distance)
                    .range(0.0..=100.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text("The Surface Moves No Further Than This To Unfold A Fold");
        });
        let needle = self.settings.needle_distance;
        ui.horizontal(|ui| {
            ui.label("Needle Distance (mm)");
            ui.add(
                number(&mut self.settings.needle_distance)
                    .range(0.0..=100.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text(
                "A Needle's Short Edge Collapses Only Where The Surface Moves No Further",
            );
        });
        if self.settings.fold_distance != before || self.settings.needle_distance != needle {
            self.settings.save(&self.paths.config);
        }
    }

    /// Make Planar Faces' way, Split or Flatten, and its Planar Distance.
    fn planar_inputs(&mut self, ui: &mut Ui) {
        if self.fuse.split_only {
            ui.strong("Split Non-Planar Faces");
            ui.label(format!(
                "Non-flat angle above {}°",
                self.settings.inspect.non_flat_degrees
            ));
            ui.weak("Split bent faces into triangles without moving vertices.");
            return;
        }
        let (flatten, distance) = (self.settings.planar_flatten, self.settings.planar_distance);
        ui.horizontal(|ui| {
            ui.label("Make Planar");
            ui.selectable_value(&mut self.settings.planar_flatten, false, "Split")
                .on_hover_text("Bent Faces Cut Into Triangles · No Point Moves");
            ui.selectable_value(&mut self.settings.planar_flatten, true, "Flatten")
                .on_hover_text("Corners Moved Onto The Face's Plane · Faces Stay Whole");
        });
        ui.horizontal(|ui| {
            ui.label("Planar Distance (mm)");
            ui.add(
                number(&mut self.settings.planar_distance)
                    .range(0.0..=100.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text("Flatten Moves No Point Further Than This");
        });
        if self.settings.planar_flatten != flatten || self.settings.planar_distance != distance {
            self.settings.save(&self.paths.config);
        }
    }

    /// Fuse's Zip Distance, typed.
    fn zip_inputs(&mut self, ui: &mut Ui) {
        let before = self.settings.zip_distance;
        ui.horizontal(|ui| {
            ui.label("Zip Distance (mm)");
            ui.add(
                number(&mut self.settings.zip_distance)
                    .range(0.0..=100.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text("Cracks Narrower Than This Close · No Point Moves Further");
        });
        if self.settings.zip_distance != before {
            self.settings.save(&self.paths.config);
        }
    }

    /// Fuse's Degenerate Distance, typed.
    fn degenerate_inputs(&mut self, ui: &mut Ui) {
        let before = self.settings.degenerate_distance;
        ui.horizontal(|ui| {
            ui.label("Degenerate Distance (mm)");
            ui.add(
                number(&mut self.settings.degenerate_distance)
                    .range(0.0..=1.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text("Slivers Thinner Than This Clear · The Surface Moves Less Than This");
        });
        if self.settings.degenerate_distance != before {
            self.settings.save(&self.paths.config);
        }
    }

    /// Fuse's Weld Distance, typed.
    fn weld_inputs(&mut self, ui: &mut Ui) {
        let before = self.settings.weld_distance;
        ui.horizontal(|ui| {
            ui.label("Weld Distance (mm)");
            ui.add(
                number(&mut self.settings.weld_distance)
                    .range(0.0..=100.0)
                    .speed(0.0)
                    .max_decimals(6),
            )
            .on_hover_text("Points Closer Than This Join");
        });
        if self.settings.weld_distance != before {
            self.settings.save(&self.paths.config);
        }
    }

    /// The Fuse step box beside Operation Inputs, and what it asks for.
    /// Fuse's step box, beside Operation Inputs (`inputs`, its rectangle
    /// this frame), so it never covers it however wide it grows.
    fn fuse_box(&mut self, ctx: &egui::Context, inputs: egui::Rect) {
        let (corner, pivot) = match self.settings.panel_side {
            PanelSide::Right => (
                inputs.left_bottom() - Vec2::new(8.0, 0.0),
                egui::Align2::RIGHT_BOTTOM,
            ),
            PanelSide::Left => (
                inputs.right_bottom() + Vec2::new(8.0, 0.0),
                egui::Align2::LEFT_BOTTOM,
            ),
        };
        let counts = self
            .fuse
            .step
            .filter(|s| s.limited())
            .map(|s| self.faults.split_counts(s.kinds(), self.limit(s)));
        let Some(action) = self.fuse.step_box(ctx, corner, pivot, &self.faults, counts) else {
            return;
        };
        let Some(step) = self.fuse.step else { return };
        if self.resolving.is_some() && action != FuseAction::Close {
            self.say("Resolving Self-Intersections…".into(), ctx);
            return;
        }
        match action {
            FuseAction::SelectAll if step.limited() => {
                let n = self.faults.select_up_to(step.kinds(), self.limit(step));
                self.fuse.whole = false;
                self.say(
                    format!("{n} Selected, Up To {:.2} mm", self.limit(step)),
                    ctx,
                );
            }
            FuseAction::SelectAll => {
                self.faults.select_kinds(step.kinds());
                self.fuse.whole = true;
            }
            FuseAction::Review => {
                self.faults.start_review(step.kinds(), self.limit(step));
            }
            FuseAction::Fix if step == Step::Resolve => {
                let regions = (!self.fuse.whole).then(|| self.faults.selected_regions());
                self.start_resolve(regions, ResolveMarks::Selected, ctx);
                self.fuse.whole = false;
            }
            FuseAction::Fix => {
                let regions = (!self.fuse.whole).then(|| self.faults.selected_regions());
                if self.run_fix(step, regions, ctx) {
                    self.faults.mark_selected_fixed();
                }
                self.fuse.whole = false;
            }
            FuseAction::Next => {
                // The next step built that has faults.
                let next = step
                    .after()
                    .find(|s| self.faults.count_kinds(s.kinds()) > 0);
                match next {
                    Some(next) => self.open_step(next),
                    None => {
                        self.choose(None, ctx);
                        self.say(
                            "No Further Fix Built Has Faults · More Fixes Come Later".into(),
                            ctx,
                        );
                    }
                }
            }
            FuseAction::Close => self.choose(None, ctx),
        }
    }

    /// Starts Resolve Self-Intersections on a worker, inside `regions`
    /// (the whole mesh with `None`); `marks` says what to mark fixed when
    /// it lands.
    fn start_resolve(
        &mut self,
        regions: Option<Vec<(forge_geom::DVec3, forge_geom::DVec3)>>,
        marks: ResolveMarks,
        ctx: &egui::Context,
    ) {
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let size = (mesh.vertex_count(), mesh.face_count());
        let record = self.repair_record(Step::Resolve, regions.is_some());
        let mesh = mesh.clone();
        let (weld, degenerate) = (
            self.settings.weld_distance,
            self.settings.degenerate_distance,
        );
        let (send, receive) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
            let mut done =
                forge_repair::resolve::resolve(work, regions.as_deref(), weld, degenerate);
            if let (Some(s), Ok(r)) = (&scoped, &mut done) {
                r.edit = s.lift(&mesh, &r.edit);
            }
            let _ = send.send(done);
        });
        self.resolving = Some(Resolving {
            record,
            result: receive,
            size,
            marks,
            started: std::time::Instant::now(),
        });
        self.say("Resolving Self-Intersections…".into(), ctx);
    }

    /// Takes a finished Resolve: applied as one undo step, unless the mesh
    /// changed meanwhile.
    fn poll_resolve(&mut self, ctx: &egui::Context) {
        let Some(running) = &self.resolving else {
            return;
        };
        let Ok(result) = running.result.try_recv() else {
            ctx.request_repaint_after(std::time::Duration::from_millis(200));
            return;
        };
        let Some(running) = self.resolving.take() else {
            return;
        };
        let still = self
            .canvas
            .mesh()
            .is_some_and(|m| (m.vertex_count(), m.face_count()) == running.size);
        if !still {
            self.say(
                "Resolve: The Mesh Changed Meanwhile · Run It Again".into(),
                ctx,
            );
            return;
        }
        let done = match result {
            Ok(done) => done,
            Err(reason) => {
                self.say(format!("Resolve Self-Intersections: {reason}"), ctx);
                return;
            }
        };
        log::info!(
            "fuse: Resolve Self-Intersections in {} ms: {} pairs, {} faces removed, {} rounds, {} left, {} groups skipped",
            running.started.elapsed().as_millis(),
            done.pairs,
            done.removed,
            done.rounds,
            done.left,
            done.groups_skipped
        );
        let edit = done.edit;
        let history = &mut self.history;
        let changed = self.canvas.edit_mesh(|m| {
            let empty = edit.is_empty();
            history.apply(m, edit);
            !empty
        });
        let mut text = if changed {
            self.routines.record(history, running.record);
            self.mesh_edited();
            match running.marks {
                ResolveMarks::Selected => self.faults.mark_selected_fixed(),
                ResolveMarks::One(kind, bounds) => self.faults.mark_fixed((kind, bounds)),
            }
            format!(
                "Resolve: {} Crossings Cut, {} Faces Removed",
                done.pairs, done.removed
            )
        } else {
            "Resolve Self-Intersections: Nothing To Change".to_owned()
        };
        let cannot = done.groups_skipped + usize::from(done.left > 0);
        if cannot > 0 {
            text += &format!(" · {cannot} Left: They Cannot Come Out Whole");
        }
        if done.groups_left > 0 {
            text += &format!(" · {} Not All Selected", done.groups_left);
        }
        self.say(text, ctx);
    }

    fn repair_record(&self, step: Step, selected: bool) -> Recorded {
        let limit = (selected && step.limited()).then(|| self.limit(step));
        Recorded::capture(step, &self.settings, self.fuse.split_only, selected, limit)
    }

    /// Fixes with `step` inside `regions` (the whole mesh with `None`).
    /// Returns whether the mesh changed.
    fn run_fix(
        &mut self,
        step: Step,
        regions: Option<Vec<(forge_geom::DVec3, forge_geom::DVec3)>>,
        ctx: &egui::Context,
    ) -> bool {
        if step == Step::Resolve {
            // Runs on a worker; marks nothing here.
            self.start_resolve(regions, ResolveMarks::Selected, ctx);
            return false;
        }
        let Some(orig) = self.canvas.mesh() else {
            return false;
        };
        if matches!(step, Step::Planar | Step::Improve) {
            let obj = orig.active_object();
            if orig.object_locked(obj)
                || !orig.object_visible(obj)
                || !(0..orig.face_count()).any(|f| orig.is_live(f) && orig.object_of(f) == obj)
            {
                self.say("Choose A Visible Unlocked Object With Faces".into(), ctx);
                return false;
            }
        }
        // Scope to the active object (§2 item 26): the step runs on it alone
        // and its edit is lifted back; the whole mesh when nothing to scope.
        let scoped =
            forge_mesh::scope::scope_target(orig).and_then(|o| forge_mesh::scope::extract(orig, o));
        let mesh: &RawMesh = scoped.as_ref().map_or(orig, |s| s.mesh());
        let started = std::time::Instant::now();
        // Holes Fill could not close, slivers Degenerate skipped, joins Zip
        // left, pieces Orient left, or folds Improve Triangles left.
        let mut left = 0;
        // Fill only: rim faces opened, fills still folding, points added.
        let (mut opened, mut folded, mut points) = (0, 0, 0);
        // Zip only: T-vertices split, points joined.
        let (mut split_faces, mut joined) = (0, 0);
        // Orient only: faces turned, pieces found inside out.
        let (mut turned_faces, mut inside_out) = (0, 0);
        // Improve Triangles only: edges turned, points moved, needles
        // collapsed and left.
        let (mut turned, mut moved_points, mut collapsed, mut needles_left) = (0, 0, 0, 0);
        let edit = match step {
            Step::Weld => {
                forge_repair::weld::weld(mesh, self.settings.weld_distance, regions.as_deref())
            }
            Step::RemoveSmall => forge_repair::components::remove_small(
                mesh,
                self.settings.inspect.small_percent,
                regions.as_deref(),
            ),
            Step::Split => forge_repair::split::split(
                mesh,
                self.settings.inspect.small_percent,
                regions.as_deref(),
            ),
            Step::Degenerate => {
                let (edit, skipped) = forge_repair::degenerate::degenerate(
                    mesh,
                    self.settings.degenerate_distance,
                    regions.as_deref(),
                );
                left = skipped;
                edit
            }
            Step::Zip => {
                let zipped =
                    forge_repair::zip::zip(mesh, self.settings.zip_distance, regions.as_deref());
                (left, split_faces, joined) = (zipped.skipped, zipped.split, zipped.joined);
                zipped.edit
            }
            Step::Fill => {
                let filled =
                    forge_repair::fill::fill(mesh, regions.as_deref(), self.settings.fill_faired);
                (left, opened, folded, points) =
                    (filled.left, filled.opened, filled.folded, filled.points);
                filled.edit
            }
            Step::Orient => {
                let oriented = forge_repair::orient::orient(mesh, regions.as_deref());
                (left, turned_faces, inside_out) =
                    (oriented.left, oriented.turned, oriented.inside_out);
                oriented.edit
            }
            Step::Planar => {
                let mode = if !self.fuse.split_only && self.settings.planar_flatten {
                    forge_repair::planar::Mode::Flatten
                } else {
                    forge_repair::planar::Mode::Split
                };
                let planar = forge_repair::planar::make_planar(
                    mesh,
                    mode,
                    self.settings.planar_distance,
                    self.settings.inspect.non_flat_degrees,
                    regions.as_deref(),
                );
                (left, split_faces, moved_points) = (planar.left, planar.split, planar.moved);
                planar.edit
            }
            Step::Resolve => return false,
            Step::Improve => {
                let limits = forge_repair::improve::Limits {
                    fold: self.settings.fold_distance,
                    needle: self.settings.needle_distance,
                    ratio: self.settings.inspect.needle_ratio,
                };
                let improved = forge_repair::improve::improve(mesh, limits, regions.as_deref());
                (left, turned, moved_points) = (improved.left, improved.turned, improved.moved);
                (collapsed, needles_left) = (improved.collapsed, improved.needles_left);
                improved.edit
            }
        };
        let edit = match &scoped {
            Some(s) => s.lift(orig, &edit),
            None => edit,
        };
        let (moved, removed, added) =
            (edit.moved.len(), edit.removed.len(), edit.added_faces.len());
        log::info!(
            "fuse: {} in {} ms: {moved} points moved, {removed} faces removed, {added} added",
            step.name(),
            started.elapsed().as_millis()
        );
        let history = &mut self.history;
        let changed = self.canvas.edit_mesh(|m| {
            let empty = edit.is_empty();
            history.apply(m, edit);
            !empty
        });
        if changed {
            let record = self.repair_record(step, regions.is_some());
            self.routines.record(&self.history, record);
        }
        let text = if changed && step == Step::Fill {
            self.mesh_edited();
            let mut text = format!("Fill: {added} Faces Added");
            if points > 0 {
                text += &format!(", {points} Points Added");
            }
            if opened > 0 {
                text += &format!(", {opened} Rim Faces Opened");
            }
            text
        } else if changed && step == Step::Zip {
            self.mesh_edited();
            format!("Zip: {split_faces} T-Vertices Split, {joined} Points Joined")
        } else if changed && step == Step::Orient {
            self.mesh_edited();
            format!("Orient: {turned_faces} Faces Turned, {inside_out} Pieces Were Inside Out")
        } else if changed && step == Step::Planar {
            self.mesh_edited();
            if split_faces > 0 {
                format!("Make Planar Faces: {split_faces} Faces Split")
            } else {
                format!("Make Planar Faces: {moved_points} Points Moved")
            }
        } else if changed && step == Step::Improve {
            self.mesh_edited();
            format!(
                "Improve Triangles: {turned} Edges Turned, {moved_points} Points Moved, \
                 {collapsed} Needles Collapsed"
            )
        } else if changed && step == Step::Degenerate {
            // Faces split by one pass can be split again by the next, so
            // more may be added than removed.
            self.mesh_edited();
            format!("Degenerate: {removed} Faces Replaced By {added}")
        } else if changed {
            self.mesh_edited();
            format!(
                "{}: {} Faces Removed, {added} Rebuilt",
                step.name(),
                removed - added
            )
        } else {
            format!("{}: Nothing To Change", step.name())
        };
        let text = if left > 0 && step == Step::Degenerate {
            format!("{text} · {left} Slivers Left: Fixing Them Would Break The Mesh")
        } else if left > 0 && step == Step::Zip {
            format!("{text} · {left} Joins Left: They Would Break The Mesh")
        } else if left > 0 && step == Step::Orient {
            format!("{text} · {left} Pieces Left: Their Faces Cannot All Agree")
        } else if left > 0 && step == Step::Planar {
            format!("{text} · {left} Faces Left Bent: Beyond The Planar Distance")
        } else if (left > 0 || needles_left > 0) && step == Step::Improve {
            format!("{text} · {left} Folds, {needles_left} Needles Left: Beyond The Distances")
        } else if left > 0 {
            format!("{text} · {left} Holes Left Open: Too Long Or No Fill Fits")
        } else {
            text
        };
        let text = if folded > 0 {
            format!("{text} · {folded} Fills Still Fold: Rim Could Not Open")
        } else {
            text
        };
        self.say(text, ctx);
        changed
    }

    /// The details card's Fix: the fault of `kind` in `bounds` alone, with
    /// its step (opened if another is); the card goes on to the next.
    fn fix_one(
        &mut self,
        kind: Kind,
        bounds: (forge_geom::DVec3, forge_geom::DVec3),
        ctx: &egui::Context,
    ) {
        let Some(step) = Step::for_kind(kind) else {
            return;
        };
        if self.fuse.step != Some(step) {
            self.fuse.split_only = false;
            self.fuse.step = Some(step);
            self.fuse.whole = false;
        }
        if step == Step::Resolve {
            if self.resolving.is_none() {
                self.start_resolve(Some(vec![bounds]), ResolveMarks::One(kind, bounds), ctx);
            }
            self.faults.next_card();
            return;
        }
        if self.run_fix(step, Some(vec![bounds]), ctx) {
            self.faults.mark_fixed((kind, bounds));
        }
        self.faults.next_card();
    }

    /// `step`'s size limit, mm: as typed, or 1 % of the model's size;
    /// for Fill, the Max Hole Size.
    fn limit(&self, step: Step) -> f64 {
        if step == Step::Fill {
            return self.settings.max_hole_size;
        }
        let index = Step::ALL.iter().position(|s| *s == step).unwrap_or(0);
        self.fuse.limits[index].unwrap_or_else(|| {
            self.canvas
                .mesh()
                .and_then(|m| m.bounds())
                .map_or(1.0, |(lo, hi)| {
                    let d = |i: usize| f64::from(hi[i]) - f64::from(lo[i]);
                    0.01 * (d(0) * d(0) + d(1) * d(1) + d(2) * d(2)).sqrt()
                })
        })
    }

    /// Closes Fuse and makes every kind of dot live again.
    fn close_fuse(&mut self) {
        self.fuse.split_only = false;
        self.fuse.step = None;
        self.fuse.whole = false;
    }

    /// The fault key's choice: one kind shown, its fix opened where it is
    /// built (Weld, Degenerate, Remove Small Components, Split, Zip, Fill,
    /// Orient and Improve Triangles so far), a warning where an earlier fix still has faults; or every fault
    /// again with `None`, Fuse closed.
    fn choose(&mut self, kind: Option<Kind>, ctx: &egui::Context) {
        self.faults.show_only(kind.map(|k| vec![k]));
        self.refresh_outlines();
        let Some(kind) = kind else {
            self.close_fuse();
            return;
        };
        let warning = self.faults.earlier(kind);
        if kind == Kind::ThinFaces {
            self.close_fuse();
            self.thicken.open = true;
        }
        match Step::for_kind(kind) {
            Some(step) => {
                self.fuse.split_only = false;
                self.fuse.step = Some(step);
                self.fuse.whole = false;
                self.fuse.loose = self.canvas.mesh().map_or(0, |m| m.loose_point_count());
            }
            None => self.close_fuse(),
        }
        let text = match warning {
            Some((n, fix)) => format!("{fix} First: {n} Faults Left Before These"),
            None if self.fuse.open() || kind == Kind::ThinFaces => {
                format!("{}: Fix With {}", kind.name(), kind.fix())
            }
            None => format!("{}: No Fix Yet ({})", kind.name(), kind.fix()),
        };
        self.say(text, ctx);
    }

    /// After an edit, undo or redo: the file is unsaved, the outlines go,
    /// the checks run again.
    /// Export Canvas Image's window (SD-MF-007, notes §4.17): size,
    /// background, overlays and JPG quality, then the save dialog.
    fn image_window(&mut self, ctx: &egui::Context) {
        if let Some(r) = &self.image_writing
            && let Ok(done) = r.try_recv()
        {
            self.image_writing = None;
            self.say(
                done.unwrap_or_else(|why| format!("Export Canvas Image: {why}")),
                ctx,
            );
        }
        if !self.image_open {
            return;
        }
        let mut open = true;
        let before = self.settings.image;
        let mut export = false;
        egui::Window::new("Export Canvas Image")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                let v = &mut self.settings.image;
                egui::Grid::new("image_values")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Size");
                        ui.horizontal(|ui| {
                            for (i, name) in ["Canvas", "2×", "4×", "Custom"].iter().enumerate() {
                                ui.selectable_value(&mut v.size, i as u8, *name);
                            }
                        });
                        ui.end_row();
                        if v.size == 3 {
                            ui.label("Width × Height (px)");
                            ui.horizontal(|ui| {
                                ui.add(number(&mut v.width).range(1..=65535).speed(0.0));
                                ui.label("×");
                                ui.add(number(&mut v.height).range(1..=65535).speed(0.0));
                            });
                            ui.end_row();
                        }
                        ui.label("Background");
                        ui.horizontal(|ui| {
                            for (i, name) in
                                ["As On Canvas", "White", "Transparent"].iter().enumerate()
                            {
                                let r = ui.selectable_value(&mut v.background, i as u8, *name);
                                if i == 2 {
                                    r.on_hover_text("PNG Only");
                                }
                            }
                        });
                        ui.end_row();
                        ui.label("Overlays");
                        ui.checkbox(&mut v.overlays, "")
                            .on_hover_text("The Selection And Fault Lines");
                        ui.end_row();
                        ui.label("JPG Quality");
                        ui.add(number(&mut v.quality).range(1..=100).speed(0.0));
                        ui.end_row();
                    });
                let busy = self.image_writing.is_some();
                if ui
                    .add_enabled(!busy, Button::new("Export…"))
                    .on_hover_text("Choose PNG Or JPG In The Save Dialog")
                    .clicked()
                {
                    export = true;
                }
                if busy {
                    ui.weak("Writing…");
                }
            });
        if self.settings.image != before {
            self.settings.save(&self.paths.config);
        }
        if export {
            self.files.pick_image(ctx);
        }
        self.image_open = open;
    }

    /// Renders the canvas image and writes it to `path` on a worker.
    fn export_image(&mut self, path: std::path::PathBuf, jpg: bool, ctx: &egui::Context) {
        use forge_render::export::{ImageFormat, encode};
        let v = self.settings.image;
        let (rgba, w, h) = match self
            .canvas
            .export_image(v.size(), v.background(jpg), v.overlays)
        {
            Ok(image) => image,
            Err(why) => {
                self.say(format!("Export Canvas Image: {why}"), ctx);
                return;
            }
        };
        let format = if jpg {
            ImageFormat::Jpg(v.quality)
        } else {
            ImageFormat::Png
        };
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let result = encode(&rgba, w, h, format).and_then(|bytes| {
                let tmp = path.with_extension("part");
                std::fs::write(&tmp, &bytes)
                    .and_then(|()| std::fs::rename(&tmp, &path))
                    .map_err(|e| e.to_string())
            });
            let _ = send.send(
                result
                    .map(|()| format!("Canvas Image Exported: {w} × {h} px · {}", path.display())),
            );
            ctx2.request_repaint();
        });
        self.image_writing = Some(receive);
    }

    /// Align's choices (M02; a fast tool): the turn (Face To Plane with its
    /// direction, Principal Axes, Axes Only) and the Place; Preview, then
    /// each change redoes it, one undo step; Apply keeps it, Cancel takes
    /// it back.
    fn align_inputs(&mut self, ui: &mut Ui) {
        use crate::settings::AlignSettings;
        let before = self.settings.align;
        let v = &mut self.settings.align;
        ui.label("Align");
        egui::Grid::new("align_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Turn");
                ui.horizontal(|ui| {
                    for (i, name) in ["Face To Plane", "Principal Axes", "Axes Only"]
                        .iter()
                        .enumerate()
                    {
                        ui.selectable_value(&mut v.way, i as u8, *name);
                    }
                });
                ui.end_row();
                if v.way == 0 {
                    ui.label("Selected Faces Point");
                    ui.horizontal(|ui| {
                        for (i, (name, _)) in AlignSettings::DIRECTIONS.iter().enumerate() {
                            ui.selectable_value(&mut v.direction, i as u8, *name);
                        }
                    });
                    ui.end_row();
                }
                ui.label("Place");
                ui.horizontal(|ui| {
                    for (i, name) in ["Where It Is", "Centre At Origin", "On The Plate"]
                        .iter()
                        .enumerate()
                    {
                        ui.selectable_value(&mut v.place, i as u8, *name);
                    }
                });
                ui.end_row();
            });
        let changed = self.settings.align != before;
        if changed {
            self.settings.save(&self.paths.config);
        }
        ui.weak("The Whole Mesh, Every Point · Principal Axes: Longest On X");
        if changed && self.align_preview.is_some() {
            self.preview_align(ui.ctx());
        }
        let previewing = self.align_preview.is_some();
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(self.canvas.mesh().is_some(), Button::new("Preview"))
                .clicked()
            {
                self.preview_align(&ctx);
            }
            if ui.add_enabled(previewing, Button::new("Apply")).clicked() {
                self.align_preview = None;
                self.say("Align Applied".into(), &ctx);
            }
            if ui.add_enabled(previewing, Button::new("Cancel")).clicked() {
                self.take_back_align();
            }
        });
    }

    /// Redoes Align's preview: the last taken back (if nothing was done
    /// since), the new one applied.
    fn preview_align(&mut self, ctx: &egui::Context) {
        self.take_back_align();
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let (turn, place) = self.settings.align.values();
        // The active object alone (§2 item 26).
        let scoped =
            forge_mesh::scope::scope_target(mesh).and_then(|o| forge_mesh::scope::extract(mesh, o));
        let aligned = match &scoped {
            Some(s) => forge_mesh::align::align(s.mesh(), turn, place).map(|e| s.lift(mesh, &e)),
            None => forge_mesh::align::align(mesh, turn, place),
        };
        let edit = match aligned {
            Ok(edit) => edit,
            Err(why) => {
                self.say(format!("Align: {why}"), ctx);
                return;
            }
        };
        if edit.is_empty() {
            self.say("Align: Already In Place".into(), ctx);
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.align_preview = Some(self.history.changes());
            self.say("Align Preview · Apply Or Cancel".into(), ctx);
        }
    }

    /// Takes back Align's preview, if it is still the last step.
    fn take_back_align(&mut self) {
        let Some(changes) = self.align_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Decimate's values (M12): the target (a percentage or a count of
    /// triangles), the Feature Angle, Keep Boundary; Preview, Apply,
    /// Cancel.
    fn select_by_condition_inputs(&mut self, ui: &mut Ui) {
        use crate::settings::Condition;
        let before = self.settings.select_by_condition;
        let v = &mut self.settings.select_by_condition;
        ui.label("Select by Condition");
        egui::Grid::new("select_by_condition_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Condition");
                egui::ComboBox::from_id_salt("sbc_condition")
                    .selected_text(match v.condition {
                        Condition::Sharp => "Sharp Edges",
                        Condition::EdgeLength => "Edge Length",
                        Condition::Borders => "Borders",
                        Condition::SelfIntersecting => "Self-Intersecting Faces",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut v.condition, Condition::Sharp, "Sharp Edges");
                        ui.selectable_value(&mut v.condition, Condition::EdgeLength, "Edge Length");
                        ui.selectable_value(&mut v.condition, Condition::Borders, "Borders");
                        ui.selectable_value(
                            &mut v.condition,
                            Condition::SelfIntersecting,
                            "Self-Intersecting Faces",
                        );
                    });
                ui.end_row();
                match v.condition {
                    Condition::Sharp => {
                        ui.label("Angle (°)");
                        ui.add(number(&mut v.angle).range(0.0..=180.0).speed(0.0))
                            .on_hover_text("Edges Whose Faces Meet At This Or More");
                        ui.end_row();
                    }
                    Condition::EdgeLength => {
                        ui.label("Edges");
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut v.longer, false, "Shorter Than");
                            ui.selectable_value(&mut v.longer, true, "Longer Than");
                        });
                        ui.end_row();
                        ui.label("Length (mm)");
                        ui.add(number(&mut v.length).range(0.0..=1_000_000.0).speed(0.0));
                        ui.end_row();
                    }
                    Condition::Borders | Condition::SelfIntersecting => {}
                }
            });
        if self.settings.select_by_condition != before {
            self.settings.save(&self.paths.config);
        }
        ui.weak(match self.settings.select_by_condition.condition {
            Condition::Sharp | Condition::EdgeLength => "Selects Edges",
            Condition::Borders => "Selects Open Border Edges",
            Condition::SelfIntersecting => "Selects Faces That Cross Another",
        });
        let ctx = ui.ctx().clone();
        if ui
            .add_enabled(self.canvas.mesh().is_some(), Button::new("Select"))
            .clicked()
        {
            self.apply_select_by_condition(&ctx);
        }
    }

    fn apply_select_by_condition(&mut self, ctx: &egui::Context) {
        use crate::settings::Condition;
        let v = self.settings.select_by_condition;
        let result = self.canvas.mesh().map(|m| {
            let (found, kind) = match v.condition {
                Condition::Sharp => (
                    selection::Found::Edges(forge_mesh::select_ops::sharp_edges(m, v.angle)),
                    selection::Kind::Edges,
                ),
                Condition::EdgeLength => (
                    selection::Found::Edges(forge_mesh::select_ops::edges_by_length(
                        m, v.longer, v.length,
                    )),
                    selection::Kind::Edges,
                ),
                Condition::Borders => (
                    selection::Found::Edges(forge_mesh::select_ops::border_edges(m)),
                    selection::Kind::Edges,
                ),
                Condition::SelfIntersecting => (
                    selection::Found::Faces(forge_repair::inspect::self_intersecting_faces(m)),
                    selection::Kind::Faces,
                ),
            };
            let n = match &found {
                selection::Found::Edges(e) => e.len(),
                selection::Found::Faces(f) => f.len(),
                selection::Found::Points(p) => p.len(),
            };
            (selection::change(m, &found, selection::Mode::Set), kind, n)
        });
        let Some((flips, kind, n)) = result else {
            return;
        };
        self.canvas.set_select_kind(kind);
        self.select_edit(flips);
        let what = if kind == selection::Kind::Faces {
            "Faces"
        } else {
            "Edges"
        };
        self.say(format!("{n} {what} Selected"), ctx);
    }

    fn apply_session_edit(&mut self, edit: Edit) {
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        self.canvas.edit_marks(|mesh| {
            history.apply(mesh, edit);
            true
        });
    }

    fn brush_inputs(&mut self, ui: &mut Ui) {
        use forge_field::density::Mode;
        ui.label("Brush");
        let v = &mut self.settings.brush;
        let before = *v;
        egui::Grid::new("density_controls")
            .num_columns(2)
            .spacing([12., 6.])
            .show(ui, |ui| {
                ui.label("Size (mm)");
                ui.add(number(&mut v.diameter).range(0.001..=1_000_000.).speed(0.))
                    .on_hover_text("Brush Diameter");
                ui.end_row();
                ui.label("Strength (%)");
                ui.add(number(&mut v.strength).range(0.0..=100.).speed(0.));
                ui.end_row();
            });
        if *v != before {
            self.settings.save(&self.paths.config);
        }
        ui.horizontal_wrapped(|ui| {
            let mode = &mut self.canvas.brush.mode;
            ui.selectable_value(mode, Mode::Finer, "Finer");
            ui.selectable_value(mode, Mode::Coarser, "Coarser");
            ui.selectable_value(mode, Mode::Erase, "Erase");
        });
        ui.weak("Red · Finer    Blue · Coarser");
        ui.weak("Green · Original Density");
        ui.weak("Paint is kept for this session only.");
        if !self.canvas.full_display() {
            ui.weak("Density colours require full display.");
        }
        let Some(mesh) = self.canvas.mesh() else {
            ui.weak("Open a Mesh");
            return;
        };
        let obj = mesh.active_object();
        if !mesh.object_visible(obj) {
            ui.weak("Object Hidden");
            return;
        }
        if mesh.object_locked(obj) {
            ui.weak("Object Locked");
            return;
        }
        if self.canvas.brush.failed {
            ui.label("Surface Scan Failed");
            return;
        }
        let Some(surface) = &self.canvas.brush.surface else {
            ui.label("Preparing Surface…");
            return;
        };
        if ui
            .button("Reset Density")
            .on_hover_text("Clear the Active Object’s Painted Density")
            .clicked()
        {
            let edit = surface.reset(mesh);
            self.apply_session_edit(edit);
            ui.ctx().request_repaint();
        }
    }

    fn feature_inputs(&mut self, ui: &mut Ui) {
        ui.label("Features");
        let before = self.settings.features;
        let v = &mut self.settings.features;
        egui::Grid::new("feature_inputs")
            .num_columns(2)
            .spacing([12., 6.])
            .show(ui, |ui| {
                ui.label("Angle (°)");
                ui.add(number(&mut v.angle).range(0.0..=180.).speed(0.0))
                    .on_hover_text("0 Turns Off Angle Detection");
                ui.end_row();
                ui.label("Keep Groups");
                ui.checkbox(&mut v.keep_groups, "");
                ui.end_row();
                ui.label("Smooth Groups (°)");
                ui.add_enabled(
                    v.keep_groups,
                    number(&mut v.smooth_groups).range(0.0..=180.).speed(0.0),
                );
                ui.end_row();
            });
        if *v != before {
            self.settings.save(&self.paths.config);
        }
        let Some(mesh) = self.canvas.mesh() else {
            ui.weak("Open a Mesh");
            return;
        };
        let obj = mesh.active_object();
        if !mesh.object_visible(obj) {
            ui.weak("Object Hidden");
            return;
        }
        if self.features.pending() {
            ui.label("Finding Edges…");
        } else if self.features.failed {
            ui.label("Feature Scan Failed");
        } else {
            let [folds, tags, groups] = self.features.counts;
            ui.label(format!("{} Feature Edges", folds + tags + groups));
            ui.weak(format!("Blue · Angle {folds}"));
            ui.weak(format!("Pink · Tagged {tags}"));
            if self.settings.features.keep_groups {
                ui.weak(format!("Green · Groups {groups}"));
            }
        }
        if mesh.object_locked(obj) {
            ui.weak("Object Locked");
            return;
        }
        if self.canvas.select_kind() != selection::Kind::Edges
            || self.canvas.select_tool().is_none()
        {
            if ui.button("Select Edges").clicked() {
                self.run(Command::SelectKind(selection::Kind::Edges));
            }
            return;
        }
        let selected = !mesh.selected_edges().is_empty();
        let mark = ui
            .horizontal(|ui| {
                if ui.add_enabled(selected, Button::new("Tag")).clicked() {
                    Some(true)
                } else if ui
                    .add_enabled(selected, Button::new("Untag"))
                    .on_hover_text("Remove Manual Tags Only")
                    .clicked()
                {
                    Some(false)
                } else {
                    None
                }
            })
            .inner;
        if let Some(mark) = mark {
            let edit = forge_field::features::tag_selected(mesh, mark);
            if edit.is_empty() {
                self.say("No Tags Changed".into(), ui.ctx());
                return;
            }
            let history = &mut self.history;
            self.canvas.edit_marks(|m| {
                history.apply(m, edit);
                true
            });
            ui.ctx().request_repaint();
        }
    }

    fn decimate_inputs(&mut self, ui: &mut Ui) {
        let before = self.settings.decimate;
        let v = &mut self.settings.decimate;
        ui.label("Decimate");
        egui::Grid::new("decimate_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Target");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut v.by_count, false, "Percent");
                    ui.selectable_value(&mut v.by_count, true, "Triangles");
                });
                ui.end_row();
                if v.by_count {
                    ui.label("Triangles");
                    ui.add(number(&mut v.count).range(4..=100_000_000).speed(0.0))
                        .on_hover_text("Triangles Left In The Scope");
                } else {
                    ui.label("Percent");
                    ui.add(number(&mut v.percent).range(0.1..=100.0).speed(0.0))
                        .on_hover_text("Of The Triangles In The Scope");
                }
                ui.end_row();
                ui.label("Feature Angle (°)");
                ui.add(number(&mut v.feature_angle).range(0.0..=180.0).speed(0.0))
                    .on_hover_text("Edges Sharper Than This Are Held");
                ui.end_row();
                ui.label("Keep Boundary");
                ui.checkbox(&mut v.keep_boundary, "")
                    .on_hover_text("Open Edges Are Held");
                ui.end_row();
            });
        if self.settings.decimate != before {
            self.settings.save(&self.paths.config);
        }
        let scope = self
            .canvas
            .mesh()
            .is_some_and(|m| !forge_mesh::selection::moving_points(m).is_empty());
        ui.weak(if scope {
            "The Selection Only · Locked Groups Stay Put"
        } else {
            "The Whole Mesh · Locked Groups Stay Put"
        });
        let (running, previewing) = (self.decimate_running.is_some(), self.decimate_previewing);
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_decimate(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.decimate_previewing = false;
                self.say("Decimate Applied".into(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_decimate();
            }
        });
        if running {
            ui.weak("Decimating…");
        }
    }

    /// Runs Decimate on a worker for Preview, taking back a Preview shown.
    fn start_decimate(&mut self, ctx: &egui::Context) {
        self.cancel_decimate();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let s = self.settings.decimate;
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): decimate it alone, lift back.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |sc| sc.mesh());
            // The target: a count, or a share of the triangles in scope
            // (worked out by a first pass that keeps everything).
            let target = if s.by_count {
                s.count
            } else {
                let all = forge_remesh::decimate::decimate(
                    work,
                    &forge_remesh::decimate::Values {
                        target: usize::MAX,
                        feature_angle: s.feature_angle,
                        keep_boundary: s.keep_boundary,
                    },
                )
                .before;
                ((all as f64) * s.percent / 100.0).round() as usize
            };
            let mut done = forge_remesh::decimate::decimate(
                work,
                &forge_remesh::decimate::Values {
                    target,
                    feature_angle: s.feature_angle,
                    keep_boundary: s.keep_boundary,
                },
            );
            if let Some(sc) = &scoped {
                done.edit = sc.lift(&mesh, &done.edit);
            }
            let _ = send.send(done);
            ctx2.request_repaint();
        });
        self.decimate_running = Some((receive, std::time::Instant::now()));
    }

    /// Takes a finished Decimate Preview: applied as one undo step.
    fn poll_decimate(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.decimate_running else {
            return;
        };
        let Ok(done) = running.try_recv() else {
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.decimate_running = None;
        let (before, after, error) = (done.before, done.after, done.error);
        let history = &mut self.history;
        let edit = done.edit;
        if after < before
            && self.canvas.edit_mesh(|m| {
                history.apply(m, edit);
                true
            })
        {
            self.mesh_edited();
            self.decimate_previewing = true;
        }
        log::info!("decimate: {before} → {after} triangles, error {error:.4} mm, {secs:.1} s");
        self.say(
            if after >= before {
                "Decimate: Already At Or Under The Target".to_owned()
            } else {
                format!(
                    "Decimate Preview: {} → {} Triangles · Largest Error {error:.3} mm · {secs:.1} s · Apply Or Cancel",
                    thousands_of(before),
                    thousands_of(after)
                )
            },
            ctx,
        );
    }

    /// Takes back a Decimate Preview shown, and drops one running.
    fn cancel_decimate(&mut self) {
        self.decimate_running = None;
        if std::mem::take(&mut self.decimate_previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Subdivide's values (M12): the scheme (Loop smooths, Butterfly keeps
    /// every original point), the passes; Preview, Apply, Cancel. Works on
    /// the active object as a whole — a 1→4 split cannot scope to a face
    /// subset without cracking its border.
    fn subdivide_inputs(&mut self, ui: &mut Ui) {
        use forge_remesh::subdivide::Scheme;
        ui.label("Subdivide");
        egui::Grid::new("subdivide_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Scheme");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.subdivide_scheme, Scheme::Loop, "Loop")
                        .on_hover_text("Smooths The Surface");
                    ui.selectable_value(&mut self.subdivide_scheme, Scheme::Butterfly, "Butterfly")
                        .on_hover_text("Keeps Every Original Point");
                });
                ui.end_row();
                ui.label("Passes");
                ui.add(
                    number(&mut self.subdivide_iterations)
                        .range(1..=3)
                        .speed(0.0),
                )
                .on_hover_text("Each Pass Quarters Every Triangle");
                ui.end_row();
            });
        ui.weak("The Active Object · Triangles Out");
        let (running, previewing) = (self.subdivide_running.is_some(), self.subdivide_previewing);
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_subdivide(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.subdivide_previewing = false;
                self.say("Subdivide Applied".into(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_subdivide();
            }
        });
        if running {
            ui.weak("Subdividing…");
        }
    }

    /// Runs Subdivide on a worker for Preview, taking back a Preview shown.
    fn start_subdivide(&mut self, ctx: &egui::Context) {
        self.cancel_subdivide();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let values = forge_remesh::subdivide::Values {
            scheme: self.subdivide_scheme,
            iterations: self.subdivide_iterations,
        };
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): subdivide it alone,
            // lift back, so other objects are untouched.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |sc| sc.mesh());
            let mut done = forge_remesh::subdivide::subdivide(work, &values);
            if let Some(sc) = &scoped {
                done.edit = sc.lift(&mesh, &done.edit);
            }
            let _ = send.send(done);
            ctx2.request_repaint();
        });
        self.subdivide_running = Some((receive, std::time::Instant::now()));
    }

    /// Takes a finished Subdivide Preview: applied as one undo step.
    fn poll_subdivide(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.subdivide_running else {
            return;
        };
        let Ok(done) = running.try_recv() else {
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.subdivide_running = None;
        let (before, after) = (done.before, done.after);
        let history = &mut self.history;
        let edit = done.edit;
        if after > before
            && self.canvas.edit_mesh(|m| {
                history.apply(m, edit);
                true
            })
        {
            self.mesh_edited();
            self.subdivide_previewing = true;
        }
        log::info!("subdivide: {before} → {after} triangles, {secs:.1} s");
        self.say(
            if after > before {
                format!(
                    "Subdivide Preview: {} → {} Triangles · {secs:.1} s · Apply Or Cancel",
                    thousands_of(before),
                    thousands_of(after)
                )
            } else {
                "Subdivide: Nothing To Subdivide".to_owned()
            },
            ctx,
        );
    }

    /// Takes back a Subdivide Preview shown, and drops one running.
    fn cancel_subdivide(&mut self) {
        self.subdivide_running = None;
        if std::mem::take(&mut self.subdivide_previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Triangles to Quads' values (M12): the fold tolerance; Preview, Apply,
    /// Cancel. Pairs the active object's (or the selection's) triangles into
    /// quads, leftovers kept; quads and n-gons already there are untouched.
    fn tris_quads_inputs(&mut self, ui: &mut Ui) {
        ui.label("Triangles to Quads");
        egui::Grid::new("tris_quads_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Fold Angle (°)");
                ui.add(
                    number(&mut self.tris_quads_angle)
                        .range(0.0..=180.0)
                        .speed(0.0),
                )
                .on_hover_text("Triangles Folded More Than This Stay Apart");
                ui.end_row();
            });
        let scope = self
            .canvas
            .mesh()
            .is_some_and(|m| !forge_mesh::selection::moving_points(m).is_empty());
        ui.weak(if scope {
            "The Selection's Triangles"
        } else {
            "The Active Object's Triangles"
        });
        let (running, previewing) = (
            self.tris_quads_running.is_some(),
            self.tris_quads_previewing,
        );
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_tris_quads(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.tris_quads_previewing = false;
                self.say("Triangles to Quads Applied".into(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_tris_quads();
            }
        });
        if running {
            ui.weak("Pairing…");
        }
    }

    /// Runs Triangles to Quads on a worker for Preview, taking back a Preview
    /// shown.
    fn start_tris_quads(&mut self, ctx: &egui::Context) {
        self.cancel_tris_quads();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let values = forge_remesh::tri_quads::Values {
            angle: self.tris_quads_angle,
        };
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): pair it alone, lift back.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |sc| sc.mesh());
            let mut done = forge_remesh::tri_quads::to_quads(work, &values);
            if let Some(sc) = &scoped {
                done.edit = sc.lift(&mesh, &done.edit);
            }
            let _ = send.send(done);
            ctx2.request_repaint();
        });
        self.tris_quads_running = Some((receive, std::time::Instant::now()));
    }

    /// Takes a finished Triangles to Quads Preview: applied as one undo step.
    fn poll_tris_quads(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.tris_quads_running else {
            return;
        };
        let Ok(done) = running.try_recv() else {
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.tris_quads_running = None;
        let (quads, leftover) = (done.quads, done.leftover);
        let history = &mut self.history;
        let edit = done.edit;
        if quads > 0
            && self.canvas.edit_mesh(|m| {
                history.apply(m, edit);
                true
            })
        {
            self.mesh_edited();
            self.tris_quads_previewing = true;
        }
        log::info!("triangles to quads: {quads} quads, {leftover} triangles left, {secs:.1} s");
        self.say(
            if quads > 0 {
                format!(
                    "Triangles to Quads Preview: {} Quads · {} Triangles Left · {secs:.1} s · Apply Or Cancel",
                    thousands_of(quads),
                    thousands_of(leftover)
                )
            } else {
                "Triangles to Quads: No Pairs Within The Fold Angle".to_owned()
            },
            ctx,
        );
    }

    /// Takes back a Triangles to Quads Preview shown, and drops one running.
    fn cancel_tris_quads(&mut self) {
        self.tris_quads_running = None;
        if std::mem::take(&mut self.tris_quads_previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Quad Remesh output, sizing, field controls and preview.
    fn quad_remesh_inputs(&mut self, ui: &mut Ui) {
        use forge_remesh::quad::QuadOutput;
        ui.label("Quad Remesh");
        let input_faces = self.canvas.mesh().map_or(0usize, |m| {
            (0..m.face_count()).filter(|&f| m.is_live(f)).count()
        });
        // A face selection scopes the remesh to those faces and keeps the rest,
        // so Freeze Border governs how the new quads meet the kept surround.
        let qr_has_selection = self.canvas.mesh().is_some_and(|m| m.selected_count() > 0);
        let locked = self.quad_remesh_running.is_some() || self.quad_remesh_previewing;
        let mut triangles = self.quad_output == QuadOutput::Triangles;
        egui::Grid::new("quad_remesh_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Output");
                ui.add_enabled_ui(!locked, |ui| {
                    ui.selectable_value(&mut self.quad_output, QuadOutput::Quads, "Quads");
                    ui.selectable_value(
                        &mut self.quad_output,
                        QuadOutput::Triangles,
                        "Field-aligned Triangles",
                    )
                    .on_hover_text(
                        "Split the field layout into triangles. Edge Length sets field spacing.",
                    );
                });
                triangles = self.quad_output == QuadOutput::Triangles;
                ui.end_row();
                ui.label("Target");
                ui.horizontal(|ui| {
                    ui.selectable_value(
                        &mut self.quad_remesh_by_count,
                        true,
                        if triangles { "Triangles" } else { "Quads" },
                    );
                    ui.selectable_value(&mut self.quad_remesh_by_count, false, "Edge Length");
                });
                ui.end_row();
                if self.quad_remesh_by_count {
                    ui.label(if triangles {
                        "Target Triangles"
                    } else {
                        "Target Quads"
                    });
                    ui.horizontal(|ui| {
                        ui.add(
                            number(&mut self.quad_remesh_count)
                                .range(4..=100_000_000)
                                .speed(0.0),
                        );
                        let faces = input_faces as u64;
                        if ui
                            .add_enabled(input_faces > 0, Button::new("Half"))
                            .on_hover_text("Half The Input's Faces")
                            .clicked()
                        {
                            self.quad_remesh_count = (faces / 2).max(4);
                        }
                        if ui
                            .add_enabled(input_faces > 0, Button::new("Same"))
                            .on_hover_text("As Many As The Input's Faces")
                            .clicked()
                        {
                            self.quad_remesh_count = faces.max(4);
                        }
                        if ui
                            .add_enabled(input_faces > 0, Button::new("Double"))
                            .on_hover_text("Twice The Input's Faces")
                            .clicked()
                        {
                            self.quad_remesh_count = (faces * 2).max(4);
                        }
                    });
                    ui.end_row();
                } else {
                    ui.label("Target Edge Length (mm)");
                    ui.add(
                        number(&mut self.quad_remesh_length)
                            .range(0.001..=100_000.0)
                            .speed(0.0),
                    );
                    ui.end_row();
                }
                ui.label("Feature Angle (°)");
                ui.add(
                    number(&mut self.quad_remesh_angle)
                        .range(0.0..=180.0)
                        .speed(0.0),
                )
                .on_hover_text("Edges Sharper Than This Land On A Patch Boundary · 0 Holds None");
                ui.end_row();
                ui.label("Variant");
                ui.add(
                    number(&mut self.quad_remesh_variant)
                        .range(0..=9_999)
                        .speed(0.0),
                )
                .on_hover_text("The Same Variant Repeats · Another Reshuffles");
                ui.end_row();
                ui.label("Adaptive Size");
                ui.checkbox(&mut self.quad_remesh_adaptive, "Follow Curvature")
                    .on_hover_text(
                        "Smaller Quads Where The Surface Bends · Larger Where It Is Flat",
                    );
                ui.end_row();
                if self.quad_remesh_adaptive {
                    ui.label("Strength");
                    ui.add(
                        number(&mut self.quad_remesh_strength)
                            .range(0.0..=1.0)
                            .speed(0.01),
                    )
                    .on_hover_text("0 Uniform · 1 Full Curvature Variation");
                    ui.end_row();
                }
                ui.label("Use Density");
                ui.checkbox(&mut self.quad_use_density, "Follow Paint")
                    .on_hover_text("Red halves target spacing, green keeps it, blue doubles it. Count mode adjusts overall spacing.");
                ui.end_row();
                ui.label("Use Guides");
                ui.checkbox(&mut self.quad_use_guides, "Follow Paths")
                    .on_hover_text("Use finished open and closed paths in Preview and Apply. Enter shows the separate field draft.");
                ui.end_row();
                if self.quad_use_guides {
                    ui.label("Guide Strength");
                    ui.add(egui::Slider::new(&mut self.quad_guide_strength, 0.0..=100.0).suffix("%").step_by(1.0));
                    ui.end_row();
                }
                ui.label("Use Pole Edits");
                ui.checkbox(&mut self.quad_use_poles, "Moves and Cancellations")
                    .on_hover_text("Replay edits with the current guide settings. Poles are checked on the quad layout before triangle splitting.");
                ui.end_row();
                ui.label("Symmetry");
                ui.horizontal(|ui| {
                    for (a, name) in [(0, "X"), (1, "Y"), (2, "Z")] {
                        ui.checkbox(&mut self.quad_remesh_symmetry[a], name);
                    }
                })
                .response
                .on_hover_text("Mirror The Result Exactly Across Each Axis Plane");
                ui.end_row();
                ui.label("Keep Groups");
                ui.checkbox(&mut self.quad_remesh_keep_groups, "")
                    .on_hover_text("Hold Vertex-Group Boundaries As Quad Loops");
                ui.end_row();
                if self.quad_remesh_keep_groups {
                    ui.label("Smooth Groups");
                    ui.add(
                        number(&mut self.quad_remesh_smooth_groups)
                            .range(0.0..=180.0)
                            .speed(1.0),
                    )
                    .on_hover_text("Crease A Boundary Only Above This Angle · 0 Creases All");
                    ui.end_row();
                }
                if qr_has_selection {
                    ui.label("Freeze Border");
                    ui.checkbox(&mut self.quad_remesh_freeze_border, "")
                        .on_hover_text("New Quads Meet The Kept Surround Square-On");
                    ui.end_row();
                }
            });
        ui.weak(if qr_has_selection {
            "The Selected Faces · Border Kept And Stitched"
        } else {
            if triangles {
                "The Active Object · Triangles Only"
            } else {
                "The Active Object · Every Face A Quad"
            }
        });
        let (running, previewing) = (
            self.quad_remesh_running.is_some(),
            self.quad_remesh_previewing,
        );
        if !running && !previewing {
            self.canvas.draft.panel(ui);
            if self.quad_remesh_symmetry.iter().any(|&v| v) {
                ui.weak("Draft shows the field before symmetry.");
            }
        }
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_quad_remesh(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.quad_remesh_previewing = false;
                self.say("Quad Remesh Applied".into(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_quad_remesh();
            }
        });
        if running {
            ui.weak("Remeshing…");
        }
    }

    fn quad_options(&self) -> forge_remesh::quad::QuadOptions {
        let target = if self.quad_remesh_by_count {
            forge_remesh::quad::QuadTarget::Count(self.quad_remesh_count)
        } else {
            forge_remesh::quad::QuadTarget::Length(self.quad_remesh_length)
        };
        forge_remesh::quad::QuadOptions {
            use_density: self.quad_use_density,
            output: self.quad_output,
            target,
            feature_angle: self.quad_remesh_angle,
            variant: self.quad_remesh_variant,
            adaptive: self
                .quad_remesh_adaptive
                .then_some(forge_remesh::quad::Adaptive {
                    strength: self.quad_remesh_strength,
                }),
            symmetry: self.quad_remesh_symmetry,
            keep_groups: self.quad_remesh_keep_groups,
            smooth_groups: self.quad_remesh_smooth_groups,
            freeze_border: self.quad_remesh_freeze_border,
        }
    }

    /// Runs Quad Remesh on a worker for Preview, taking back a Preview shown.
    fn start_quad_remesh(&mut self, ctx: &egui::Context) {
        self.cancel_quad_remesh();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let options = self.quad_options();
        let use_poles = self.quad_use_poles;
        let features = self.settings.features;
        let strength = if self.quad_use_guides {
            self.quad_guide_strength / 100.
        } else {
            0.
        };
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): remesh it alone, lift back.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |sc| sc.mesh());
            // A face selection (some, not all) scopes the remesh to those faces,
            // keeping and stitching the rest; otherwise the whole object.
            let live_faces = (0..work.face_count()).filter(|&f| work.is_live(f));
            let (mut any, mut all) = (false, true);
            for f in live_faces {
                any |= work.is_selected(f);
                all &= work.is_selected(f);
            }
            let selected = any && !all;
            let pins = if use_poles {
                crate::guides::final_poles(
                    &mesh,
                    scoped.as_ref(),
                    features,
                    strength,
                    selected,
                    options.symmetry,
                )
            } else {
                Ok(None)
            };
            let result = pins
                .and_then(|pins| {
                    if let Some(field) = pins.or_else(|| {
                        crate::guides::final_field(&mesh, scoped.as_ref(), features, strength)
                    }) {
                        forge_remesh::quad::guided_remesh(work, options, selected, field)
                    } else if selected {
                        forge_remesh::quad::quad_remesh_selected(work, options)
                    } else {
                        forge_remesh::quad::quad_remesh(work, options)
                    }
                })
                .map(|mut done| {
                    if let Some(sc) = &scoped {
                        done.edit = sc.lift(&mesh, &done.edit);
                    }
                    done
                });
            let _ = send.send(result);
            ctx2.request_repaint();
        });
        self.quad_remesh_running = Some((receive, std::time::Instant::now()));
    }

    /// Takes a finished Quad Remesh Preview: applied as one undo step.
    fn poll_quad_remesh(&mut self, ctx: &egui::Context) {
        let Some((running, started)) = &self.quad_remesh_running else {
            return;
        };
        let Ok(result) = running.try_recv() else {
            return;
        };
        let secs = started.elapsed().as_secs_f64();
        self.quad_remesh_running = None;
        match result {
            Ok(done) => {
                let (quads, faces) = (done.quads, done.faces);
                let history = &mut self.history;
                let edit = done.edit;
                if faces > 0
                    && self.canvas.edit_mesh(|m| {
                        history.apply(m, edit);
                        true
                    })
                {
                    self.mesh_edited();
                    self.quad_remesh_previewing = true;
                }
                log::info!("quad remesh: {quads} quads of {faces} faces, {secs:.1} s");
                self.say(
                    if faces > 0 {
                        let (count, kind) = match self.quad_output {
                            forge_remesh::quad::QuadOutput::Triangles => (faces, "Triangles"),
                            forge_remesh::quad::QuadOutput::Quads => (quads, "Quads"),
                        };
                        format!(
                            "Quad Remesh Preview: {} {kind} · {secs:.1} s · Apply Or Cancel",
                            thousands_of(count)
                        )
                    } else {
                        "Quad Remesh: Nothing To Remesh".to_owned()
                    },
                    ctx,
                );
            }
            Err(e) => self.say(format!("Quad Remesh: {e}"), ctx),
        }
    }

    /// Takes back a Quad Remesh Preview shown, and drops one running.
    fn cancel_quad_remesh(&mut self) {
        self.quad_remesh_running = None;
        if std::mem::take(&mut self.quad_remesh_previewing) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Project's values (M16): the mode, Max Distance, Offset; Preview,
    /// Apply, Cancel. The points go back onto the mesh as opened.
    fn project_inputs(&mut self, ui: &mut Ui) {
        let before = self.settings.project;
        let v = &mut self.settings.project;
        ui.label("Project");
        egui::Grid::new("project_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Mode");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut v.along_normal, false, "Nearest Point");
                    ui.selectable_value(&mut v.along_normal, true, "Along Normal");
                });
                ui.end_row();
                ui.label("Max Distance (mm)");
                ui.add(
                    number(&mut v.max_distance)
                        .range(0.0..=100_000.0)
                        .speed(0.0),
                )
                .on_hover_text("Points Further Than This Stay Put · 0 Is No Limit");
                ui.end_row();
                ui.label("Offset (mm)");
                ui.add(number(&mut v.offset).range(-1000.0..=1000.0).speed(0.0))
                    .on_hover_text("Left This Far Off The Surface, Out Positive");
                ui.end_row();
            });
        if self.settings.project != before {
            self.settings.save(&self.paths.config);
        }
        ui.weak("Onto The Mesh As Opened · Locked Groups Stay Put");
        let (running, previewing) = (
            self.project_tool.running.is_some(),
            self.project_tool.previewing,
        );
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some() && self.reference.is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_project(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.project_tool.previewing = false;
                self.say("Project Applied".into(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_project();
            }
        });
        if running {
            ui.weak("Projecting…");
        }
    }

    /// Runs Project on a worker for Preview, taking back a Preview shown.
    fn start_project(&mut self, ctx: &egui::Context) {
        self.cancel_project();
        let (Some(mesh), Some(reference)) = (self.canvas.mesh().cloned(), self.reference.clone())
        else {
            return;
        };
        let values = self.settings.project.values();
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let tris = reference.triangles();
            let bvh = forge_geom::bvh::TriangleBvh::build(reference.positions(), &tris);
            let target = forge_geom::project::Target {
                points: reference.positions(),
                triangles: &tris,
                bvh: &bvh,
            };
            // The active object alone (§2 item 26); the reference whole.
            let edit = forge_mesh::scope::scoped_edit(&mesh, |mesh| {
                let moving = forge_mesh::transform::moving(mesh);
                let normals = if values.mode == forge_geom::project::Mode::AlongNormal {
                    let all =
                        forge_geom::project::point_normals(mesh.positions(), &mesh.triangles());
                    moving.iter().map(|&p| all[p as usize]).collect()
                } else {
                    Vec::new()
                };
                let at: Vec<forge_geom::DVec3> = moving
                    .iter()
                    .map(|&p| forge_geom::DVec3::from(mesh.positions()[p as usize].map(f64::from)))
                    .collect();
                let placed = forge_geom::project::project(&target, &at, &normals, &values);
                let moved = moving
                    .iter()
                    .zip(placed)
                    .filter_map(|(&p, q)| {
                        let q = q?;
                        let before = mesh.positions()[p as usize];
                        let after = [q.x as f32, q.y as f32, q.z as f32];
                        (after != before).then_some((p, before, after))
                    })
                    .collect();
                Edit {
                    moved,
                    ..Edit::default()
                }
            });
            let _ = send.send(EditOutcome::from_edit(edit));
            ctx2.request_repaint();
        });
        let token = self.job_token();
        self.project_tool.running = Some((receive, token, std::time::Instant::now()));
    }

    /// Takes a finished Project Preview: applied as one undo step, the
    /// points moved and the largest move said (F02/F03).
    fn poll_project(&mut self, ctx: &egui::Context) {
        let now = self.job_token();
        let Some(ready) = take_outcome(&mut self.project_tool.running, now, ctx) else {
            return;
        };
        match ready {
            Ready::Stale => log::info!("project: stale preview dropped"),
            Ready::Failed(why) => self.say(format!("Project Failed · {why}"), ctx),
            Ready::Unchanged => self.say("Project: Nothing Moved".into(), ctx),
            Ready::Changed(edit, secs) => {
                let largest = edit
                    .moved
                    .iter()
                    .map(|(_, a, b)| {
                        (0..3)
                            .map(|k| (f64::from(b[k]) - f64::from(a[k])).powi(2))
                            .sum::<f64>()
                            .sqrt()
                    })
                    .fold(0.0, f64::max);
                let moved = edit.moved.len();
                let history = &mut self.history;
                let applied = self.canvas.edit_mesh(|m| {
                    history.apply(m, *edit);
                    true
                });
                if applied {
                    self.mesh_edited();
                    self.project_tool.previewing = true;
                    let at = self.model_state();
                    self.project_tool.mark = Some(at);
                }
                log::info!(
                    "project: {moved} points moved, largest {largest:.4} mm, in {secs:.1} s"
                );
                self.say(
                    format!(
                        "Project Preview: {} Points Moved, Largest {largest:.3} mm · {secs:.1} s · Apply Or Cancel",
                        thousands_of(moved)
                    ),
                    ctx,
                );
            }
        }
    }

    /// Takes back a Project Preview shown, and drops one running (F02).
    fn cancel_project(&mut self) {
        self.project_tool.running = None;
        let mark = self.project_tool.mark.take();
        if std::mem::take(&mut self.project_tool.previewing) && mark == Some(self.model_state()) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Transform's values (M02; a fast tool, §2 item 23): Move, Rotate,
    /// Scale, Mirror; each change redoes the preview, one undo step; Apply
    /// keeps it, Cancel takes it back, Reset clears the values.
    fn transform_inputs(&mut self, ui: &mut Ui) {
        let before = self.transform;
        let t = &mut self.transform;
        ui.label("Transform");
        egui::Grid::new("transform_inputs")
            .num_columns(4)
            .spacing([8.0, 6.0])
            .show(ui, |ui| {
                ui.label("");
                for axis in ["X", "Y", "Z"] {
                    ui.label(axis);
                }
                ui.end_row();
                ui.label("Move (mm)");
                for k in 0..3 {
                    ui.add(number(&mut t.translate[k]).speed(0.0));
                }
                ui.end_row();
                ui.label("Rotate (°)");
                for k in 0..3 {
                    ui.add(number(&mut t.rotate[k]).range(-360.0..=360.0).speed(0.0));
                }
                ui.end_row();
                ui.label("Scale");
                for k in 0..3 {
                    ui.add(number(&mut t.scale[k]).range(0.0001..=10_000.0).speed(0.0));
                }
                ui.end_row();
                ui.label("Mirror");
                for k in 0..3 {
                    ui.checkbox(&mut t.mirror[k], "");
                }
                ui.end_row();
            });
        let pivot = (self.settings.pivot_point, self.canvas.cursor());
        ui.weak(format!(
            "About The {} · {}",
            self.settings.pivot_point.label(),
            if self
                .canvas
                .mesh()
                .is_some_and(|m| !forge_mesh::selection::moving_points(m).is_empty())
            {
                "The Selection"
            } else {
                "The Whole Mesh"
            }
        ));
        let changed = self.transform != before
            || self
                .transform_preview
                .is_some_and(|(_, p, c)| (p, c) != pivot);
        if changed {
            self.preview_transform(ui.ctx());
        }
        let previewing = self.transform_preview.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(previewing, Button::new("Apply")).clicked() {
                self.transform_preview = None;
                self.transform = Default::default();
                self.say("Transform Applied".into(), ui.ctx());
            }
            if ui.add_enabled(previewing, Button::new("Cancel")).clicked() {
                self.take_back_transform();
            }
            if ui
                .add_enabled(!self.transform.is_identity(), Button::new("Reset"))
                .clicked()
            {
                self.transform = Default::default();
                self.preview_transform(ui.ctx());
            }
        });
    }

    /// Redoes Transform's preview from its values: the last preview taken
    /// back (if nothing was done since), the new one applied.
    fn preview_transform(&mut self, ctx: &egui::Context) {
        self.take_back_transform();
        if self.transform.is_identity() {
            return;
        }
        let pivot = self.canvas.transform_pivot();
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        // The active object alone (§2 item 26).
        let scoped =
            forge_mesh::scope::scope_target(mesh).and_then(|o| forge_mesh::scope::extract(mesh, o));
        let done = match &scoped {
            Some(s) => {
                let mut d = forge_mesh::transform::transform(s.mesh(), &self.transform, pivot);
                d.edit = s.lift(mesh, &d.edit);
                d
            }
            None => forge_mesh::transform::transform(mesh, &self.transform, pivot),
        };
        if done.edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        let edit = done.edit;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.transform_preview = Some((
                self.history.changes(),
                self.settings.pivot_point,
                self.canvas.cursor(),
            ));
        }
        if done.split > 0 {
            self.say(
                format!(
                    "Transform: {} Faces Half Mirrored Are Inside Out · Mirror The Whole Piece",
                    thousands_of(done.split)
                ),
                ctx,
            );
        }
    }

    /// Takes back Transform's preview, if it is still the last step.
    fn take_back_transform(&mut self) {
        let Some((changes, _, _)) = self.transform_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            // Something was done since: the preview stays, as kept.
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Plane Cut's values (M07, §4.7; a fast tool, §2 item 23): the plane
    /// through the 3D cursor, its normal an axis; each change redoes the
    /// preview as one undo step; Apply keeps it, Cancel takes it back.
    fn plane_cut_inputs(&mut self, ui: &mut Ui) {
        let before = self.plane_cut;
        ui.label("Plane Cut");
        ui.horizontal(|ui| {
            ui.label("Axis");
            for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                ui.selectable_value(&mut self.plane_cut.axis, i as u8, *name);
            }
        });
        ui.checkbox(&mut self.plane_cut.flip, "Flip");
        ui.checkbox(&mut self.plane_cut.cap, "Cap");
        ui.weak("Through The 3D Cursor");
        match &self.plane_cut_faces {
            Some(sel) => ui.weak(format!("{} Selected Faces", sel.len())),
            None => ui.weak("Whole Object"),
        };
        let cursor = self.canvas.cursor();
        let changed = self.plane_cut != before
            || self
                .plane_cut_preview
                .is_some_and(|(_, c, v)| c != cursor || v != self.plane_cut);
        if changed {
            self.preview_plane_cut();
        }
        let previewing = self.plane_cut_preview.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(previewing, Button::new("Apply")).clicked() {
                self.plane_cut_preview = None;
                self.say("Plane Cut Applied".into(), ui.ctx());
            }
            if ui.add_enabled(previewing, Button::new("Cancel")).clicked() {
                self.take_back_plane_cut();
            }
        });
    }

    /// Redoes Plane Cut's preview from its values and the 3D cursor.
    fn preview_plane_cut(&mut self) {
        self.take_back_plane_cut();
        let cursor = self.canvas.cursor();
        let point = forge_geom::DVec3::new(cursor[0], cursor[1], cursor[2]);
        let axis = match self.plane_cut.axis {
            0 => forge_geom::DVec3::X,
            1 => forge_geom::DVec3::Y,
            _ => forge_geom::DVec3::Z,
        };
        let normal = if self.plane_cut.flip { -axis } else { axis };
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let edit = match &self.plane_cut_faces {
            // Selection only: cut just these faces on the full mesh; every other
            // face is left whole, so no active-object scoping is needed.
            Some(faces) => {
                let set: std::collections::HashSet<u32> = faces.iter().copied().collect();
                forge_repair::plane_cut::plane_cut(
                    mesh,
                    point,
                    normal,
                    self.plane_cut.cap,
                    Some(&set),
                )
            }
            // Nothing selected: the active object alone (§2 item 26).
            None => {
                let scoped = forge_mesh::scope::scope_target(mesh)
                    .and_then(|o| forge_mesh::scope::extract(mesh, o));
                match &scoped {
                    Some(s) => {
                        let e = forge_repair::plane_cut::plane_cut(
                            s.mesh(),
                            point,
                            normal,
                            self.plane_cut.cap,
                            None,
                        );
                        s.lift(mesh, &e)
                    }
                    None => forge_repair::plane_cut::plane_cut(
                        mesh,
                        point,
                        normal,
                        self.plane_cut.cap,
                        None,
                    ),
                }
            }
        };
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.plane_cut_preview = Some((self.history.changes(), cursor, self.plane_cut));
        }
    }

    /// Takes back Plane Cut's preview, if it is still the last step.
    fn take_back_plane_cut(&mut self) {
        let Some((changes, _, _)) = self.plane_cut_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Mirror's values (M07, §4.7; a fast tool, §2 item 23): the plane through
    /// the 3D cursor, its normal an axis; the normal's side is kept and
    /// reflected across the plane; each change redoes the preview as one undo
    /// step; Apply keeps it, Cancel takes it back.
    fn mirror_inputs(&mut self, ui: &mut Ui) {
        let before = self.mirror;
        ui.label("Mirror");
        ui.horizontal(|ui| {
            ui.label("Axis");
            for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                ui.selectable_value(&mut self.mirror.axis, i as u8, *name);
            }
        });
        ui.checkbox(&mut self.mirror.flip, "Flip");
        ui.weak("Through The 3D Cursor");
        match &self.mirror_faces {
            Some(sel) => ui.weak(format!("{} Selected Faces", sel.len())),
            None => ui.weak("Whole Object"),
        };
        let cursor = self.canvas.cursor();
        let changed = self.mirror != before
            || self
                .mirror_preview
                .is_some_and(|(_, c, v)| c != cursor || v != self.mirror);
        if changed {
            self.preview_mirror();
        }
        let previewing = self.mirror_preview.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(previewing, Button::new("Apply")).clicked() {
                self.mirror_preview = None;
                self.say("Mirror Applied".into(), ui.ctx());
            }
            if ui.add_enabled(previewing, Button::new("Cancel")).clicked() {
                self.take_back_mirror();
            }
        });
    }

    /// Redoes Mirror's preview from its values and the 3D cursor: the selected
    /// patch reflected when a set is snapshotted, else the active object.
    fn preview_mirror(&mut self) {
        self.take_back_mirror();
        let cursor = self.canvas.cursor();
        let point = forge_geom::DVec3::new(cursor[0], cursor[1], cursor[2]);
        let axis = match self.mirror.axis {
            0 => forge_geom::DVec3::X,
            1 => forge_geom::DVec3::Y,
            _ => forge_geom::DVec3::Z,
        };
        let normal = if self.mirror.flip { -axis } else { axis };
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let edit = match &self.mirror_faces {
            // Selection only: reflect just these faces on the full mesh; nothing
            // is cut, so no active-object scoping is needed.
            Some(faces) => {
                let set: std::collections::HashSet<u32> = faces.iter().copied().collect();
                forge_repair::mirror::mirror(mesh, point, normal, Some(&set))
            }
            // Nothing selected: the active object alone (§2 item 26).
            None => {
                let scoped = forge_mesh::scope::scope_target(mesh)
                    .and_then(|o| forge_mesh::scope::extract(mesh, o));
                match &scoped {
                    Some(s) => {
                        let e = forge_repair::mirror::mirror(s.mesh(), point, normal, None);
                        s.lift(mesh, &e)
                    }
                    None => forge_repair::mirror::mirror(mesh, point, normal, None),
                }
            }
        };
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.mirror_preview = Some((self.history.changes(), cursor, self.mirror));
        }
    }

    /// Takes back Mirror's preview, if it is still the last step.
    fn take_back_mirror(&mut self) {
        let Some((changes, _, _)) = self.mirror_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Erase and Fill's values (M07, §4.7): the faces snapshotted when the tool
    /// opened are deleted and the opening filled, blended (Faired) or flat;
    /// each change redoes the preview as one undo step; Apply keeps it, Cancel
    /// takes it back.
    fn erase_fill_inputs(&mut self, ui: &mut Ui) {
        ui.label("Erase and Fill");
        if self.erase_fill_faces.is_empty() {
            ui.weak("Select faces, then reopen");
            return;
        }
        ui.weak(format!("{} Faces", self.erase_fill_faces.len()));
        ui.checkbox(&mut self.erase_fill.faired, "Faired");
        let changed = self
            .erase_fill_preview
            .is_none_or(|(_, faired)| faired != self.erase_fill.faired);
        if changed {
            self.preview_erase_fill(ui.ctx());
        }
        let previewing = self.erase_fill_preview.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(previewing, Button::new("Apply")).clicked() {
                self.erase_fill_preview = None;
                self.erase_fill_faces.clear();
                self.erase_fill_open = false;
                self.say("Erase and Fill Applied".into(), ui.ctx());
            }
            if ui.add_enabled(previewing, Button::new("Cancel")).clicked() {
                self.take_back_erase_fill();
            }
        });
    }

    /// Redoes Erase and Fill's preview from the snapshotted faces.
    fn preview_erase_fill(&mut self, _ctx: &egui::Context) {
        self.take_back_erase_fill();
        if self.erase_fill_faces.is_empty() {
            return;
        }
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let edit = forge_repair::erase::erase_and_fill(
            mesh,
            &self.erase_fill_faces,
            self.erase_fill.faired,
        );
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.erase_fill_preview = Some((self.history.changes(), self.erase_fill.faired));
        }
    }

    /// Takes back Erase and Fill's preview, if it is still the last step.
    fn take_back_erase_fill(&mut self) {
        let Some((changes, _)) = self.erase_fill_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Merge Flat's values (M07, §4.7; a fast tool, §2 item 23): faces meeting
    /// within the Angle joined into one n-gon each; each change redoes the
    /// preview as one undo step; Apply keeps it, Cancel takes it back.
    fn merge_flat_inputs(&mut self, ui: &mut Ui) {
        let before = self.merge_flat;
        ui.label("Merge Flat");
        ui.horizontal(|ui| {
            ui.label("Angle (°)");
            ui.add(
                number(&mut self.merge_flat.angle)
                    .range(0.0..=180.0)
                    .speed(0.25),
            );
        });
        match &self.merge_flat_faces {
            Some(sel) => ui.weak(format!("{} Selected Faces", sel.len())),
            None => ui.weak("Whole Object"),
        };
        let changed = self.merge_flat != before
            || self
                .merge_flat_preview
                .is_some_and(|(_, v)| v != self.merge_flat);
        if changed {
            self.preview_merge_flat();
        }
        let previewing = self.merge_flat_preview.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(previewing, Button::new("Apply")).clicked() {
                self.merge_flat_preview = None;
                self.say("Merge Flat Applied".into(), ui.ctx());
            }
            if ui.add_enabled(previewing, Button::new("Cancel")).clicked() {
                self.take_back_merge_flat();
            }
        });
    }

    /// Redoes Merge Flat's preview from its values, over the selected faces when
    /// a set is snapshotted, else the active object.
    fn preview_merge_flat(&mut self) {
        self.take_back_merge_flat();
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let edit = match &self.merge_flat_faces {
            // Selection only: merge just these faces on the full mesh; every
            // other face is left whole, so no active-object scoping is needed.
            Some(faces) => {
                let set: std::collections::HashSet<u32> = faces.iter().copied().collect();
                forge_repair::merge_flat::merge_flat(mesh, self.merge_flat.angle, Some(&set))
            }
            // Nothing selected: the active object alone (§2 item 26).
            None => {
                let scoped = forge_mesh::scope::scope_target(mesh)
                    .and_then(|o| forge_mesh::scope::extract(mesh, o));
                match &scoped {
                    Some(s) => {
                        let e = forge_repair::merge_flat::merge_flat(
                            s.mesh(),
                            self.merge_flat.angle,
                            None,
                        );
                        s.lift(mesh, &e)
                    }
                    None => forge_repair::merge_flat::merge_flat(mesh, self.merge_flat.angle, None),
                }
            }
        };
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.merge_flat_preview = Some((self.history.changes(), self.merge_flat));
        }
    }

    /// Takes back Merge Flat's preview, if it is still the last step.
    fn take_back_merge_flat(&mut self) {
        let Some((changes, _)) = self.merge_flat_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Section (M08, §4.8): the cross-section at a plane through the 3D cursor,
    /// its normal an axis, with the outline's area and perimeter. Read-only,
    /// live on a change of axis or the cursor.
    fn section_inputs(&mut self, ui: &mut Ui) {
        ui.label("Section");
        ui.horizontal(|ui| {
            ui.label("Axis");
            for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                ui.selectable_value(&mut self.section_axis, i as u8, *name);
            }
        });
        ui.weak("Through The 3D Cursor");
        let cursor = self.canvas.cursor();
        let stale = self
            .section_shown
            .is_none_or(|(c, a, _, _)| c != cursor || a != self.section_axis);
        if stale {
            self.recompute_section(cursor);
        }
        match self.section_shown {
            Some((_, _, area, perim)) => {
                egui::Grid::new("section")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Area (mm²)");
                        ui.monospace(format!("{area:.3}"));
                        ui.end_row();
                        ui.label("Perimeter (mm)");
                        ui.monospace(format!("{perim:.3}"));
                        ui.end_row();
                    });
            }
            None => {
                ui.weak("No cross-section at the cursor");
            }
        }
        if ui.button("Close").clicked() {
            self.section_open = false;
            self.section_shown = None;
            self.canvas.set_section(Vec::new());
        }
    }

    /// Recomputes Section from the 3D cursor and axis, and hands the outline to
    /// the canvas to draw.
    fn recompute_section(&mut self, cursor: [f64; 3]) {
        let point = forge_geom::DVec3::new(cursor[0], cursor[1], cursor[2]);
        let axis = match self.section_axis {
            0 => forge_geom::DVec3::X,
            1 => forge_geom::DVec3::Y,
            _ => forge_geom::DVec3::Z,
        };
        let shown = self.canvas.mesh().and_then(|mesh| {
            let sec = forge_analyse::section::section(mesh, point, axis);
            (!sec.segments.is_empty()).then_some(sec)
        });
        match shown {
            Some(sec) => {
                self.section_shown = Some((cursor, self.section_axis, sec.area, sec.perimeter));
                self.canvas.set_section(sec.segments);
            }
            None => {
                self.section_shown = None;
                self.canvas.set_section(Vec::new());
            }
        }
    }

    fn apply_strip(&mut self) {
        let message = match self.canvas.stroke_tool() {
            Some(Command::Contours) => "Contours Applied",
            Some(Command::GridStrokes) => "Quad Grid Applied",
            _ => "Quad Strip Applied",
        };
        if let Some(edit) = self.canvas.strip_edit(self.model_state()) {
            self.apply_retopo(edit, message);
        }
    }

    fn apply_retopo(&mut self, edit: forge_mesh::history::Edit, message: &str) {
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.objects_picked.clear();
            self.object_renaming = None;
            self.canvas.clear_draw_quads();
            self.mesh_edited();
            self.message = Some((message.into(), self.now));
        }
    }

    fn draw_quads_menu(&mut self, ui: &mut Ui) {
        let mut on = self.draw_quads_open;
        if ui.checkbox(&mut on, "Draw Quads (M16)").changed() {
            self.run(Command::DrawQuads);
            ui.close();
        }
    }

    fn apply_draw_quads(&mut self) {
        match self.canvas.draw_quads_edit() {
            Ok(edit) => {
                self.apply_retopo(edit, "Retopo object added");
                self.draw_quads_open = false;
                self.canvas.set_drawing_quads(false);
            }
            Err(reason) => self.message = Some((reason.into(), self.now)),
        }
    }

    fn draw_quads_inputs(&mut self, ui: &mut Ui) {
        ui.label("Draw Quads");
        let (quads, pending) = self.canvas.draw_quads_tally();
        ui.weak(format!(
            "Click four corners on the surface for each quad · {quads} drawn, {pending} pending"
        ));
        ui.horizontal(|ui| {
            if ui
                .add_enabled(quads > 0 && pending == 0, egui::Button::new("Apply"))
                .on_hover_text("Add the finished quads as a separate Retopo object")
                .clicked()
            {
                self.apply_draw_quads();
            }
            if ui
                .add_enabled(quads + pending > 0, egui::Button::new("Undo"))
                .clicked()
            {
                self.canvas.draw_quads_undo();
            }
            if ui
                .add_enabled(quads + pending > 0, egui::Button::new("Clear"))
                .clicked()
            {
                self.canvas.clear_draw_quads();
            }
        });
    }

    /// Measure (M08): point-to-point distance, wall thickness at a click, or
    /// the area and perimeter of the face selection. Distance: two surface
    /// points. Thickness: one point, read straight in through the wall.
    /// Selection: clicks select as usual and the current faces are summed.
    fn measure_inputs(&mut self, ui: &mut Ui) {
        use crate::canvas::MeasureMode;
        ui.label("Measure");
        let mut mode = self.canvas.measure_mode();
        ui.horizontal(|ui| {
            ui.selectable_value(&mut mode, MeasureMode::Distance, "Distance");
            ui.selectable_value(&mut mode, MeasureMode::Thickness, "Thickness");
            ui.selectable_value(&mut mode, MeasureMode::Selection, "Selection");
        });
        if mode != self.canvas.measure_mode() {
            self.canvas.set_measure_mode(mode);
            self.canvas
                .set_measuring(self.measure_open && mode != MeasureMode::Selection);
        }
        match mode {
            MeasureMode::Distance => {
                let pts = self.canvas.measure_points();
                if pts.len() < 2 {
                    ui.weak(if pts.is_empty() {
                        "Click two points on the surface"
                    } else {
                        "Click the second point"
                    });
                } else {
                    let d = pts[0].distance(pts[1]);
                    let (a, b) = (pts[0].to_array(), pts[1].to_array());
                    egui::Grid::new("measure_dist")
                        .num_columns(2)
                        .spacing([12.0, 6.0])
                        .show(ui, |ui| {
                            for (name, v) in [
                                ("Distance (mm)", d),
                                ("X span (mm)", (b[0] - a[0]).abs()),
                                ("Y span (mm)", (b[1] - a[1]).abs()),
                                ("Z span (mm)", (b[2] - a[2]).abs()),
                            ] {
                                ui.label(name);
                                ui.monospace(format!("{v:.3}"));
                                ui.end_row();
                            }
                        });
                }
            }
            MeasureMode::Thickness => match self.canvas.measure_thick_result() {
                None => {
                    ui.weak("Click a point on the surface");
                }
                Some((_, None)) => {
                    ui.weak("No wall opposite (open surface)");
                }
                Some((_, Some((_, d)))) => {
                    egui::Grid::new("measure_thick")
                        .num_columns(2)
                        .spacing([12.0, 6.0])
                        .show(ui, |ui| {
                            ui.label("Wall thickness (mm)");
                            ui.monospace(format!("{d:.3}"));
                            ui.end_row();
                        });
                }
            },
            MeasureMode::Selection => {
                let faces: Vec<u32> = self
                    .canvas
                    .mesh()
                    .map(|m| {
                        (0..m.face_count() as u32)
                            .filter(|&f| m.is_live(f as usize) && m.is_selected(f as usize))
                            .collect()
                    })
                    .unwrap_or_default();
                if faces.is_empty() {
                    ui.weak("Select faces to measure");
                } else {
                    let (area, perim) = self
                        .canvas
                        .mesh()
                        .map(|m| forge_analyse::measure::area_perimeter(m, &faces))
                        .unwrap_or((0.0, 0.0));
                    egui::Grid::new("measure_sel")
                        .num_columns(2)
                        .spacing([12.0, 6.0])
                        .show(ui, |ui| {
                            ui.label("Faces");
                            ui.monospace(faces.len().to_string());
                            ui.end_row();
                            ui.label("Area (mm²)");
                            ui.monospace(format!("{area:.3}"));
                            ui.end_row();
                            ui.label("Perimeter (mm)");
                            ui.monospace(format!("{perim:.3}"));
                            ui.end_row();
                        });
                }
            }
        }
        ui.horizontal(|ui| {
            if ui.button("Clear").clicked() {
                self.canvas.clear_measure();
            }
            if ui.button("Close").clicked() {
                self.measure_open = false;
                self.canvas.set_measuring(false);
            }
        });
    }

    /// Bridge (M07, §4.7): the two rings the edges snapshotted when the tool
    /// opened name — two boundaries, or two interior edge-loops — are joined
    /// with a strip of faces, as one undo step; Apply keeps it, Cancel takes it
    /// back.
    fn bridge_inputs(&mut self, ui: &mut Ui) {
        ui.label("Bridge");
        if self.bridge_preview.is_none() {
            ui.weak("Select an edge on each of two boundaries, or a full loop on each of two interior rings, then reopen");
            return;
        }
        ui.weak("Two rings joined");
        ui.horizontal(|ui| {
            if ui.button("Apply").clicked() {
                self.bridge_preview = None;
                self.bridge_edges.clear();
                self.bridge_open = false;
                self.say("Bridged".into(), ui.ctx());
            }
            if ui.button("Cancel").clicked() {
                self.take_back_bridge();
                self.bridge_edges.clear();
                self.bridge_open = false;
            }
        });
    }

    /// Applies Bridge's preview over the snapshotted edges.
    fn preview_bridge(&mut self) {
        self.take_back_bridge();
        if self.bridge_edges.is_empty() {
            return;
        }
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let edit = forge_repair::bridge::bridge(mesh, &self.bridge_edges);
        if edit.is_empty() {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
            self.bridge_preview = Some(self.history.changes());
        }
    }

    /// Takes back Bridge's preview, if it is still the last step.
    fn take_back_bridge(&mut self) {
        let Some(changes) = self.bridge_preview.take() else {
            return;
        };
        if self.history.changes() != changes {
            return;
        }
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| history.undo(m)) {
            self.mesh_edited();
        }
    }

    /// Smooth's (`denoise` false) or Denoise's run.
    fn slow(&mut self, denoise: bool) -> &mut Slow {
        if denoise {
            &mut self.denoise_tool
        } else {
            &mut self.smooth_tool
        }
    }

    /// Smooth's or Denoise's values and Preview, Apply, Cancel (M12; slow
    /// tools, §2 item 23). MeshLab's values to start.
    fn smoothing_inputs(&mut self, ui: &mut Ui, denoise: bool) {
        let before = self.settings.smooth;
        let v = &mut self.settings.smooth;
        ui.label(if denoise { "Denoise" } else { "Smooth" });
        egui::Grid::new(if denoise {
            "denoise_inputs"
        } else {
            "smooth_inputs"
        })
        .num_columns(2)
        .spacing([12.0, 6.0])
        .show(ui, |ui| {
            if denoise {
                ui.label("Feature Angle (°)");
                ui.add(number(&mut v.feature_angle).range(0.0..=180.0).speed(0.0))
                    .on_hover_text("Faces Further Apart Than This Keep Their Edge");
                ui.end_row();
                ui.label("Rounds");
                ui.add(number(&mut v.rounds).range(1..=100).speed(0.0));
                ui.end_row();
                ui.label("Normal Steps");
                ui.add(number(&mut v.normal_steps).range(0..=1000).speed(0.0))
                    .on_hover_text("Face Normals Averaged, Each Round");
                ui.end_row();
                ui.label("Fit Steps");
                ui.add(number(&mut v.fit_steps).range(0..=1000).speed(0.0))
                    .on_hover_text("Points Moved To Fit The Normals, Each Round");
                ui.end_row();
            } else {
                ui.label("Method");
                ui.horizontal(|ui| {
                    for (i, name) in ["Laplacian", "Taubin", "HC"].iter().enumerate() {
                        ui.selectable_value(&mut v.method, i as u8, *name);
                    }
                });
                ui.end_row();
                match v.method {
                    0 => {
                        ui.label("Cotangent Weights");
                        ui.checkbox(&mut v.cotangent, "");
                        ui.end_row();
                        ui.label("Steps");
                        ui.add(number(&mut v.laplacian_steps).range(1..=1000).speed(0.0));
                        ui.end_row();
                    }
                    2 => {
                        ui.label("Beta");
                        ui.add(number(&mut v.beta).range(0.0..=1.0).speed(0.0))
                            .on_hover_text("How Far Points Are Pushed Back Against Shrinking");
                        ui.end_row();
                        ui.label("Steps");
                        ui.add(number(&mut v.hc_steps).range(1..=1000).speed(0.0));
                        ui.end_row();
                    }
                    _ => {
                        ui.label("Lambda");
                        ui.add(number(&mut v.lambda).range(0.0..=1.0).speed(0.0));
                        ui.end_row();
                        ui.label("Mu");
                        ui.add(number(&mut v.mu).range(-1.0..=0.0).speed(0.0))
                            .on_hover_text("Below −Lambda: Keeps The Size");
                        ui.end_row();
                        ui.label("Steps");
                        ui.add(number(&mut v.taubin_steps).range(1..=1000).speed(0.0));
                        ui.end_row();
                    }
                }
            }
            ui.label("Keep Boundary");
            ui.checkbox(&mut v.keep_boundary, "")
                .on_hover_text("Points On Open Edges Stay Put");
            ui.end_row();
        });
        if self.settings.smooth != before {
            self.settings.save(&self.paths.config);
        }
        let scope = self
            .canvas
            .mesh()
            .is_some_and(|m| !forge_mesh::selection::moving_points(m).is_empty());
        ui.weak(if scope {
            "The Selection Only · Locked Groups Stay Put"
        } else {
            "The Whole Mesh · Locked Groups Stay Put"
        });
        let (running, previewing) = {
            let t = self.slow(denoise);
            (t.running.is_some(), t.previewing)
        };
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_smoothing(denoise, &ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.slow(denoise).previewing = false;
                self.say(
                    format!("{} Applied", if denoise { "Denoise" } else { "Smooth" }),
                    &ctx,
                );
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_smoothing(denoise);
            }
        });
        if running {
            ui.weak(if denoise {
                "Denoising…"
            } else {
                "Smoothing…"
            });
        }
    }

    /// Runs Smooth or Denoise on a worker for Preview, taking back a
    /// Preview shown.
    fn start_smoothing(&mut self, denoise: bool, ctx: &egui::Context) {
        self.cancel_smoothing(denoise);
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let v = self.settings.smooth;
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): smooth it alone, lift back.
            let edit = forge_mesh::scope::scoped_edit(&mesh, |m| {
                if denoise {
                    forge_remesh::smooth::denoise(m, &v.denoise())
                } else {
                    forge_remesh::smooth::smooth(m, &v.smooth())
                }
            });
            let _ = send.send(EditOutcome::from_edit(edit));
            ctx2.request_repaint();
        });
        let token = self.job_token();
        self.slow(denoise).running = Some((receive, token, std::time::Instant::now()));
    }

    /// Takes a finished Preview: applied as one undo step (F02/F03).
    fn poll_smoothing(&mut self, ctx: &egui::Context, denoise: bool) {
        let now = self.job_token();
        let Some(ready) = take_outcome(&mut self.slow(denoise).running, now, ctx) else {
            return;
        };
        let name = if denoise { "Denoise" } else { "Smooth" };
        match ready {
            Ready::Stale => log::info!("{name}: stale preview dropped"),
            Ready::Failed(why) => self.say(format!("{name} Failed · {why}"), ctx),
            Ready::Unchanged => self.say(format!("{name}: Nothing Moved"), ctx),
            Ready::Changed(edit, secs) => {
                let moved = edit.moved.len();
                let history = &mut self.history;
                let applied = self.canvas.edit_mesh(|m| {
                    history.apply(m, *edit);
                    true
                });
                if applied {
                    self.mesh_edited();
                    self.slow(denoise).previewing = true;
                    let at = self.model_state();
                    self.slow(denoise).mark = Some(at);
                }
                log::info!("{name}: {moved} points moved in {secs:.1} s");
                self.say(
                    format!(
                        "{name} Preview: {} Points Moved · {secs:.1} s · Apply Or Cancel",
                        thousands_of(moved)
                    ),
                    ctx,
                );
            }
        }
    }

    /// Takes back a Preview shown, and drops one running (F02: only when the
    /// shown preview is still the current top of history).
    fn cancel_smoothing(&mut self, denoise: bool) {
        self.slow(denoise).running = None;
        let mark = self.slow(denoise).mark.take();
        if std::mem::take(&mut self.slow(denoise).previewing) && mark == Some(self.model_state()) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Unsharp Mask's values and Preview, Apply, Cancel (Modify; forge-modify;
    /// a slow tool). It reshapes the whole active object — no selection scope,
    /// no handles (`unsharp_mask` takes the positions and triangles alone).
    fn unsharp_inputs(&mut self, ui: &mut Ui) {
        let before = self.settings.unsharp;
        let v = &mut self.settings.unsharp;
        ui.label("Unsharp Mask");
        egui::Grid::new("unsharp_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Smoothing");
                ui.add(number(&mut v.smoothing).range(0.0..=10.0).speed(0.0))
                    .on_hover_text("Blur Step Size · Larger Smooths More");
                ui.end_row();
                ui.label("Enhancement");
                ui.add(number(&mut v.amount).range(-1.0..=5.0).speed(0.0))
                    .on_hover_text("Above 0 Sharpens · 0 No Change · −1 The Smoothed Surface");
                ui.end_row();
            });
        if self.settings.unsharp != before {
            self.settings.save(&self.paths.config);
        }
        ui.weak("The Whole Active Object");
        let (running, previewing) = (
            self.unsharp_tool.running.is_some(),
            self.unsharp_tool.previewing,
        );
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Preview"),
                )
                .clicked()
            {
                self.start_unsharp(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.unsharp_tool.previewing = false;
                self.say("Unsharp Mask Applied".to_owned(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_unsharp();
            }
        });
        if running {
            ui.weak("Unsharp Masking…");
        }
    }

    /// Runs Unsharp Mask on a worker for Preview, taking back a Preview shown.
    fn start_unsharp(&mut self, ctx: &egui::Context) {
        self.cancel_unsharp();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let v = self.settings.unsharp;
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26): reshape it alone, lift
            // back. The engine returns new positions; build the `Edit` from the
            // position diff so it shows as one undo step. A solver error is
            // reported, not silently turned into an empty edit (F03).
            let mut failure = None;
            let edit = forge_mesh::scope::scoped_edit(&mesh, |m| {
                let positions = forge_modify::mesh_positions(m);
                let triangles = forge_modify::mesh_triangles(m);
                match forge_modify::unsharp_mask(&positions, &triangles, v.smoothing, v.amount) {
                    Ok(out) => {
                        let before = m.positions();
                        let moved = out
                            .iter()
                            .enumerate()
                            .filter_map(|(i, p)| {
                                let a = [p.x as f32, p.y as f32, p.z as f32];
                                (a != before[i]).then_some((i as u32, before[i], a))
                            })
                            .collect();
                        Edit {
                            moved,
                            ..Edit::default()
                        }
                    }
                    Err(e) => {
                        failure = Some(e.to_string());
                        Edit::default()
                    }
                }
            });
            let _ = send
                .send(failure.map_or_else(|| EditOutcome::from_edit(edit), EditOutcome::Failed));
            ctx2.request_repaint();
        });
        let token = self.job_token();
        self.unsharp_tool.running = Some((receive, token, std::time::Instant::now()));
    }

    /// Takes a finished Unsharp Preview: applied as one undo step (F02/F03).
    fn poll_unsharp(&mut self, ctx: &egui::Context) {
        let now = self.job_token();
        let Some(ready) = take_outcome(&mut self.unsharp_tool.running, now, ctx) else {
            return;
        };
        match ready {
            Ready::Stale => log::info!("unsharp: stale preview dropped"),
            Ready::Failed(why) => self.say(format!("Unsharp Mask Failed · {why}"), ctx),
            Ready::Unchanged => self.say("Unsharp Mask: Nothing Moved".into(), ctx),
            Ready::Changed(edit, secs) => {
                let moved = edit.moved.len();
                let history = &mut self.history;
                let applied = self.canvas.edit_mesh(|m| {
                    history.apply(m, *edit);
                    true
                });
                if applied {
                    self.mesh_edited();
                    self.unsharp_tool.previewing = true;
                    let at = self.model_state();
                    self.unsharp_tool.mark = Some(at);
                }
                log::info!("Unsharp Mask: {moved} points moved in {secs:.1} s");
                self.say(
                    format!(
                        "Unsharp Mask Preview: {} Points Moved · {secs:.1} s · Apply Or Cancel",
                        thousands_of(moved)
                    ),
                    ctx,
                );
            }
        }
    }

    /// Takes back an Unsharp Preview shown, and drops one running (F02).
    fn cancel_unsharp(&mut self) {
        self.unsharp_tool.running = None;
        let mark = self.unsharp_tool.mark.take();
        if std::mem::take(&mut self.unsharp_tool.previewing) && mark == Some(self.model_state()) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Deform's values and Preview, Apply, Cancel (Modify; forge-modify; a slow
    /// tool). A handle vertex group is pulled by a Move/Rotate/Scale, an
    /// optional anchor group is held, and the active object follows by ARAP or
    /// Laplacian surface editing.
    fn deform_inputs(&mut self, ui: &mut Ui) {
        let names: Vec<String> = self
            .canvas
            .mesh()
            .map(|m| m.vertex_groups().iter().map(|g| g.name.clone()).collect())
            .unwrap_or_default();
        ui.label("Deform");
        if names.is_empty() {
            ui.weak("Make a Vertex Group for the Handle First (Vertex Groups Tab)");
        }
        let before = self.settings.deform;
        let mut v = self.settings.deform;
        // Drop a stored pick that a group deletion has invalidated.
        let mut handle = self.deform_handle.filter(|&g| g < names.len());
        let mut anchor = self.deform_anchor.filter(|&g| g < names.len());
        egui::Grid::new("deform_inputs")
            .num_columns(4)
            .spacing([8.0, 6.0])
            .show(ui, |ui| {
                ui.label("Method");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut v.method, 0, "ARAP");
                    ui.selectable_value(&mut v.method, 1, "Laplacian Edit");
                });
                ui.end_row();
                ui.label("Handle Group");
                egui::ComboBox::from_id_salt("deform_handle")
                    .selected_text(match handle {
                        Some(i) => names[i].as_str(),
                        None => "(pick one)",
                    })
                    .show_ui(ui, |ui| {
                        for (i, n) in names.iter().enumerate() {
                            ui.selectable_value(&mut handle, Some(i), n.as_str());
                        }
                    });
                ui.end_row();
                ui.label("Anchor Group");
                egui::ComboBox::from_id_salt("deform_anchor")
                    .selected_text(match anchor {
                        Some(i) => names[i].as_str(),
                        None => "(none)",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut anchor, None, "(none)");
                        for (i, n) in names.iter().enumerate() {
                            ui.selectable_value(&mut anchor, Some(i), n.as_str());
                        }
                    });
                ui.end_row();
                ui.label("");
                for axis in ["X", "Y", "Z"] {
                    ui.label(axis);
                }
                ui.end_row();
                ui.label("Move (mm)");
                for k in 0..3 {
                    ui.add(number(&mut v.translate[k]).speed(0.0));
                }
                ui.end_row();
                ui.label("Rotate (°)");
                for k in 0..3 {
                    ui.add(number(&mut v.rotate[k]).range(-360.0..=360.0).speed(0.0));
                }
                ui.end_row();
                ui.label("Scale");
                for k in 0..3 {
                    ui.add(number(&mut v.scale[k]).range(0.0001..=10_000.0).speed(0.0));
                }
                ui.end_row();
                ui.label("Weight");
                ui.add(number(&mut v.weight).range(1.0..=1e9).speed(0.0))
                    .on_hover_text("How Hard The Handle And Anchor Are Held");
                ui.end_row();
                if v.method == 0 {
                    ui.label("Iterations");
                    ui.add(number(&mut v.iterations).range(1..=100).speed(0.0))
                        .on_hover_text("ARAP Local/Global Rounds");
                    ui.end_row();
                }
            });
        self.settings.deform = v;
        self.deform_handle = handle;
        self.deform_anchor = anchor;
        if v != before {
            self.settings.save(&self.paths.config);
        }
        ui.weak("Active Object · Handle Pulled, Anchor Held");
        let (running, previewing) = (
            self.deform_tool.running.is_some(),
            self.deform_tool.previewing,
        );
        let ready = self.canvas.mesh().is_some() && self.deform_handle.is_some();
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!running && ready, Button::new("Preview"))
                .clicked()
            {
                self.start_deform(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.deform_tool.previewing = false;
                self.say("Deform Applied".to_owned(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_deform();
            }
        });
        if running {
            ui.weak("Deforming…");
        }
    }

    /// Runs Deform on a worker for Preview, taking back a Preview shown.
    fn start_deform(&mut self, ctx: &egui::Context) {
        self.cancel_deform();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let Some(handle_g) = self.deform_handle else {
            return;
        };
        let anchor_g = self.deform_anchor;
        let v = self.settings.deform;
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // Scope to the active object (§2 item 26), whose vertex groups the
            // scope copies with remapped weights; build the Edit from the diff.
            // A failure (no handle group, singular solve) is reported (F03).
            let mut failure = None;
            let edit = forge_mesh::scope::scoped_edit(&mesh, |m| {
                match deform_edit(m, handle_g, anchor_g, &v) {
                    Ok(edit) => edit,
                    Err(why) => {
                        failure = Some(why);
                        Edit::default()
                    }
                }
            });
            let _ = send
                .send(failure.map_or_else(|| EditOutcome::from_edit(edit), EditOutcome::Failed));
            ctx2.request_repaint();
        });
        let token = self.job_token();
        self.deform_tool.running = Some((receive, token, std::time::Instant::now()));
    }

    /// Takes a finished Deform Preview: applied as one undo step (F02/F03).
    fn poll_deform(&mut self, ctx: &egui::Context) {
        let now = self.job_token();
        let Some(ready) = take_outcome(&mut self.deform_tool.running, now, ctx) else {
            return;
        };
        match ready {
            Ready::Stale => log::info!("deform: stale preview dropped"),
            Ready::Failed(why) => self.say(format!("Deform Failed · {why}"), ctx),
            Ready::Unchanged => self.say(
                "Deform: Nothing Moved · Pick A Handle Group, Or Add An Anchor".into(),
                ctx,
            ),
            Ready::Changed(edit, secs) => {
                let moved = edit.moved.len();
                let history = &mut self.history;
                let applied = self.canvas.edit_mesh(|m| {
                    history.apply(m, *edit);
                    true
                });
                if applied {
                    self.mesh_edited();
                    self.deform_tool.previewing = true;
                    let at = self.model_state();
                    self.deform_tool.mark = Some(at);
                }
                log::info!("Deform: {moved} points moved in {secs:.1} s");
                self.say(
                    format!(
                        "Deform Preview: {} Points Moved · {secs:.1} s · Apply Or Cancel",
                        thousands_of(moved)
                    ),
                    ctx,
                );
            }
        }
    }

    /// Takes back a Deform Preview shown, and drops one running (F02).
    fn cancel_deform(&mut self) {
        self.deform_tool.running = None;
        let mark = self.deform_tool.mark.take();
        if std::mem::take(&mut self.deform_tool.previewing) && mark == Some(self.model_state()) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// Merge Detail's values and Preview, Apply, Cancel (Modify; forge-modify;
    /// a slow tool). A donor object of the same topology grafts its shape or
    /// detail onto the active object; a boundary/anchor vertex group is held.
    fn merge_inputs(&mut self, ui: &mut Ui) {
        // Donor candidates (objects other than the active one) and groups.
        let (donors, names): (Vec<(u32, String)>, Vec<String>) = match self.canvas.mesh() {
            Some(m) => (
                (0..m.object_count() as u32)
                    .filter(|&o| o != m.active_object())
                    .map(|o| (o, m.object_label(o)))
                    .collect(),
                m.vertex_groups().iter().map(|g| g.name.clone()).collect(),
            ),
            None => (Vec::new(), Vec::new()),
        };
        ui.label("Merge Detail");
        if donors.is_empty() {
            ui.weak("Duplicate This Object and Edit the Copy to Make a Donor");
        }
        let before = self.settings.merge;
        let mut v = self.settings.merge;
        let mut donor = self
            .merge_donor
            .filter(|d| donors.iter().any(|(o, _)| o == d));
        let mut boundary = self.merge_boundary.filter(|&g| g < names.len());
        let donor_label =
            |d: Option<u32>| match d.and_then(|d| donors.iter().find(|(o, _)| *o == d)) {
                Some((_, n)) => n.as_str(),
                None => "(pick one)",
            };
        egui::Grid::new("merge_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Method");
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut v.method, 0, "Poisson Merge");
                    ui.selectable_value(&mut v.method, 1, "Detail Transfer");
                });
                ui.end_row();
                ui.label("Donor");
                egui::ComboBox::from_id_salt("merge_donor")
                    .selected_text(donor_label(donor))
                    .show_ui(ui, |ui| {
                        for (o, n) in &donors {
                            ui.selectable_value(&mut donor, Some(*o), n.as_str());
                        }
                    });
                ui.end_row();
                ui.label("Boundary / Anchor Group");
                egui::ComboBox::from_id_salt("merge_boundary")
                    .selected_text(match boundary {
                        Some(i) => names[i].as_str(),
                        None => "(pick one)",
                    })
                    .show_ui(ui, |ui| {
                        for (i, n) in names.iter().enumerate() {
                            ui.selectable_value(&mut boundary, Some(i), n.as_str());
                        }
                    });
                ui.end_row();
                ui.label("Weight");
                ui.add(number(&mut v.weight).range(1.0..=1e9).speed(0.0))
                    .on_hover_text("How Firmly The Boundary / Anchors Are Held");
                ui.end_row();
            });
        self.settings.merge = v;
        self.merge_donor = donor;
        self.merge_boundary = boundary;
        if v != before {
            self.settings.save(&self.paths.config);
        }
        ui.weak("Donor Grafted · Boundary Held · Same Topology (Duplicate Then Edit)");
        let (running, previewing) = (
            self.merge_tool.running.is_some(),
            self.merge_tool.previewing,
        );
        let ready = self.canvas.mesh().is_some()
            && self.merge_donor.is_some()
            && self.merge_boundary.is_some();
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!running && ready, Button::new("Preview"))
                .clicked()
            {
                self.start_merge(&ctx);
            }
            if ui
                .add_enabled(previewing && !running, Button::new("Apply"))
                .clicked()
            {
                self.merge_tool.previewing = false;
                self.say("Merge Detail Applied".to_owned(), &ctx);
            }
            if ui
                .add_enabled(previewing || running, Button::new("Cancel"))
                .clicked()
            {
                self.cancel_merge();
            }
        });
        if running {
            ui.weak("Merging…");
        }
    }

    /// Runs Merge Detail on a worker for Preview, taking back a Preview shown.
    fn start_merge(&mut self, ctx: &egui::Context) {
        self.cancel_merge();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let Some(donor) = self.merge_donor else {
            return;
        };
        let Some(boundary_g) = self.merge_boundary else {
            return;
        };
        let v = self.settings.merge;
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let outcome = match merge_edit(&mesh, donor, boundary_g, &v) {
                Ok(edit) => EditOutcome::from_edit(edit),
                Err(why) => EditOutcome::Failed(why),
            };
            let _ = send.send(outcome);
            ctx2.request_repaint();
        });
        let token = self.job_token();
        self.merge_tool.running = Some((receive, token, std::time::Instant::now()));
    }

    /// Takes a finished Merge Detail Preview: applied as one undo step (F02/F03).
    fn poll_merge(&mut self, ctx: &egui::Context) {
        let now = self.job_token();
        let Some(ready) = take_outcome(&mut self.merge_tool.running, now, ctx) else {
            return;
        };
        match ready {
            Ready::Stale => log::info!("merge: stale preview dropped"),
            Ready::Failed(why) => self.say(format!("Merge Detail Failed · {why}"), ctx),
            Ready::Unchanged => self.say("Merge Detail: Nothing Moved".into(), ctx),
            Ready::Changed(edit, secs) => {
                let moved = edit.moved.len();
                let history = &mut self.history;
                let applied = self.canvas.edit_mesh(|m| {
                    history.apply(m, *edit);
                    true
                });
                if applied {
                    self.mesh_edited();
                    self.merge_tool.previewing = true;
                    let at = self.model_state();
                    self.merge_tool.mark = Some(at);
                }
                log::info!("Merge Detail: {moved} points moved in {secs:.1} s");
                self.say(
                    format!(
                        "Merge Detail Preview: {} Points Moved · {secs:.1} s · Apply Or Cancel",
                        thousands_of(moved)
                    ),
                    ctx,
                );
            }
        }
    }

    /// Takes back a Merge Detail Preview shown, and drops one running (F02).
    fn cancel_merge(&mut self) {
        self.merge_tool.running = None;
        let mark = self.merge_tool.mark.take();
        if std::mem::take(&mut self.merge_tool.previewing) && mark == Some(self.model_state()) {
            let history = &mut self.history;
            if self.canvas.edit_mesh(|m| history.undo(m)) {
                self.mesh_edited();
            }
        }
    }

    /// The Thickness map's values (SD-MF-008): the Minimum, Measure, and
    /// the last measurement's summary.
    fn thickness_inputs(&mut self, ui: &mut Ui) {
        ui.label("Thickness");
        let mut minimum = self.thickness_minimum();
        egui::Grid::new("thickness_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                ui.label("Minimum (mm)");
                ui.add(number(&mut minimum).range(0.01..=1000.0).speed(0.0))
                    .on_hover_text(
                        "Red At Or Under This, Blue At Twice It · Faces Under It Get T Dots",
                    );
                ui.end_row();
            });
        if minimum != self.thickness_minimum() {
            self.thickness_minimum = Some(minimum);
        }
        let running = self.thickness_running.is_some();
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    !running && self.canvas.mesh().is_some(),
                    Button::new("Measure"),
                )
                .clicked()
            {
                self.start_thickness(ui.ctx());
            }
            if ui
                .add_enabled(self.thickness_summary.is_some(), Button::new("Hide"))
                .clicked()
            {
                self.hide_thickness();
            }
        });
        if running {
            ui.weak("Measuring…");
        } else if let Some(text) = &self.thickness_summary {
            ui.weak(text.clone());
        }
    }

    /// The wall in use (SD-MF-009): the part's profile's minimum wall,
    /// else Printer → Minimum Wall; `None` when neither is set.
    fn min_wall(&self) -> Option<f64> {
        wall_in_use(self.part_profile().as_ref(), self.settings.inspect.wall()).0
    }

    /// The part's profile's maximum wall, if it gives one (SD-MF-009).
    fn max_wall(&self) -> Option<f64> {
        self.part_profile()
            .and_then(|p| p.max_wall_mm)
            .filter(|w| *w > 0.0)
    }

    /// Where the wall in use comes from, as said beside it.
    fn wall_source(&self) -> String {
        wall_in_use(self.part_profile().as_ref(), self.settings.inspect.wall()).1
    }

    /// The part's material profile, from the file (SD-MF-021).
    fn part_profile(&self) -> Option<forge_io::suite::Profile> {
        self.files.current.as_ref()?.suite.as_ref()?.part()
    }

    /// The Inspector's values, Thin Faces at the wall in use.
    fn inspect_values(&self) -> forge_repair::inspect::Values {
        let mut v = self.settings.inspect.values();
        v.min_thickness = self.min_wall().unwrap_or(0.0);
        v
    }

    /// The Thickness Minimum: as typed, else the Minimum Wall, else 1 mm.
    fn thickness_minimum(&self) -> f64 {
        self.thickness_minimum.or(self.min_wall()).unwrap_or(1.0)
    }

    /// Measures the shown mesh's walls on a worker.
    fn start_thickness(&mut self, ctx: &egui::Context) {
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let minimum = self.thickness_minimum();
        let maximum = self.max_wall();
        let (send, receive) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            // The active object alone (§2 item 26): measured standing alone,
            // spread back to the whole mesh's numbering, the rest unshaded.
            let scoped = forge_mesh::scope::scope_target(&mesh)
                .and_then(|o| forge_mesh::scope::extract(&mesh, o));
            let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
            let values = forge_analyse::thickness::Values::for_walls(work, minimum, maximum);
            let mut t = forge_analyse::thickness::thickness(work, &values);
            if let Some(s) = &scoped {
                t.faces = s.full_face_array(&t.faces, mesh.face_count(), f64::NAN);
                t.points = s.full_point_array(&t.points, mesh.vertex_count(), f64::NAN);
            }
            let _ = send.send((t, values.lift));
            ctx2.request_repaint();
        });
        self.thickness_running = Some((
            receive,
            self.canvas.revision(),
            minimum,
            std::time::Instant::now(),
        ));
    }

    /// Takes a finished measurement: the map on the part, the thin faces
    /// as T dots, the summary.
    fn poll_thickness(&mut self, ctx: &egui::Context) {
        let Some((running, revision, minimum, started)) = &self.thickness_running else {
            return;
        };
        let Ok((t, lift)) = running.try_recv() else {
            return;
        };
        let (revision, minimum, secs) = (*revision, *minimum, started.elapsed().as_secs_f64());
        self.thickness_running = None;
        if revision != self.canvas.revision() || !self.thickness_open {
            return;
        }
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        use forge_analyse::thickness::shade;
        let map: Vec<f32> = t
            .points
            .iter()
            .map(|&d| shade(d, minimum, t.range))
            .collect();
        let maximum = self.max_wall();
        let thin = t.thin_faces(minimum);
        let mut marks = forge_repair::inspect::face_faults(mesh, Kind::ThinFaces, &thin);
        // Walls over the profile's maximum, W (SD-MF-009).
        let over = maximum.map(|m| (m, t.thick_area(mesh, m)));
        if let Some((m, _)) = over {
            marks.extend(forge_repair::inspect::face_faults(
                mesh,
                Kind::ThickWalls,
                &t.thick_faces(m),
            ));
        }
        // Above the lift the balls are not lifted: thick enough, not
        // measured, so said as over it (the lift the worker measured with:
        // the active object's alone when scoped).
        let reading = |v: f64| {
            if v >= lift * 0.95 {
                format!("Over {lift:.1}")
            } else {
                format!("{v:.2}")
            }
        };
        let text = format!(
            "Thinnest {} · Thickest {} · Mean {} mm · {:.1} mm² Under {minimum} mm · {secs:.1} s",
            reading(t.range.0),
            reading(t.range.1),
            reading(t.mean),
            t.thin_area(mesh, minimum).max(0.0)
        );
        let text = match over {
            Some((m, area)) => format!("{text} · {area:.1} mm² Over {m} mm"),
            None => text,
        };
        log::info!("thickness: {text}");
        self.faults.set_extra(marks);
        self.refresh_outlines();
        self.canvas.set_point_map(Some(map));
        self.thickness_summary = Some(text.clone());
        self.say(format!("Thickness: {text}"), ctx);
    }

    /// Takes the Thickness map and its dots away.
    fn hide_thickness(&mut self) {
        self.thickness_running = None;
        if self.thickness_summary.take().is_some() {
            self.canvas.set_point_map(None);
            self.faults.set_extra(Vec::new());
            self.refresh_outlines();
        }
    }

    /// The Curvature map (M08): mean or Gaussian curvature at every point,
    /// in the map colours; read-only, redrawn when the mesh or the mode
    /// changes.
    fn curvature_inputs(&mut self, ui: &mut Ui) {
        ui.label("Curvature Map");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.curvature_mode, CurvMode::Mean, "Mean");
            ui.selectable_value(&mut self.curvature_mode, CurvMode::Gaussian, "Gaussian");
        });
        let rev = self.canvas.revision();
        if self.canvas.mesh().is_none() {
            ui.weak("No mesh");
        } else if self.curvature_shown != Some((rev, self.curvature_mode)) {
            self.compute_curvature(rev);
        }
        if let Some(text) = &self.curvature_summary {
            ui.weak(text.clone());
        }
    }

    /// Draws the Curvature map for the active object (§2 item 26), spread
    /// back over the whole mesh's numbering, the rest unshaded.
    fn compute_curvature(&mut self, rev: u64) {
        let Some(mesh) = self.canvas.mesh() else {
            self.curvature_shown = None;
            self.curvature_summary = None;
            return;
        };
        let scoped =
            forge_mesh::scope::scope_target(mesh).and_then(|o| forge_mesh::scope::extract(mesh, o));
        let work = scoped.as_ref().map_or(mesh, |s| s.mesh());
        let c = forge_analyse::curvature::curvature(work);
        let (values, range, unit, name) = match self.curvature_mode {
            CurvMode::Mean => (&c.mean, c.mean_range, "1/mm", "Mean"),
            CurvMode::Gaussian => (&c.gaussian, c.gauss_range, "rad", "Gaussian"),
        };
        let full = match &scoped {
            Some(s) => s.full_point_array(values, mesh.vertex_count(), f64::NAN),
            None => values.clone(),
        };
        let map: Vec<f32> = full
            .iter()
            .map(|&v| forge_analyse::curvature::shade(v, range))
            .collect();
        let summary = format!("{name} · {:.4} to {:.4} {unit}", range.0, range.1);
        self.canvas.set_point_map(Some(map));
        self.curvature_summary = Some(summary);
        self.curvature_shown = Some((rev, self.curvature_mode));
    }

    /// Takes the Curvature map away.
    fn hide_curvature(&mut self) {
        if self.curvature_summary.take().is_some() {
            self.canvas.set_point_map(None);
        }
        self.curvature_shown = None;
    }

    /// The triangle-quality map (M08): the mean-ratio shape quality at every
    /// point (red worst, blue best); read-only, redrawn when the mesh
    /// changes.
    fn quality_inputs(&mut self, ui: &mut Ui) {
        ui.label("Triangle Quality");
        let rev = self.canvas.revision();
        if self.canvas.mesh().is_none() {
            ui.weak("No mesh");
        } else if self.quality_shown != Some(rev) {
            self.compute_quality(rev);
        }
        if let Some(text) = &self.quality_summary {
            ui.weak(text.clone());
        }
    }

    /// Draws the triangle-quality map for the active object (§2 item 26),
    /// spread back over the whole mesh's numbering.
    fn compute_quality(&mut self, rev: u64) {
        let Some(mesh) = self.canvas.mesh() else {
            self.quality_shown = None;
            self.quality_summary = None;
            return;
        };
        let scoped =
            forge_mesh::scope::scope_target(mesh).and_then(|o| forge_mesh::scope::extract(mesh, o));
        let work = scoped.as_ref().map_or(mesh, |s| s.mesh());
        let q = forge_analyse::quality::quality(work);
        let full = match &scoped {
            Some(s) => s.full_point_array(&q.points, mesh.vertex_count(), f64::NAN),
            None => q.points.clone(),
        };
        let map: Vec<f32> = full
            .iter()
            .map(|&v| forge_analyse::quality::shade(v))
            .collect();
        let summary = format!(
            "Worst {:.3} · Best {:.3} · Mean {:.3}",
            q.range.0, q.range.1, q.mean
        );
        self.canvas.set_point_map(Some(map));
        self.quality_summary = Some(summary);
        self.quality_shown = Some(rev);
    }

    /// Takes the triangle-quality map away.
    fn hide_quality(&mut self) {
        if self.quality_summary.take().is_some() {
            self.canvas.set_point_map(None);
        }
        self.quality_shown = None;
    }

    /// Compare (M08): the signed deviation of the active object from a chosen
    /// reference object, in the map colours; read-only, redrawn when the
    /// mesh or the reference changes. Needs a second object.
    fn compare_inputs(&mut self, ui: &mut Ui) {
        ui.label("Compare");
        let (count, active, labels) = match self.canvas.mesh() {
            Some(m) => (
                m.object_count(),
                m.active_object(),
                (0..m.object_count() as u32)
                    .map(|o| (o, m.object_label(o)))
                    .collect::<Vec<_>>(),
            ),
            None => {
                ui.weak("No mesh");
                return;
            }
        };
        if count < 2 {
            ui.weak("Needs A Second Object");
            if self.compare_summary.is_some() {
                self.hide_compare();
            }
            return;
        }
        let mut chosen = self
            .compare_ref
            .filter(|&o| o != active && (o as usize) < count)
            .unwrap_or_else(|| {
                labels
                    .iter()
                    .map(|(o, _)| *o)
                    .find(|&o| o != active)
                    .unwrap()
            });
        let selected = labels
            .iter()
            .find(|(o, _)| *o == chosen)
            .map_or_else(String::new, |(_, l)| l.clone());
        egui::ComboBox::from_label("Against")
            .selected_text(selected)
            .show_ui(ui, |ui| {
                for (o, label) in &labels {
                    if *o != active {
                        ui.selectable_value(&mut chosen, *o, label.clone());
                    }
                }
            });
        self.compare_ref = Some(chosen);
        let rev = self.canvas.revision();
        if self.compare_shown != Some((rev, chosen)) {
            self.compute_compare(rev, chosen);
        }
        if let Some(text) = &self.compare_summary {
            ui.weak(text.clone());
        }
    }

    /// Draws Compare: the active object against reference object `reference`,
    /// spread back over the whole mesh's numbering, the rest unshaded.
    fn compute_compare(&mut self, rev: u64, reference: u32) {
        let result = self.canvas.mesh().and_then(|mesh| {
            let active = mesh.active_object();
            let act = forge_mesh::scope::extract(mesh, active)?;
            let re = forge_mesh::scope::extract(mesh, reference)?;
            let cmp = forge_analyse::compare::compare(act.mesh(), re.mesh());
            let full = act.full_point_array(&cmp.points, mesh.vertex_count(), f64::NAN);
            let map: Vec<f32> = full
                .iter()
                .map(|&d| forge_analyse::compare::shade(d, cmp.span))
                .collect();
            let summary = format!(
                "Out +{:.3} · In {:.3} · RMS {:.3} mm",
                cmp.max_out, cmp.max_in, cmp.rms
            );
            Some((map, summary))
        });
        match result {
            Some((map, summary)) => {
                self.canvas.set_point_map(Some(map));
                self.compare_summary = Some(summary);
                self.compare_shown = Some((rev, reference));
            }
            None => {
                self.compare_shown = None;
                self.compare_summary = None;
            }
        }
    }

    /// Takes the Compare map away.
    fn hide_compare(&mut self) {
        if self.compare_summary.take().is_some() {
            self.canvas.set_point_map(None);
        }
        self.compare_shown = None;
    }

    /// Applies `edit`, a move of points, as one undo step.
    fn apply_move(&mut self, edit: Edit) {
        let history = &mut self.history;
        if self.canvas.edit_mesh(|m| {
            history.apply(m, edit);
            true
        }) {
            self.mesh_edited();
        }
    }

    /// Set Origin's choices (SD-MF-012 part two, Blender's five): a click
    /// runs one. Geometry to Origin moves the points, one undo step; the
    /// others move only the origin.
    fn set_origin_inputs(&mut self, ui: &mut Ui) {
        use crate::pivot::SetOrigin;
        ui.label("Set Origin");
        let o = self.canvas.origin();
        ui.weak(format!(
            "Origin X {:.3} · Y {:.3} · Z {:.3} mm",
            o[0], o[1], o[2]
        ));
        let mut chosen = None;
        for c in SetOrigin::ALL {
            let wide = Button::new(c.label()).min_size(Vec2::new(ui.available_width(), 0.0));
            if ui.add_enabled(self.canvas.mesh().is_some(), wide).clicked() {
                chosen = Some(c);
            }
        }
        let Some(c) = chosen else { return };
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        let at = crate::pivot::set_origin(mesh, c, self.canvas.origin(), self.canvas.cursor());
        match (c, at) {
            (SetOrigin::OriginToVolumeMass, None) => {
                self.say("The Volume Needs A Closed Mesh".into(), ui.ctx());
            }
            (_, None) => self.say("The Mesh Has No Faces".into(), ui.ctx()),
            (SetOrigin::GeometryToOrigin, Some(delta)) => {
                let points = crate::pivot::used_points(mesh);
                let edit = selection::move_edit(mesh, &points, delta);
                if !edit.is_empty() {
                    self.apply_move(edit);
                }
            }
            (_, Some(at)) => self.canvas.set_origin(at),
        }
    }

    /// The 3D cursor's fields (mm) and its snap items (SD-MF-012 part
    /// two); what cannot run now is greyed.
    fn cursor_inputs(&mut self, ui: &mut Ui) {
        use crate::pivot::Snap;
        ui.label("3D Cursor");
        let mut at = self.canvas.cursor();
        egui::Grid::new("cursor_inputs")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                for (k, name) in ["X (mm)", "Y (mm)", "Z (mm)"].iter().enumerate() {
                    ui.label(*name);
                    ui.add(number(&mut at[k]).speed(0.0));
                    ui.end_row();
                }
            });
        if at != self.canvas.cursor() {
            self.canvas.set_cursor(at);
        }
        for s in Snap::ALL {
            let wide = Button::new(s.label()).min_size(Vec2::new(ui.available_width(), 0.0));
            if ui.add_enabled(self.canvas.can_snap(s), wide).clicked() {
                self.canvas.snap(s);
            }
        }
        ui.weak("Shift + Right-Click Places It · Shift+S Opens Its Pie");
    }

    fn mesh_edited(&mut self) {
        self.files.saved = false;
        // The Thickness map is for the mesh as it was.
        self.thickness_summary = None;
        self.faults.set_extra(Vec::new());
        self.faults.set_check(Vec::new());
        self.surface.running = None;
        self.canvas.set_overlay(Vec::new());
        self.fuse.loose = self.canvas.mesh().map_or(0, |m| m.loose_point_count());
        self.inspect_again();
    }

    /// Puts `text` on the status line now.
    /// Ctrl+Z undoes and Ctrl+Y redoes, one step a press, when there is a
    /// step to take and no value box has the keyboard (Overwatch, Tuesday
    /// 10 November 2026).
    fn undo_keys(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let (undo, redo) = ctx.input_mut(|i| {
            (
                i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z),
                i.consume_key(egui::Modifiers::COMMAND, egui::Key::Y),
            )
        });
        if undo && self.history.can_undo() {
            self.run(Command::Undo);
        }
        if redo && self.history.can_redo() {
            self.run(Command::Redo);
        }
    }

    /// Runs the command bound to a pressed key chord (M18, 0.0.214). After
    /// [`Self::undo_keys`], so the reserved Undo / Redo shortcuts win; skipped
    /// while a field wants the keyboard. A chord's modifiers must match
    /// exactly (so Ctrl+D does not fire on Ctrl+Shift+D), with the user's
    /// `ctrl` taken as the platform command key.
    fn chord_keys(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let fired = ctx.input_mut(|i| {
            for (action, chord) in self.settings.keys.chords() {
                let Some(key) = egui::Key::from_name(&chord.key) else {
                    continue;
                };
                let want = egui::Modifiers {
                    alt: chord.alt,
                    ctrl: false,
                    shift: chord.shift,
                    mac_cmd: false,
                    command: chord.ctrl,
                };
                let hit = i.events.iter().position(|event| {
                    matches!(event, egui::Event::Key {
                        key: k, pressed: true, repeat: false, modifiers: m, ..
                    } if *k == key && m.matches_exact(want))
                });
                if let Some(pos) = hit {
                    i.events.remove(pos);
                    return commands::command(action);
                }
            }
            None
        });
        if let Some(cmd) = fired {
            self.run(cmd);
        }
    }

    /// Records the next key press as the chord for `self.capturing_chord`'s
    /// action. A bindable chord (at least one modifier, a known key, not
    /// reserved) is bound through `set_chord` and stops capture; Esc cancels;
    /// any other key press (a bare key, a reserved or unknown key) stops
    /// capture without binding. The event is consumed either way. Pressing
    /// modifiers alone sends no key event, so capture stays armed.
    fn capture_chord(&mut self, ctx: &egui::Context) {
        let Some(action) = self.capturing_chord.clone() else {
            return;
        };
        let outcome = ctx.input_mut(|i| {
            let pos = i.events.iter().position(|event| {
                matches!(
                    event,
                    egui::Event::Key {
                        pressed: true,
                        repeat: false,
                        ..
                    }
                )
            })?;
            let egui::Event::Key { key, modifiers, .. } = i.events.remove(pos) else {
                unreachable!("position matched a key press");
            };
            Some((key, modifiers))
        });
        let Some((key, modifiers)) = outcome else {
            return;
        };
        self.capturing_chord = None;
        if key == egui::Key::Escape && modifiers.is_none() {
            return;
        }
        let chord = keys::Chord {
            ctrl: modifiers.command,
            shift: modifiers.shift,
            alt: modifiers.alt,
            key: key.name().to_string(),
        };
        if chord.is_bindable() {
            self.settings.keys.set_chord(&action, Some(chord));
            self.settings.save(&self.paths.config);
        }
    }

    fn say(&mut self, text: String, ctx: &egui::Context) {
        self.message = Some((text, ctx.input(|i| i.time)));
    }

    /// Runs the checks on the shown mesh again.
    fn inspect_again(&mut self) {
        if !self.faults.inspected {
            return;
        }
        if let Some(mesh) = self.canvas.mesh() {
            self.faults.start(mesh, self.inspect_values());
        }
    }

    /// Sends the fault outlines to the canvas, or none with the dots hidden.
    fn refresh_outlines(&mut self) {
        let lines = if self.settings.show_fault_dots {
            self.faults.outlines()
        } else {
            Vec::new()
        };
        self.canvas.set_overlay(lines);
    }

    // ----- panels and toolbars -----------------------------------------------

    /// Tab `tab`'s panel: the tab's own groups, scrolling, then the Select
    /// group pinned at its foot, just above Operation Inputs, so it never
    /// scrolls away (Overwatch, Tuesday 10 November 2026). The Select
    /// group's height is taken from the frame before.
    /// Whether the Vertex Groups tab's panel is open.
    fn vgroups_tab_open(&self) -> bool {
        self.settings.panel_open
            && TABS
                .get(usize::from(self.tab()))
                .is_some_and(|t| t.name == commands::VERTEX_GROUPS)
    }

    /// The Vertex Groups tab's panel (`vgroups.rs`).
    fn vgroups_panel(&mut self, ui: &mut Ui) {
        ui.label("Vertex Groups");
        let Some(mesh) = self.canvas.mesh() else {
            ui.weak("No Mesh");
            return;
        };
        let mut weight = self.settings.group_weight;
        let out = self.vgroups.show(ui, mesh, &mut weight);
        if weight != self.settings.group_weight {
            self.settings.group_weight = weight;
            self.settings.save(&self.paths.config);
        }
        if let Some(text) = out.message {
            let ctx = ui.ctx().clone();
            self.say(text.into(), &ctx);
        }
        if let Some(edit) = out.edit {
            self.group_edit(edit);
        }
        if let Some(flips) = out.flips {
            self.select_edit(flips);
        }
    }

    /// The procedure on the bottom line while the Vertex Groups tab is
    /// open (`UI_STANDARD.md` §1.1): put again when it changes, or when the
    /// line has cleared.
    fn vgroup_hint_line(&mut self, ctx: &egui::Context) {
        if !self.vgroups_tab_open() {
            self.vgroup_hint = None;
            return;
        }
        let Some(mesh) = self.canvas.mesh() else {
            return;
        };
        self.vgroups.fit(mesh);
        let hint = self.vgroups.hint(mesh);
        if self.vgroup_hint != Some(hint) || self.message.is_none() {
            self.vgroup_hint = Some(hint);
            if self
                .message
                .as_ref()
                .is_none_or(|(m, _)| m != crate::vgroups::LOCKED || hint == crate::vgroups::LOCKED)
            {
                self.say(hint.into(), ctx);
            }
        }
    }

    fn panel_contents(&mut self, ui: &mut Ui, tab: usize) {
        let id = egui::Id::new("select_group_height");
        let select_height: f32 = ui.ctx().data(|d| d.get_temp(id)).unwrap_or(0.0);
        let room = (ui.available_height() - select_height - 8.0).max(60.0);
        ScrollArea::vertical()
            .max_height(room)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if self.customising {
                    ui.horizontal(|ui| {
                        ui.strong("Customising toolbars");
                        if ui.button("Done").clicked() {
                            self.customising = false;
                        }
                    });
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new(
                                "Drag buttons to reorder or move them; drag to Hidden to remove.",
                            )
                            .small(),
                        )
                        .wrap(),
                    );
                    ui.add_space(4.0);
                }
                if TABS[tab].name == commands::VERTEX_GROUPS && !self.customising {
                    self.vgroups_panel(ui);
                } else {
                    self.layout_groups(ui, tab + 1);
                }
            });
        ui.separator();
        let top = ui.cursor().top();
        self.layout_groups(ui, 0);
        let used = ui.cursor().top() - top;
        if (used - select_height).abs() > 0.5 {
            ui.ctx().data_mut(|d| d.insert_temp(id, used));
            ui.ctx().request_repaint();
        }
    }

    /// The groups of panel layout `layout`, with their customising controls.
    fn layout_groups(&mut self, ui: &mut Ui, layout: usize) {
        let mut change = None;
        let groups = self.layouts[layout].groups.clone();
        let count = groups.len();
        for (gi, group) in groups.iter().enumerate() {
            if group.floating.is_some() || (group.tools.is_empty() && !self.customising) {
                continue;
            }
            self.group_header(ui, gi, count, group, &mut change);
            self.group_buttons(ui, gi, group, &mut change);
            ui.add_space(4.0);
        }
        if self.customising {
            self.hidden_tray(ui, layout, &mut change);
        }
        if let Some(c) = change {
            self.change_panel(layout, c);
        }
    }

    /// A group's title, with Up / Down / Float while customising.
    fn group_header(
        &mut self,
        ui: &mut Ui,
        gi: usize,
        count: usize,
        group: &GroupLayout,
        change: &mut Option<PanelChange>,
    ) {
        if !self.customising {
            group_title(ui, &group.title);
            return;
        }
        ui.horizontal(|ui| {
            group_title(ui, &group.title);
            if ui.add_enabled(gi > 0, Button::new("Up").small()).clicked() {
                *change = Some(PanelChange::Shift(gi, -1));
            }
            if ui
                .add_enabled(gi + 1 < count, Button::new("Down").small())
                .clicked()
            {
                *change = Some(PanelChange::Shift(gi, 1));
            }
            if ui
                .add_enabled(!group.tools.is_empty(), Button::new("Float").small())
                .on_hover_text("Float this group over the canvas as a toolbar")
                .clicked()
            {
                let step = gi as f32 * FLOAT_STAGGER;
                *change = Some(PanelChange::Float(
                    gi,
                    Some([FLOAT_X + step, FLOAT_Y + step]),
                ));
            }
        });
    }

    /// A group's buttons. While customising, each button can be dragged, and
    /// dropping a button on another inserts it before that one; dropping on
    /// the group's empty space appends it.
    fn group_buttons(
        &mut self,
        ui: &mut Ui,
        gi: usize,
        group: &GroupLayout,
        change: &mut Option<PanelChange>,
    ) {
        let area = ui
            .horizontal_wrapped(|ui| {
                if group.tools.is_empty() {
                    ui.weak("(drop buttons here)");
                }
                for (ti, name) in group.tools.iter().enumerate() {
                    let Some(slot) = commands::find_slot(name) else {
                        continue;
                    };
                    if self.customising {
                        let resp = draggable_button(ui, slot);
                        if let Some(p) = resp.dnd_release_payload::<DragTool>()
                            && p.0 != *name
                        {
                            *change = Some(PanelChange::Move(p.0.clone(), gi, Some(ti)));
                        }
                    } else {
                        self.tool_button(ui, slot);
                    }
                }
            })
            .response;
        if self.customising
            && change.is_none()
            && let Some(p) = area.dnd_release_payload::<DragTool>()
        {
            *change = Some(PanelChange::Move(p.0.clone(), gi, None));
        }
    }

    /// The tray of layout `layout`'s hidden buttons shown while customising:
    /// drop a button here to hide it, drag one out to add it to a group.
    fn hidden_tray(&mut self, ui: &mut Ui, layout: usize, change: &mut Option<PanelChange>) {
        ui.small(if layout == 0 {
            "Hidden (Select)"
        } else {
            "Hidden"
        });
        let hidden = self.layouts[layout].hidden.clone();
        let frame = egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_min_size(Vec2::new(ui.available_width(), TOOL_BUTTON_SIZE));
            ui.horizontal_wrapped(|ui| {
                if hidden.is_empty() {
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new("Drag buttons here to hide them.").weak(),
                        )
                        .wrap(),
                    );
                }
                for name in &hidden {
                    if let Some(slot) = commands::find_slot(name) {
                        draggable_button(ui, slot);
                    }
                }
            });
        });
        if change.is_none()
            && let Some(p) = frame.response.dnd_release_payload::<DragTool>()
        {
            *change = Some(PanelChange::Hide(p.0.clone()));
        }
    }

    /// Groups floating over the canvas, as small toolbars, from every layout.
    /// Their positions are saved when moved; while customising they also take
    /// dropped buttons and can be docked back.
    fn floating_toolbars(&mut self, ui: &mut Ui) {
        let ctx = ui.ctx().clone();
        for tab in 0..self.layouts.len() {
            let groups = self.layouts[tab].groups.clone();
            let mut change = None;
            let mut moved = None;
            for (gi, group) in groups.iter().enumerate() {
                let Some(pos) = group.floating else { continue };
                let shown = egui::Window::new(&group.title)
                    .id(egui::Id::new(("floating_group", tab, &group.title)))
                    .default_pos(egui::pos2(pos[0], pos[1]))
                    .resizable(false)
                    .collapsible(false)
                    .default_width(FLOAT_WIDTH)
                    .show(&ctx, |ui| {
                        ui.set_max_width(FLOAT_WIDTH);
                        if self.customising && ui.small_button("Dock").clicked() {
                            change = Some(PanelChange::Float(gi, None));
                        }
                        self.group_buttons(ui, gi, group, &mut change);
                    });
                if let Some(shown) = shown {
                    let at = shown.response.rect.min;
                    let released = ctx.input(|i| i.pointer.any_released());
                    if released && ((at.x - pos[0]).abs() > 0.5 || (at.y - pos[1]).abs() > 0.5) {
                        moved = Some((gi, [at.x, at.y]));
                    }
                }
            }
            if let Some(c) = change {
                self.change_panel(tab, c);
            } else if let Some((gi, p)) = moved {
                self.change_panel(tab, PanelChange::Float(gi, Some(p)));
            }
        }
    }

    /// A panel button showing the tool's icon (or its short label if it has
    /// none). Tools not built yet are greyed.
    fn tool_button(&mut self, ui: &mut Ui, slot: &ToolSlot) {
        let size = Vec2::splat(TOOL_BUTTON_SIZE);
        let command = commands::command(slot.name);
        let nav = self.canvas.nav_tool();
        let active = match command {
            Some(Command::Orbit) => nav == NavTool::Orbit,
            Some(Command::Pan) => nav == NavTool::Pan,
            Some(Command::Zoom) => nav == NavTool::Zoom,
            Some(Command::Inspect) => self.faults.open,
            Some(Command::SurfaceCheck) => self.surface.open,
            Some(Command::Remesh) => self.remesh.open,
            Some(Command::Fuse) => self.fuse.step == Some(Step::Weld),
            Some(Command::ImproveTriangles) => self.fuse.step == Some(Step::Improve),
            Some(Command::MakePlanar) => {
                self.fuse.step == Some(Step::Planar) && !self.fuse.split_only
            }
            Some(Command::SplitNonPlanar) => {
                self.fuse.step == Some(Step::Planar) && self.fuse.split_only
            }
            Some(Command::RemoveSmall) => self.fuse.step == Some(Step::RemoveSmall),
            Some(Command::SelectKind(kind)) => self.canvas.select_kind() == kind,
            Some(Command::Groups) => self.vgroups_tab_open(),
            Some(Command::Voxel) => self.voxel.open && self.voxel.mode.is_none(),
            Some(
                c @ (Command::AlphaWrap
                | Command::SimplifyPoints
                | Command::RemoveOutliers
                | Command::EstimateNormals
                | Command::ScreenedPoisson),
            ) => self.voxel.open && self.voxel.mode == Some(c),
            Some(Command::Hollow) => self.hollow.open,
            Some(Command::ThickenWalls) => self.thicken.open,
            Some(Command::ThickenShell) => self.shell.open,
            Some(Command::Thickness) => self.thickness_open,
            Some(Command::CurvatureMap) => self.curvature_open,
            Some(Command::TriangleQuality) => self.quality_open,
            Some(Command::Measure) => self.measure_open,
            Some(Command::Section) => self.section_open,
            Some(Command::Compare) => self.compare_open,
            Some(Command::Smooth) => self.smooth_tool.open,
            Some(Command::UnsharpMask) => self.unsharp_tool.open,
            Some(Command::Deform) => self.deform_tool.open,
            Some(Command::MergeDetail) => self.merge_tool.open,
            Some(Command::Transform) => self.transform_open,
            Some(Command::PlaneCut) => self.plane_cut_open,
            Some(Command::Mirror) => self.mirror_open,
            Some(Command::EraseFill) => self.erase_fill_open,
            Some(Command::MergeFlat) => self.merge_flat_open,
            Some(Command::Bridge) => self.bridge_open,
            Some(Command::Project) => self.project_tool.open,
            Some(Command::Decimate) => self.decimate_open,
            Some(Command::Paths) => self.canvas.guides.open && !self.canvas.guides.move_poles,
            Some(Command::MovePoles) => self.canvas.guides.open && self.canvas.guides.move_poles,
            Some(Command::Brush) => self.canvas.brush.open,
            Some(Command::Features) => self.features.open,
            Some(Command::Subdivide) => self.subdivide_open,
            Some(Command::TrisToQuads) => self.tris_quads_open,
            Some(Command::QuadRemesh) => self.quad_remesh_open,
            Some(Command::DrawQuads) => self.draw_quads_open,
            Some(Command::PatchFill) => self.canvas.patch_source().is_some(),
            Some(cmd @ (Command::GridStrokes | Command::Contours | Command::StripFromStroke)) => {
                self.canvas.stroke_tool() == Some(cmd)
            }
            Some(
                cmd @ (Command::SlideLoop
                | Command::PoleMove
                | Command::DivideEdges
                | Command::InsertLoop
                | Command::RelaxOnSurface),
            ) => self
                .slide
                .as_ref()
                .is_some_and(|tool| tool.command() == cmd),
            Some(Command::Align) => self.align_open,
            Some(Command::SelectByCondition) => self.select_by_condition_open,
            Some(Command::Denoise) => self.denoise_tool.open,
            Some(Command::SetOrigin) => self.origin_open,
            Some(Command::Cursor) => self.cursor_open,
            Some(Command::Select(tool)) => self.canvas.select_tool() == Some(tool),
            Some(
                Command::Undo
                | Command::Redo
                | Command::SelectAll
                | Command::SelectNone
                | Command::Invert
                | Command::Grow
                | Command::Shrink
                | Command::SelectConnected
                | Command::Delete
                | Command::MakeFace
                | Command::Merge
                | Command::RotateEdge
                | Command::Dissolve
                | Command::SeparateShells
                | Command::SeparateSelection
                | Command::Hide
                | Command::Show
                | Command::Duplicate
                | Command::Combine,
            ) => false,
            None => false,
        };
        let has_icon = icons::NAMES.contains(&slot.name);
        let label = if has_icon { "" } else { slot.short };
        // While Fuse is open, other tools wait; Undo and Redo only when
        // there is something to take back or bring back.
        let enabled = match command {
            None => false,
            Some(Command::Undo) => self.history.can_undo(),
            Some(Command::Redo) => self.history.can_redo(),
            Some(
                Command::Fuse
                | Command::RemoveSmall
                | Command::ImproveTriangles
                | Command::MakePlanar
                | Command::SplitNonPlanar,
            ) => self.canvas.mesh().is_some(),
            // Selecting and grouping go on beside an open Fuse step, so a
            // fault can be repaired by hand without losing it.
            Some(
                Command::SelectKind(_)
                | Command::Select(_)
                | Command::SelectAll
                | Command::SelectNone
                | Command::Invert
                | Command::Grow
                | Command::Shrink
                | Command::SelectConnected
                | Command::Groups,
            ) => true,
            Some(_) => !self.fuse.open(),
        };
        let response = ui.add_enabled(enabled, Button::new(label).min_size(size).selected(active));
        if has_icon {
            let base = ui.visuals().widgets.inactive.fg_stroke.color;
            let color = if enabled {
                base
            } else {
                base.gamma_multiply(0.4)
            };
            icons::paint(ui.painter(), response.rect, slot.name, color);
        }
        match command {
            Some(command) => {
                if response.on_hover_text(slot.name).clicked() {
                    self.run(command);
                }
            }
            None => {
                response.on_disabled_hover_text(format!("{} — not available yet", slot.name));
            }
        }
    }

    // A new edit must not bury a preview that still needs rollback.
    fn has_pending_preview(&self) -> bool {
        self.hollow.previewing
            || self.thicken.previewing
            || self.shell.previewing
            || self.remesh.previewing
            || self.quad_remesh_previewing
            || self.smooth_tool.previewing
            || self.denoise_tool.previewing
            || self.unsharp_tool.previewing
            || self.deform_tool.previewing
            || self.merge_tool.previewing
            || self.project_tool.previewing
            || self.decimate_previewing
            || self.subdivide_previewing
            || self.tris_quads_previewing
            || self.align_preview.is_some()
            || self.transform_preview.is_some()
            || self.plane_cut_preview.is_some()
            || self.mirror_preview.is_some()
            || self.erase_fill_preview.is_some()
            || self.merge_flat_preview.is_some()
            || self.bridge_preview.is_some()
    }

    /// Carries out a tool's command.
    fn run(&mut self, command: Command) {
        if self.canvas.patch_source().is_some() {
            match command {
                Command::Undo | Command::PatchFill => {
                    self.canvas.close_patch();
                    return;
                }
                Command::Orbit | Command::Pan | Command::Zoom => {}
                _ => {
                    self.message = Some(("Apply or cancel Patch Fill first".into(), self.now));
                    return;
                }
            }
        }
        if self.canvas.strip_source().is_some() {
            match command {
                Command::Undo => {
                    self.canvas.strip_undo();
                    return;
                }
                cmd if self.canvas.stroke_tool() == Some(cmd) => {
                    self.canvas.close_strip();
                    return;
                }
                Command::Orbit | Command::Pan | Command::Zoom => {}
                _ => {
                    self.message =
                        Some(("Apply or cancel the current strokes first".into(), self.now));
                    return;
                }
            }
        }
        if self.slide.is_some() && !matches!(command, Command::Orbit | Command::Pan | Command::Zoom)
        {
            let same = self
                .slide
                .as_ref()
                .is_some_and(|tool| tool.command() == command);
            self.cancel_slide();
            if same {
                return;
            }
        }
        if self.voxel.open
            && !matches!(
                command,
                Command::Voxel
                    | Command::AlphaWrap
                    | Command::SimplifyPoints
                    | Command::RemoveOutliers
                    | Command::EstimateNormals
                    | Command::ScreenedPoisson
                    | Command::Orbit
                    | Command::Pan
                    | Command::Zoom
            )
        {
            self.reset_voxel();
        }
        if (self.canvas.brush.open || self.canvas.guides.open)
            && matches!(
                command,
                Command::SelectKind(_)
                    | Command::DrawQuads
                    | Command::PatchFill
                    | Command::Contours
                    | Command::GridStrokes
                    | Command::StripFromStroke
                    | Command::SlideLoop
                    | Command::PoleMove
                    | Command::InsertLoop
                    | Command::RelaxOnSurface
                    | Command::DivideEdges
                    | Command::Hide
                    | Command::Show
                    | Command::Duplicate
                    | Command::MakePlanar
                    | Command::SplitNonPlanar
                    | Command::ImproveTriangles
                    | Command::Select(_)
                    | Command::Measure
                    | Command::Thickness
                    | Command::CurvatureMap
                    | Command::TriangleQuality
                    | Command::Compare
                    | Command::Voxel
                    | Command::AlphaWrap
                    | Command::SimplifyPoints
                    | Command::RemoveOutliers
                    | Command::EstimateNormals
                    | Command::ScreenedPoisson
                    | Command::Hollow
            )
        {
            if self.canvas.brush.open {
                self.canvas.toggle_brush();
            }
            self.canvas.guides.open = false;
        }
        let tool = match command {
            Command::Orbit => NavTool::Orbit,
            Command::Pan => NavTool::Pan,
            Command::Zoom => NavTool::Zoom,
            Command::Inspect => {
                // Opening runs the checks again; clicking again closes
                // its values.
                self.faults.open = !self.faults.open;
                if self.faults.open {
                    self.faults.inspected = true;
                    self.inspect_again();
                }
                return;
            }
            Command::SurfaceCheck => {
                self.surface.open = !self.surface.open;
                return;
            }
            Command::Remesh => {
                self.remesh.open = !self.remesh.open;
                return;
            }
            Command::Fuse
            | Command::RemoveSmall
            | Command::ImproveTriangles
            | Command::MakePlanar
            | Command::SplitNonPlanar => {
                let step = match command {
                    Command::Fuse => Step::Weld,
                    Command::RemoveSmall => Step::RemoveSmall,
                    Command::ImproveTriangles => Step::Improve,
                    Command::MakePlanar | Command::SplitNonPlanar => Step::Planar,
                    _ => unreachable!(),
                };
                let split_only = command == Command::SplitNonPlanar;
                if self.fuse.step == Some(step) && self.fuse.split_only == split_only {
                    self.close_fuse();
                    self.faults.show_only(None);
                    self.refresh_outlines();
                } else if self.has_pending_preview() || self.resolving.is_some() {
                    self.message = Some(("Finish The Current Operation First".into(), self.now));
                } else if self.canvas.mesh().is_some() && !self.faults.inspected {
                    self.message = Some(("Run Inspect First".into(), self.now));
                } else if self.canvas.mesh().is_some() {
                    self.open_step(step);
                    self.fuse.split_only = split_only;
                }
                return;
            }
            Command::SelectKind(kind) => {
                let flips = self
                    .canvas
                    .mesh()
                    .map(|m| selection::switch(m, kind))
                    .unwrap_or_default();
                self.select_edit(flips);
                self.canvas.set_select_kind(kind);
                if self.canvas.select_tool().is_none() {
                    self.canvas.toggle_select(SelectTool::Tweak);
                }
                return;
            }
            Command::Groups => {
                // Opens the Vertex Groups tab (SD-MF-014).
                if let Some(t) = TABS.iter().position(|t| t.name == commands::VERTEX_GROUPS) {
                    let now = self.now;
                    self.open_tab_panel(t as u8, now);
                }
                return;
            }
            Command::Align => {
                if self.align_open {
                    self.take_back_align();
                }
                self.align_open = !self.align_open;
                return;
            }
            Command::SelectByCondition => {
                self.select_by_condition_open = !self.select_by_condition_open;
                return;
            }
            Command::Decimate => {
                if self.decimate_open {
                    self.cancel_decimate();
                }
                self.decimate_open = !self.decimate_open;
                return;
            }
            Command::MovePoles => {
                self.canvas
                    .toggle_guide_tool(self.settings.path_reach, true);
                return;
            }
            Command::Paths => {
                self.canvas.guides.preview.show_poles = self.settings.show_poles;
                self.canvas.guides.preview.enabled = self.settings.direction_preview;
                self.canvas.toggle_paths(self.settings.path_reach);
                return;
            }
            Command::Brush => {
                self.canvas.toggle_brush();
                return;
            }
            Command::Features => {
                self.features.open = !self.features.open;
                return;
            }
            Command::Subdivide => {
                if self.subdivide_open {
                    self.cancel_subdivide();
                }
                self.subdivide_open = !self.subdivide_open;
                return;
            }
            Command::TrisToQuads => {
                if self.tris_quads_open {
                    self.cancel_tris_quads();
                }
                self.tris_quads_open = !self.tris_quads_open;
                return;
            }
            Command::QuadRemesh => {
                if self.quad_remesh_open {
                    self.cancel_quad_remesh();
                }
                self.quad_remesh_open = !self.quad_remesh_open;
                return;
            }
            Command::Project => {
                if self.project_tool.open {
                    self.cancel_project();
                }
                self.project_tool.open = !self.project_tool.open;
                return;
            }
            Command::Transform => {
                if self.transform_open {
                    self.take_back_transform();
                }
                self.transform_open = !self.transform_open;
                return;
            }
            Command::PlaneCut => {
                if self.plane_cut_open {
                    self.take_back_plane_cut();
                    self.plane_cut_faces = None;
                    self.plane_cut_open = false;
                } else {
                    // Snapshot the selected faces to cut (fixed while open), as
                    // Erase does; none selected means the whole active object.
                    let sel: Vec<u32> = self
                        .canvas
                        .mesh()
                        .map(|m| {
                            (0..m.face_count() as u32)
                                .filter(|&f| m.is_live(f as usize) && m.is_selected(f as usize))
                                .collect()
                        })
                        .unwrap_or_default();
                    self.plane_cut_faces = (!sel.is_empty()).then_some(sel);
                    self.plane_cut_open = true;
                    self.preview_plane_cut();
                }
                return;
            }
            Command::Mirror => {
                if self.mirror_open {
                    self.take_back_mirror();
                    self.mirror_faces = None;
                    self.mirror_open = false;
                } else {
                    // Snapshot the selected faces to mirror (fixed while open), as
                    // Plane Cut does; none selected means the whole active object.
                    let sel: Vec<u32> = self
                        .canvas
                        .mesh()
                        .map(|m| {
                            (0..m.face_count() as u32)
                                .filter(|&f| m.is_live(f as usize) && m.is_selected(f as usize))
                                .collect()
                        })
                        .unwrap_or_default();
                    self.mirror_faces = (!sel.is_empty()).then_some(sel);
                    self.mirror_open = true;
                    self.preview_mirror();
                }
                return;
            }
            Command::DrawQuads => {
                if !self.draw_quads_open {
                    if self.fuse.open() || self.has_pending_preview() {
                        self.message =
                            Some(("Apply or cancel the current preview first".into(), self.now));
                        return;
                    }
                    self.hollow.placing = false;
                    self.measure_open = false;
                    self.canvas.set_measuring(false);
                }
                self.draw_quads_open = !self.draw_quads_open;
                self.canvas.set_drawing_quads(self.draw_quads_open);
                return;
            }
            Command::PatchFill
            | Command::Contours
            | Command::GridStrokes
            | Command::StripFromStroke => {
                if self.fuse.open()
                    || self.has_pending_preview()
                    || self.canvas.draw_quads_tally() != (0, 0)
                {
                    self.message = Some((
                        "Finish the current preview or drawing first".into(),
                        self.now,
                    ));
                    return;
                }
                let state = self.model_state();
                let opened = if command == Command::PatchFill {
                    self.reference
                        .as_deref()
                        .ok_or("Open a reference mesh first")
                        .and_then(|r| self.canvas.open_patch(state, r))
                } else if command == Command::Contours {
                    self.canvas.open_contours(state)
                } else if command == Command::GridStrokes {
                    self.canvas.open_grid(state)
                } else {
                    self.canvas.open_strip(state)
                };
                match opened {
                    Ok(()) => {
                        self.measure_open = false;
                        self.canvas.set_measuring(false);
                        self.draw_quads_open = false;
                        self.canvas.set_drawing_quads(false);
                    }
                    Err(e) => self.message = Some((e.into(), self.now)),
                }
                return;
            }
            Command::SlideLoop
            | Command::PoleMove
            | Command::DivideEdges
            | Command::InsertLoop
            | Command::RelaxOnSurface => {
                self.open_slide(command);
                return;
            }
            Command::MakeFace
            | Command::Delete
            | Command::Merge
            | Command::Dissolve
            | Command::RotateEdge => {
                if self.has_pending_preview() || self.fuse.open() {
                    self.message =
                        Some(("Apply Or Cancel The Current Preview First".into(), self.now));
                    return;
                }
                let Some(mesh) = self.canvas.mesh() else {
                    return;
                };
                let (result, label, count) = match command {
                    Command::MakeFace => {
                        let result =
                            forge_repair::make_face::make_face(mesh, self.canvas.select_kind());
                        let count = result.as_ref().map_or(0, |e| e.added_faces[0].len());
                        (result, "Face Created · Corners", count)
                    }
                    Command::Delete => {
                        let result =
                            forge_repair::erase::delete_selected(mesh, self.canvas.select_kind());
                        let count = result.as_ref().map_or(0, |e| e.removed.len());
                        (result, "Faces Deleted", count)
                    }
                    Command::Merge => {
                        let count = mesh.selected_point_count();
                        (forge_repair::merge::merge(mesh), "Vertices Merged", count)
                    }
                    Command::RotateEdge => (
                        forge_repair::rotate_edge::rotate_edge(mesh),
                        "Edges Rotated",
                        mesh.selected_edges().len(),
                    ),
                    _ => (
                        forge_repair::merge_flat::dissolve(mesh),
                        "Edges Dissolved",
                        mesh.selected_edges().len(),
                    ),
                };
                match result {
                    Err(reason) => self.message = Some((reason.into(), self.now)),
                    Ok(edit) => {
                        let history = &mut self.history;
                        if self.canvas.edit_mesh(|m| {
                            history.apply(m, edit);
                            true
                        }) {
                            self.mesh_edited();
                            self.message = Some((format!("{label} · {count}"), self.now));
                        }
                    }
                }
                return;
            }
            Command::MergeFlat => {
                if self.merge_flat_open {
                    self.take_back_merge_flat();
                    self.merge_flat_faces = None;
                    self.merge_flat_open = false;
                } else {
                    // Snapshot the selected faces to merge (fixed while open), as
                    // Plane Cut does; none selected means the whole active object.
                    let sel: Vec<u32> = self
                        .canvas
                        .mesh()
                        .map(|m| {
                            (0..m.face_count() as u32)
                                .filter(|&f| m.is_live(f as usize) && m.is_selected(f as usize))
                                .collect()
                        })
                        .unwrap_or_default();
                    self.merge_flat_faces = (!sel.is_empty()).then_some(sel);
                    self.merge_flat_open = true;
                    self.preview_merge_flat();
                }
                return;
            }
            Command::Bridge => {
                if self.bridge_open {
                    self.take_back_bridge();
                    self.bridge_edges.clear();
                    self.bridge_open = false;
                } else {
                    // Snapshot the selected edges to bridge (fixed while open).
                    self.bridge_edges = self
                        .canvas
                        .mesh()
                        .map(|m| m.selected_edges().iter().copied().collect())
                        .unwrap_or_default();
                    self.bridge_open = true;
                    self.preview_bridge();
                }
                return;
            }
            Command::EraseFill => {
                if self.erase_fill_open {
                    self.take_back_erase_fill();
                    self.erase_fill_faces.clear();
                    self.erase_fill_open = false;
                } else {
                    // Snapshot the selected faces to erase (fixed while open).
                    self.erase_fill_faces = self
                        .canvas
                        .mesh()
                        .map(|m| {
                            (0..m.face_count() as u32)
                                .filter(|&f| m.is_live(f as usize) && m.is_selected(f as usize))
                                .collect()
                        })
                        .unwrap_or_default();
                    self.erase_fill_open = true;
                }
                return;
            }
            Command::Smooth => {
                if self.smooth_tool.open {
                    self.cancel_smoothing(false);
                }
                self.smooth_tool.open = !self.smooth_tool.open;
                return;
            }
            Command::Denoise => {
                if self.denoise_tool.open {
                    self.cancel_smoothing(true);
                }
                self.denoise_tool.open = !self.denoise_tool.open;
                return;
            }
            Command::UnsharpMask => {
                if self.unsharp_tool.open {
                    self.cancel_unsharp();
                }
                self.unsharp_tool.open = !self.unsharp_tool.open;
                return;
            }
            Command::Deform => {
                if self.deform_tool.open {
                    self.cancel_deform();
                }
                self.deform_tool.open = !self.deform_tool.open;
                return;
            }
            Command::MergeDetail => {
                if self.merge_tool.open {
                    self.cancel_merge();
                }
                self.merge_tool.open = !self.merge_tool.open;
                return;
            }
            Command::Thickness => {
                self.thickness_open = !self.thickness_open;
                if !self.thickness_open {
                    self.hide_thickness();
                }
                return;
            }
            Command::CurvatureMap => {
                self.curvature_open = !self.curvature_open;
                if !self.curvature_open {
                    self.hide_curvature();
                }
                return;
            }
            Command::TriangleQuality => {
                self.quality_open = !self.quality_open;
                if !self.quality_open {
                    self.hide_quality();
                }
                return;
            }
            Command::Measure => {
                self.measure_open = !self.measure_open;
                let intercept = self.measure_open
                    && self.canvas.measure_mode() != crate::canvas::MeasureMode::Selection;
                self.canvas.set_measuring(intercept);
                return;
            }
            Command::Section => {
                self.section_open = !self.section_open;
                if !self.section_open {
                    self.section_shown = None;
                    self.canvas.set_section(Vec::new());
                }
                return;
            }
            Command::Compare => {
                self.compare_open = !self.compare_open;
                if !self.compare_open {
                    self.hide_compare();
                }
                return;
            }
            Command::SetOrigin => {
                self.origin_open = !self.origin_open;
                return;
            }
            Command::Cursor => {
                self.cursor_open = !self.cursor_open;
                return;
            }
            Command::Voxel
            | Command::AlphaWrap
            | Command::SimplifyPoints
            | Command::RemoveOutliers
            | Command::EstimateNormals
            | Command::ScreenedPoisson => {
                let mode = (command != Command::Voxel).then_some(command);
                if self.voxel.open && self.voxel.mode == mode {
                    self.reset_voxel();
                } else {
                    self.reset_voxel();
                    self.close_fuse();
                    self.voxel.mode = mode;
                    self.open_voxel();
                }
                return;
            }
            Command::Hollow => {
                if self.hollow.open {
                    self.cancel_hollow();
                }
                self.hollow.open = !self.hollow.open;
                return;
            }
            Command::ThickenWalls => {
                if self.thicken.open {
                    self.cancel_thicken();
                }
                self.thicken.open = !self.thicken.open;
                return;
            }
            Command::ThickenShell => {
                if self.shell.open {
                    self.cancel_shell();
                }
                self.shell.open = !self.shell.open;
                return;
            }
            Command::Select(tool) => {
                self.canvas.toggle_select(tool);
                return;
            }
            Command::SelectAll
            | Command::SelectNone
            | Command::Invert
            | Command::Grow
            | Command::Shrink
            | Command::SelectConnected => {
                let kind = self.canvas.select_kind();
                let flips = self
                    .canvas
                    .mesh()
                    .map(|m| match command {
                        Command::SelectAll => selection::all(m, kind),
                        Command::SelectNone => selection::none(m, kind),
                        Command::Invert => selection::invert(m, kind),
                        Command::Grow => forge_mesh::select_ops::grow(m, kind),
                        Command::Shrink => forge_mesh::select_ops::shrink(m, kind),
                        _ => forge_mesh::select_ops::select_connected(m, kind),
                    })
                    .unwrap_or_default();
                self.select_edit(flips);
                return;
            }
            Command::Hide | Command::Show => {
                if self.has_pending_preview() || self.fuse.open() {
                    self.message =
                        Some(("Apply Or Cancel The Current Preview First".into(), self.now));
                    return;
                }
                let Some(mesh) = self.canvas.mesh() else {
                    return;
                };
                let show = command == Command::Show;
                match selection::visibility(mesh, self.canvas.select_kind(), show) {
                    Ok(edit) => {
                        let count = edit.toggled_hidden.len();
                        let history = &mut self.history;
                        self.canvas.edit_visibility(|m| {
                            history.apply(m, edit);
                            true
                        });
                        let label = if show { "Faces Shown" } else { "Faces Hidden" };
                        self.message = Some((format!("{count} {label}"), self.now));
                    }
                    Err(reason) => self.message = Some((reason.into(), self.now)),
                }
                return;
            }
            Command::Duplicate => {
                if self.has_pending_preview() || self.fuse.open() {
                    self.message =
                        Some(("Apply Or Cancel The Current Preview First".into(), self.now));
                    return;
                }
                let Some(mesh) = self.canvas.mesh() else {
                    return;
                };
                match forge_mesh::objects::duplicate(mesh) {
                    Ok(edit) => {
                        let history = &mut self.history;
                        if self.canvas.edit_mesh(|m| {
                            history.apply(m, edit);
                            true
                        }) {
                            self.objects_picked.clear();
                            self.object_renaming = None;
                            self.mesh_edited();
                            self.message = Some((
                                "Object Duplicated In Place · Transform To Move".into(),
                                self.now,
                            ));
                        }
                    }
                    Err(reason) => self.message = Some((reason.into(), self.now)),
                }
                return;
            }
            Command::SeparateShells | Command::SeparateSelection | Command::Combine => {
                let Some(m) = self.canvas.mesh() else {
                    return;
                };
                let (edit, none) = match command {
                    Command::SeparateShells => (
                        forge_mesh::objects::separate_shells(m),
                        "One Piece · Nothing Separated",
                    ),
                    Command::SeparateSelection => (
                        forge_mesh::objects::separate_selection(m),
                        "Select Some Faces Of The Active Object",
                    ),
                    _ => (
                        forge_mesh::objects::combine(m, &self.objects_picked),
                        "Ctrl+Click Objects To Combine Into The Active One",
                    ),
                };
                match edit {
                    Some(edit) => {
                        self.objects_picked.clear();
                        self.object_edit(edit);
                    }
                    None => self.message = Some((none.into(), self.now)),
                }
                return;
            }
            Command::Undo | Command::Redo => {
                self.invalidate_previews();
                let history = &mut self.history;
                let next = match command {
                    Command::Undo => history.next_undo(),
                    _ => history.next_redo(),
                };
                let visibility =
                    next.is_some_and(|e| e.changes_objects() || !e.toggled_hidden.is_empty());
                let (keeps_shape, groups) = next.map_or((false, false), |e| {
                    (e.keeps_shape(), e.changes_groups() || e.changes_objects())
                });
                let step = |m: &mut RawMesh| match command {
                    Command::Undo => history.undo(m),
                    _ => history.redo(m),
                };
                if keeps_shape {
                    if visibility {
                        self.canvas.edit_visibility(step);
                    } else {
                        self.canvas.edit_marks(step);
                    }
                    if groups {
                        self.files.saved = false;
                    }
                    self.objects_picked.clear();
                    self.object_renaming = None;
                } else if self.canvas.edit_mesh(step) {
                    self.mesh_edited();
                }
                return;
            }
        };
        self.canvas.toggle_nav(tool);
    }

    /// Applies a change to layout `layout` and saves the layouts. A button
    /// dragged in from another layout is left where it was.
    fn change_panel(&mut self, layout: usize, change: PanelChange) {
        let layout = &mut self.layouts[layout];
        match change {
            PanelChange::Move(tool, group, before) => layout.move_tool(&tool, group, before),
            PanelChange::Hide(tool) => layout.hide(&tool),
            PanelChange::Shift(group, by) => {
                if let Some(to) = group.checked_add_signed(by) {
                    layout.move_group(group, to);
                }
            }
            PanelChange::Float(group, pos) => layout.set_floating(group, pos),
        }
        self.save_layouts();
    }

    /// Puts every layout into the settings and saves them.
    fn save_layouts(&mut self) {
        for (i, layout) in self.layouts.iter().enumerate() {
            self.settings
                .panel_layouts
                .insert(commands::layout_name(i).to_owned(), layout.clone());
        }
        self.settings.save(&self.paths.config);
    }

    /// Restores the Select group and the open tab's default panel.
    fn reset_panel(&mut self) {
        let tab = usize::from(self.tab()) + 1;
        for layout in [0, tab] {
            self.layouts[layout] = PanelLayout::from_defaults(&commands::defaults(layout));
        }
        self.save_layouts();
    }

    /// Shows `mesh` on the canvas and lists it in the Objects box.
    pub fn show_mesh(&mut self, mesh: RawMesh) {
        self.cancel_slide();
        self.reset_voxel();
        self.invalidate_previews();
        // Project's reference: the mesh as opened.
        self.reference = Some(Arc::new(mesh.clone()));
        self.project_tool.running = None;
        self.project_tool.previewing = false;
        self.decimate_running = None;
        self.decimate_previewing = false;
        self.align_preview = None;
        self.hollow.running = None;
        self.hollow.previewing = false;
        self.thicken.running = None;
        self.thicken.previewing = false;
        self.shell.running = None;
        self.shell.previewing = false;
        self.history.clear();
        self.routines = Recorder::default();
        self.chain = None;
        self.resolving = None;
        self.vgroups = Default::default();
        self.objects_picked.clear();
        self.object_renaming = None;
        self.close_fuse();
        // Typed Select All limits belong to the last mesh.
        self.fuse.limits = Default::default();
        self.faults.clear();
        self.faults.open = false;
        self.surface.running = None;
        self.remesh.running = None;
        self.remesh.previewing = false;
        self.remesh.asking = None;
        self.remesh.figures.clear();
        self.thickness_summary = None;
        self.thickness_running = None;
        self.smooth_tool.running = None;
        self.smooth_tool.previewing = false;
        self.transform_preview = None;
        self.denoise_tool.running = None;
        self.denoise_tool.previewing = false;
        self.unsharp_tool.running = None;
        self.unsharp_tool.previewing = false;
        self.deform_tool.running = None;
        self.deform_tool.previewing = false;
        self.deform_handle = None;
        self.deform_anchor = None;
        self.merge_tool.running = None;
        self.merge_tool.previewing = false;
        self.merge_donor = None;
        self.merge_boundary = None;
        self.canvas.set_mesh(mesh);
        self.canvas.set_overlay(Vec::new());
    }

    /// Shows a mesh opened at start from `path` (named on the command
    /// line), in millimetres.
    pub fn show_start(
        &mut self,
        path: Option<&std::path::Path>,
        mesh: RawMesh,
        suite: Option<forge_io::suite::Suite>,
    ) {
        if let Some(path) = path {
            self.files.opened_at_start(path, 1.0, suite);
            self.recent.touch(path);
            self.recent.save(&self.paths.state);
        }
        self.show_mesh(mesh);
    }

    /// Carries out the action bound to a tapped key.
    pub fn key_tap(&mut self, key: TapKey) {
        match self.settings.keys.action(key) {
            Some(keys::VIEW_PIE) => self.canvas.toggle_pie_at_cursor(),
            Some(keys::PANEL) => {
                self.settings.panel_open = !self.settings.panel_open;
                self.settings.save(&self.paths.config);
            }
            _ => {}
        }
    }

    /// The Objects box: the list of objects, in the canvas's bottom corner
    /// opposite Operation Inputs, above the display switch; collapsible.
    /// A click makes an object active, Ctrl+click picks it for Combine,
    /// a double-click renames it; each change but picking is one undo step.
    /// Known limit: no visibility or lock yet.
    fn objects_box(&mut self, ui: &mut Ui, view: egui::Rect) {
        let right = self.settings.panel_side == PanelSide::Right;
        let (pivot, corner) = if right {
            (egui::Align2::LEFT_BOTTOM, view.left_bottom())
        } else {
            (egui::Align2::RIGHT_BOTTOM, view.right_bottom())
        };
        let mut picked_edit = None;
        egui::Area::new(egui::Id::new("objects_box"))
            .fixed_pos(corner)
            .pivot(pivot)
            .order(egui::Order::Middle)
            .show(ui.ctx(), |ui| {
                egui::Frame::new()
                    .fill(ui.visuals().panel_fill)
                    .stroke(ui.visuals().widgets.noninteractive.bg_stroke)
                    .inner_margin(6.0)
                    .show(ui, |ui| {
                        ui.set_width(PANEL_WIDTH - 14.0);
                        egui::CollapsingHeader::new(egui::RichText::new("Objects").strong())
                            .id_salt("objects_box_header")
                            .default_open(false)
                            .show(ui, |ui| {
                                picked_edit = self.objects_list(ui);
                            });
                    });
            });
        if let Some(edit) = picked_edit {
            self.object_edit(edit);
        }
    }

    /// The Objects box's rows; returns the edit a click or rename makes.
    fn objects_list(&mut self, ui: &mut Ui) -> Option<forge_mesh::history::Edit> {
        let Some(mesh) = self.canvas.mesh() else {
            ui.weak("No Objects");
            return None;
        };
        let n = mesh.object_count();
        self.objects_picked.retain(|&o| (o as usize) < n);
        if self
            .object_renaming
            .as_ref()
            .is_some_and(|(o, _)| *o as usize >= n)
        {
            self.object_renaming = None;
        }
        let counts = forge_mesh::objects::face_counts(mesh);
        let active = mesh.active_object();
        let mut out = None;
        egui::ScrollArea::vertical()
            .id_salt("objects_list")
            .max_height(160.0)
            .show(ui, |ui| {
                for o in 0..n as u32 {
                    if let Some((at, text)) = &mut self.object_renaming
                        && *at == o
                    {
                        let resp = ui.text_edit_singleline(text);
                        resp.request_focus();
                        if resp.lost_focus() {
                            if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                                out = forge_mesh::objects::rename(mesh, o, text);
                            }
                            self.object_renaming = None;
                        }
                        continue;
                    }
                    ui.horizontal(|ui| {
                        let mut vis = mesh.object_visible(o);
                        if ui
                            .checkbox(&mut vis, "")
                            .on_hover_text("Shown · Uncheck To Hide")
                            .changed()
                        {
                            out = forge_mesh::objects::set_visible(mesh, o, vis);
                        }
                        let mut lck = mesh.object_locked(o);
                        if ui
                            .checkbox(&mut lck, "")
                            .on_hover_text("Locked · A Locked Object Can't Be Made Active")
                            .changed()
                        {
                            out = forge_mesh::objects::set_locked(mesh, o, lck);
                        }
                        let label = mesh.object_label(o);
                        let faces = counts.get(o as usize).copied().unwrap_or(0);
                        let picked = self.objects_picked.contains(&o);
                        let text = if picked {
                            format!("+ {label}")
                        } else {
                            label.clone()
                        };
                        let resp = ui
                            .selectable_label(o == active, text)
                            .on_hover_text(format!(
                                "{faces} Faces · Click: Active · Ctrl+Click: Pick For Combine · Double-Click: Rename"
                            ));
                        if resp.double_clicked() {
                            self.object_renaming = Some((o, label));
                        } else if resp.clicked() {
                            if ui.input(|i| i.modifiers.ctrl) {
                                if picked {
                                    self.objects_picked.retain(|&p| p != o);
                                } else if o != active {
                                    self.objects_picked.push(o);
                                }
                            } else {
                                out = forge_mesh::objects::make_active(mesh, o);
                                self.objects_picked.retain(|&p| p != o);
                            }
                        }
                    });
                }
            });
        out
    }

    /// Edit → Preferences…: every setting. Values are typed; each change is
    /// saved at once.
    fn preferences_window(&mut self, ui: &mut Ui) {
        let mut open = self.show_preferences;
        let mut changed = false;
        let mut recheck = false;
        // The action whose chord is being captured live, and a slot for a
        // button click to arm a new one or cancel — applied after the window's
        // closure, which borrows `self.settings`.
        let capturing = self.capturing_chord.clone();
        let mut arm_change: Option<Option<String>> = None;
        egui::Window::new("Preferences")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                let s = &mut self.settings;
                egui::Grid::new("preferences_grid")
                    .num_columns(2)
                    .spacing([16.0, 8.0])
                    .show(ui, |ui| {
                        ui.label("Units");
                        ui.horizontal(|ui| {
                            for unit in Units::ALL {
                                changed |= ui
                                    .selectable_value(&mut s.units, unit, unit.symbol())
                                    .changed();
                            }
                        });
                        ui.end_row();
                        ui.label("Autosave Every (min)");
                        changed |= ui
                            .add(
                                number(&mut s.autosave_minutes)
                                    .range(0..=120)
                                    .speed(0.0),
                            )
                            .on_hover_text("0 Turns Autosave Off")
                            .changed();
                        ui.end_row();
                        ui.label("Printer: Minimum Wall (mm)");
                        let before = s.inspect.minimum_wall;
                        ui.add(
                            number(&mut s.inspect.minimum_wall)
                                .range(0.0..=1000.0)
                                .speed(0.0),
                        )
                        .on_hover_text(
                            "The Thinnest Wall The Printer Makes · Thin Faces Marks Thinner Walls · 0 Is Not Set: Thin Faces Off",
                        );
                        if s.inspect.minimum_wall != before {
                            changed = true;
                            recheck = true;
                        }
                        ui.end_row();
                        ui.label("Printer: Minimum Drain Hole (mm)");
                        changed |= ui
                            .add(
                                number(&mut s.minimum_drain)
                                    .range(0.1..=100.0)
                                    .speed(0.0),
                            )
                            .on_hover_text(
                                "The Smallest Drain Hole Hollow Cuts · 2.5 To Start (Formlabs' Form 3 Figure)",
                            )
                            .changed();
                        ui.end_row();
                    });
                ui.separator();
                egui::CollapsingHeader::new("Keys")
                    .id_salt("preferences_keys")
                    .show(ui, |ui| {
                        ui.weak(
                            "The two global actions take a lone right-modifier tap; commands take a chord (at least one modifier). Ctrl+Z and Ctrl+Y stay Undo and Redo. Each key or chord binds one action; choosing it for another moves it.",
                        );
                        let presets = keys::presets();
                        ui.horizontal(|ui| {
                            ui.label("Preset:");
                            let pick_id = ui.make_persistent_id("preferences_keys_preset");
                            let mut chosen: String = ui.data_mut(|d| {
                                d.get_temp(pick_id)
                                    .unwrap_or_else(|| presets[0].0.to_string())
                            });
                            egui::ComboBox::from_id_salt("preset_pick")
                                .selected_text(chosen.clone())
                                .show_ui(ui, |ui| {
                                    for (name, _) in &presets {
                                        ui.selectable_value(
                                            &mut chosen,
                                            (*name).to_string(),
                                            *name,
                                        );
                                    }
                                });
                            ui.data_mut(|d| d.insert_temp(pick_id, chosen.clone()));
                            if ui.button("Apply").clicked()
                                && let Some((_, map)) =
                                    presets.iter().find(|(n, _)| **n == chosen)
                            {
                                s.keys = map.clone();
                                changed = true;
                            }
                            if ui.button("Reset to Factory").clicked() {
                                s.keys = keys::Keymap::default();
                                changed = true;
                            }
                        });
                        ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
                            egui::Grid::new("preferences_keys_grid")
                                .num_columns(2)
                                .striped(true)
                                .show(ui, |ui| {
                                    for action in keys::actions() {
                                        ui.label(action);
                                        let current = s.keys.key_for(action);
                                        if keys::BINDABLE.contains(&action) {
                                            let mut choice = None;
                                            egui::ComboBox::from_id_salt(("key", action))
                                                .selected_text(
                                                    current.map_or("None", TapKey::label),
                                                )
                                                .show_ui(ui, |ui| {
                                                    if ui
                                                        .selectable_label(current.is_none(), "None")
                                                        .clicked()
                                                    {
                                                        choice = Some(None);
                                                    }
                                                    for key in TapKey::ALL {
                                                        if ui
                                                            .selectable_label(
                                                                current == Some(key),
                                                                key.label(),
                                                            )
                                                            .clicked()
                                                        {
                                                            choice = Some(Some(key));
                                                        }
                                                    }
                                                });
                                            if let Some(sel) = choice
                                                && sel != current
                                            {
                                                s.keys.set(action, sel);
                                                changed = true;
                                            }
                                        } else if commands::command(action).is_some() {
                                            let cur = s.keys.chord_for(action).cloned();
                                            let (mut ctrl, mut shift, mut alt) = cur
                                                .as_ref()
                                                .map_or((false, false, false), |c| {
                                                    (c.ctrl, c.shift, c.alt)
                                                });
                                            let mut key = cur.as_ref().map(|c| c.key.clone());
                                            let mut touched = false;
                                            ui.push_id(action, |ui| {
                                                ui.horizontal(|ui| {
                                                    touched |=
                                                        ui.checkbox(&mut ctrl, "Ctrl").changed();
                                                    touched |=
                                                        ui.checkbox(&mut shift, "Shift").changed();
                                                    touched |=
                                                        ui.checkbox(&mut alt, "Alt").changed();
                                                    egui::ComboBox::from_id_salt("chordkey")
                                                        .selected_text(
                                                            key.clone()
                                                                .unwrap_or_else(|| "None".into()),
                                                        )
                                                        .show_ui(ui, |ui| {
                                                            if ui
                                                                .selectable_label(
                                                                    key.is_none(),
                                                                    "None",
                                                                )
                                                                .clicked()
                                                            {
                                                                key = None;
                                                                touched = true;
                                                            }
                                                            for k in keys::chord_keys() {
                                                                if ui
                                                                    .selectable_label(
                                                                        key.as_deref()
                                                                            == Some(k.as_str()),
                                                                        &k,
                                                                    )
                                                                    .clicked()
                                                                {
                                                                    key = Some(k);
                                                                    touched = true;
                                                                }
                                                            }
                                                        });
                                                    if let Some(c) = &cur {
                                                        ui.weak(c.label());
                                                    }
                                                    let arming = capturing.as_deref()
                                                        == Some(action);
                                                    let btn = if arming {
                                                        "Press a chord… (Esc to cancel)"
                                                    } else {
                                                        "Press…"
                                                    };
                                                    if ui.selectable_label(arming, btn).clicked() {
                                                        arm_change = Some(if arming {
                                                            None
                                                        } else {
                                                            Some(action.to_string())
                                                        });
                                                    }
                                                });
                                            });
                                            if touched {
                                                let chord = key.map(|k| keys::Chord {
                                                    ctrl,
                                                    shift,
                                                    alt,
                                                    key: k,
                                                });
                                                match chord {
                                                    Some(c) if c.is_bindable() => {
                                                        s.keys.set_chord(action, Some(c));
                                                    }
                                                    _ => s.keys.set_chord(action, None),
                                                }
                                                changed = true;
                                            }
                                        } else {
                                            ui.label(current.map_or("", TapKey::label));
                                        }
                                        ui.end_row();
                                    }
                                });
                        });
                    });
            });
        self.show_preferences = open;
        if let Some(target) = arm_change {
            self.capturing_chord = target;
        }
        // Closing Preferences stops any capture in progress.
        if !open {
            self.capturing_chord = None;
        }
        if changed {
            self.settings.save(&self.paths.config);
        }
        if recheck {
            self.inspect_again();
        }
    }

    /// The mesh state autosave follows: the canvas's revision and the
    /// history's changes.
    fn model_state(&self) -> (u64, u64) {
        (self.canvas.revision(), self.history.changes())
    }

    /// The token a preview launched now would carry (F02): the current mesh
    /// revision, active object, and preview generation.
    fn job_token(&self) -> JobToken {
        JobToken {
            source: self.model_state(),
            object: self
                .canvas
                .mesh()
                .map_or(u32::MAX, forge_mesh::raw::RawMesh::active_object),
            request: self.preview_gen,
        }
    }

    /// Invalidate every background preview (F02): bump the generation so any
    /// in-flight result is dropped, forget each slow tool's shown preview, and
    /// drop any running worker. Called on mesh replacement, Clear, Undo and Redo,
    /// so no reset route is missed.
    fn invalidate_previews(&mut self) {
        self.preview_gen = self.preview_gen.wrapping_add(1);
        for tool in [
            &mut self.smooth_tool,
            &mut self.denoise_tool,
            &mut self.unsharp_tool,
            &mut self.deform_tool,
            &mut self.merge_tool,
            &mut self.project_tool,
        ] {
            tool.running = None;
            tool.previewing = false;
            tool.mark = None;
        }
    }

    /// Autosave (SD-MF-006, as SketchSmith's): once the mesh has unsaved
    /// changes not yet copied, a copy is due one interval later; changes in
    /// between do not postpone it. With nothing unsaved there is no copy.
    fn autosave_tick(&mut self, ctx: &egui::Context) {
        if self.files.saved {
            self.autosave.clear();
            self.autosaving = None;
            self.autosaved = None;
            self.recovery_original = None;
            self.autosave_due = None;
            return;
        }
        if let Some(state) = self.autosaving {
            let Some(result) = self.autosave.poll() else {
                ctx.request_repaint_after(std::time::Duration::from_millis(200));
                return;
            };
            self.autosaving = None;
            match result {
                Ok(()) => {
                    self.autosaved = Some(state);
                    if let Some(old) = self.recovery_original.take() {
                        self.autosave.forget(&old);
                    }
                }
                Err(why) => {
                    log::warn!("autosave failed: {why}");
                    self.say(format!("Autosave Failed: {why}"), ctx);
                }
            }
        }
        if self.autosaved == Some(self.model_state()) {
            self.autosave_due = None;
            return;
        }
        let Some(every) = crate::autosave::interval(self.settings.autosave_minutes) else {
            self.autosave_due = None;
            return;
        };
        let now = std::time::Instant::now();
        let due = *self.autosave_due.get_or_insert(now + every);
        if now >= due {
            self.autosave_now(ctx);
        } else {
            ctx.request_repaint_after(due - now);
        }
    }

    /// Writes this session's copy now, on a worker.
    fn autosave_now(&mut self, ctx: &egui::Context) {
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let current = self.files.current.as_ref();
        let meta = crate::autosave::Meta {
            source: current.map(|c| c.path.clone()),
            format: current
                .and_then(|c| c.path.extension())
                .map(|e| e.to_string_lossy().to_lowercase()),
            mm_per_unit: current.map_or(1.0, |c| c.mm_per_unit),
            version: env!("CARGO_PKG_VERSION").into(),
        };
        let suite = current.and_then(|c| c.suite.clone());
        if self.autosave.write(mesh, meta, suite) {
            self.autosaving = Some(self.model_state());
        } else {
            self.say("Autosave Unavailable · Save Your Work".into(), ctx);
        }
        self.autosave_due = None;
        ctx.request_repaint();
    }

    /// The recovery question for a copy a crashed session left: Recover
    /// opens it as the original's unsaved work; Discard deletes it; Later
    /// keeps it for the next start.
    fn recovery_window(&mut self, ctx: &egui::Context) {
        // Do not replace unsaved work with a second crashed session.
        if !self.files.saved {
            return;
        }
        let Some(r) = self.recover.first().cloned() else {
            return;
        };
        let mut answer = None;
        egui::Window::new("Recover Work")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(format!(
                    "Recover {}, Autosaved {}?",
                    r.display_name(),
                    r.age()
                ));
                ui.label("MeshForge Ended Without Saving It.");
                ui.horizontal(|ui| {
                    if ui.button("Recover").clicked() {
                        answer = Some(0);
                    }
                    if ui.button("Discard").clicked() {
                        answer = Some(1);
                    }
                    if ui.button("Later").clicked() {
                        answer = Some(2);
                    }
                });
            });
        match answer {
            Some(0) => {
                self.recover.remove(0);
                match forge_io::open(&r.model, 1.0) {
                    Ok(opened) => {
                        self.show_mesh(opened.mesh);
                        self.files.recovered(
                            r.meta.source.clone(),
                            r.meta.source_format(),
                            r.meta.mm_per_unit,
                            opened.suite,
                        );
                        self.recovery_original = Some(r.clone());
                        self.autosave_now(ctx);
                        log::info!("recovered work from {}", r.model.display());
                        self.say(format!("Recovered {}: Unsaved", r.display_name()), ctx);
                    }
                    Err(e) => {
                        self.say(
                            format!("Couldn't Recover {}: {e} (Kept For Now)", r.display_name()),
                            ctx,
                        );
                    }
                }
            }
            Some(1) => {
                self.recover.remove(0);
                self.autosave.forget(&r);
            }
            Some(_) => {
                self.recover.remove(0);
            }
            None => {}
        }
    }

    fn about_window(&mut self, ui: &mut Ui) {
        if self.show_about && self.about_icon.is_none() {
            self.about_icon = crate::app::icon_rgba().map(|(rgba, w, h)| {
                let image =
                    egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
                ui.ctx()
                    .load_texture("about icon", image, egui::TextureOptions::LINEAR)
            });
        }
        let icon = self.about_icon.clone();
        egui::Window::new(format!("About {APP_NAME}"))
            .open(&mut self.show_about)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ui.ctx(), |ui| {
                if let Some(icon) = &icon {
                    ui.image((icon.id(), Vec2::splat(64.0)));
                }
                ui.heading(APP_NAME);
                ui.label(format!("Version {}", env!("CARGO_PKG_VERSION")));
                ui.label("A deep mesh-fix and topology tool.");
                ui.add_space(6.0);
                ui.label("Licence: GPL-3.0-or-later");
                ui.hyperlink(env!("CARGO_PKG_REPOSITORY"));
            });
    }
}

/// An icon button for the top bar, lit when `on`, with `tip` as its hover
/// text.
fn icon_toggle(ui: &mut Ui, icon: &str, on: bool, tip: &str) -> egui::Response {
    let size = Vec2::splat(ui.spacing().interact_size.y + 4.0);
    let response = ui.add(Button::new("").min_size(size).selected(on));
    let color = if ui.is_enabled() {
        ui.visuals().widgets.inactive.fg_stroke.color
    } else {
        ui.visuals()
            .widgets
            .inactive
            .fg_stroke
            .color
            .gamma_multiply(0.4)
    };
    icons::paint(ui.painter(), response.rect, icon, color);
    response.on_hover_text(tip)
}

/// An icon button on the Operations Bar strip.
fn strip_button(ui: &mut Ui, icon: &str, tip: &str) -> egui::Response {
    let response = ui.add(Button::new("").min_size(Vec2::splat(STRIP_BUTTON_SIZE)));
    let color = ui.visuals().widgets.inactive.fg_stroke.color;
    icons::paint(ui.painter(), response.rect, icon, color);
    response.on_hover_text(tip)
}

/// `tip` with the key bound to `action` after it, if any.
fn with_key(keys: &keys::Keymap, tip: &str, action: &str) -> String {
    match keys.key_for(action) {
        Some(key) => format!("{tip} · {}", key.label()),
        None => tip.to_owned(),
    }
}

/// An on / off icon button on the Operations Bar strip.
fn strip_toggle(ui: &mut Ui, icon: &str, on: bool) -> egui::Response {
    let response = ui.add(
        Button::new("")
            .min_size(Vec2::splat(STRIP_BUTTON_SIZE))
            .selected(on),
    );
    let color = ui.visuals().widgets.inactive.fg_stroke.color;
    icons::paint(ui.painter(), response.rect, icon, color);
    response.on_hover_text(icon)
}

/// A tool button that can be dragged (customising): drawn like the panel
/// button but not clickable. While dragged, its icon follows the cursor.
fn draggable_button(ui: &mut Ui, slot: &ToolSlot) -> egui::Response {
    let has_icon = icons::NAMES.contains(&slot.name);
    let label = if has_icon { "" } else { slot.short };
    let size = Vec2::splat(TOOL_BUTTON_SIZE);
    let resp = ui.add(Button::new(label).min_size(size).sense(egui::Sense::drag()));
    let color = ui.visuals().widgets.inactive.fg_stroke.color;
    if has_icon {
        icons::paint(ui.painter(), resp.rect, slot.name, color);
    }
    resp.dnd_set_drag_payload(DragTool(slot.name.to_owned()));
    if resp.dragged()
        && let Some(at) = ui.ctx().pointer_interact_pos()
    {
        let layer = egui::LayerId::new(egui::Order::Tooltip, egui::Id::new("panel_drag_ghost"));
        let painter = ui.ctx().layer_painter(layer);
        let ghost = egui::Rect::from_center_size(at, size);
        painter.rect_filled(ghost, 4.0, ui.visuals().widgets.hovered.bg_fill);
        if has_icon {
            icons::paint(&painter, ghost, slot.name, color);
        } else {
            painter.text(
                ghost.center(),
                egui::Align2::CENTER_CENTER,
                slot.short,
                egui::FontId::proportional(12.0),
                color,
            );
        }
    }
    resp.on_hover_text(slot.name)
}

/// A tool group's heading in a panel.
fn group_title(ui: &mut Ui, title: &str) {
    ui.add(egui::Label::new(egui::RichText::new(title).strong()));
}

/// Points around a quarter circle at a tab's canvas-side corner: centre
/// `c`, radius `r`; `right` for a bar on the right (the tip faces left),
/// `top` for the upper corner. Runs from the tab's top or bottom edge round
/// to its tip.
fn tip_arc(c: egui::Pos2, r: f32, right: bool, top: bool) -> Vec<egui::Pos2> {
    let sx = if right { -1.0 } else { 1.0 };
    let sy = if top { -1.0 } else { 1.0 };
    let steps = 4;
    (0..=steps)
        .map(|i| {
            let a = std::f32::consts::FRAC_PI_2 * i as f32 / steps as f32;
            egui::pos2(c.x + sx * r * a.sin(), c.y + sy * r * a.cos())
        })
        .collect()
}

/// A typed value's field: no more decimals than the value needs (at most
/// six), so 1 shows as 1 and 0.05 as 0.05, never 1.000000000000000.
fn number<Num: egui::emath::Numeric>(value: &mut Num) -> egui::DragValue<'_> {
    egui::DragValue::new(value).custom_formatter(|x, _| trimmed(x))
}

/// `x` with at most six decimals, trailing zeros dropped.
fn trimmed(x: f64) -> String {
    let text = format!("{x:.6}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0" } else { text }.to_owned()
}

/// `x` to four decimals, for figures.
fn round4(x: f64) -> f64 {
    (x * 1e4).round() / 1e4
}

/// A background edit's typed result (F03). Sending a bare, possibly empty
/// `Edit` made a real failure (a bad donor, a singular solve, a crashed worker)
/// look the same as "Nothing Moved"; these cases are now distinct.
enum EditOutcome {
    /// Points moved: apply as one undo step. Boxed — `Edit` is large and the
    /// other variants are tiny.
    Changed(Box<Edit>),
    /// The tool ran but moved nothing (a genuine no-op).
    Unchanged,
    /// The tool could not run; carries a diagnostic for the status line.
    Failed(String),
}

impl EditOutcome {
    /// `Changed` when the edit moves points, else `Unchanged`.
    fn from_edit(edit: Edit) -> Self {
        if edit.moved.is_empty() {
            Self::Unchanged
        } else {
            Self::Changed(Box::new(edit))
        }
    }
}

/// Ties a background preview to the exact document it was computed against
/// (F02): the mesh revision, the active object, and the preview generation
/// (bumped on clear, replacement, undo and redo). A result whose token no
/// longer matches the current one is dropped instead of applied to stale state.
#[derive(Clone, Copy, PartialEq, Eq)]
struct JobToken {
    source: (u64, u64),
    object: u32,
    request: u64,
}

/// A slow tool's result once staleness has been judged (F02/F03).
enum Ready {
    Changed(Box<Edit>, f64),
    Unchanged,
    Failed(String),
    Stale,
}

/// Polls a slow tool's worker (F02/F03): `Empty` keeps waiting (and asks for a
/// later repaint); `Disconnected` (a dropped sender) becomes a failure instead
/// of an endless wait; and a result whose token no longer equals `now` is
/// reported `Stale` so the caller drops it rather than editing the wrong mesh.
fn take_outcome(
    running: &mut Option<(
        std::sync::mpsc::Receiver<EditOutcome>,
        JobToken,
        std::time::Instant,
    )>,
    now: JobToken,
    ctx: &egui::Context,
) -> Option<Ready> {
    let (rx, token, started) = running.as_ref()?;
    let outcome = match rx.try_recv() {
        Err(std::sync::mpsc::TryRecvError::Empty) => {
            ctx.request_repaint_after(std::time::Duration::from_millis(150));
            return None;
        }
        Err(std::sync::mpsc::TryRecvError::Disconnected) => {
            EditOutcome::Failed("Worker Stopped".into())
        }
        Ok(outcome) => outcome,
    };
    let secs = started.elapsed().as_secs_f64();
    let stale = *token != now;
    *running = None;
    Some(if stale {
        Ready::Stale
    } else {
        match outcome {
            EditOutcome::Changed(edit) => Ready::Changed(edit, secs),
            EditOutcome::Unchanged => Ready::Unchanged,
            EditOutcome::Failed(why) => Ready::Failed(why),
        }
    })
}

/// Smooth's or Denoise's run (M12): open, a Preview shown, one running, and the
/// model state its shown preview sits at — so Cancel rolls back only when the
/// preview is still the current top of history (F02).
#[derive(Default)]
struct Slow {
    open: bool,
    previewing: bool,
    mark: Option<(u64, u64)>,
    running: Option<(
        std::sync::mpsc::Receiver<EditOutcome>,
        JobToken,
        std::time::Instant,
    )>,
}

/// Builds Deform's [`Edit`] on a (scoped) mesh `m`: the handle group pulled by
/// the Move/Rotate/Scale about the handle's median, the optional anchor group
/// held, solved by ARAP or Laplacian surface editing. The result is the
/// position diff; an empty or singular case yields an empty `Edit`.
fn deform_edit(
    m: &forge_mesh::raw::RawMesh,
    handle_g: usize,
    anchor_g: Option<usize>,
    v: &crate::settings::DeformSettings,
) -> Result<Edit, String> {
    use forge_geom::DVec3;
    let positions = forge_modify::mesh_positions(m);
    let triangles = forge_modify::mesh_triangles(m);
    let groups = m.vertex_groups();
    let Some(handle) = groups.get(handle_g) else {
        return Err("Pick A Handle Group".into());
    };
    let handle_members: Vec<usize> = (0..positions.len())
        .filter(|&p| handle.weight(p).is_some())
        .collect();
    if handle_members.is_empty() {
        return Err("The Handle Group Has No Points".into());
    }
    // Pivot: the handle's median, so Rotate and Scale act about the handle.
    let pivot = handle_members
        .iter()
        .fold(DVec3::ZERO, |acc, &p| acc + positions[p])
        / handle_members.len() as f64;
    let mat = forge_mesh::transform::Transform {
        translate: v.translate,
        rotate: v.rotate,
        scale: v.scale,
        ..Default::default()
    }
    .matrix();
    let shift = DVec3::from(v.translate);
    let mut constraints: Vec<forge_modify::EditConstraint> = handle_members
        .iter()
        .map(|&p| forge_modify::EditConstraint {
            vertex: p,
            target: pivot + mat * (positions[p] - pivot) + shift,
        })
        .collect();
    if let Some(anchor) = anchor_g.and_then(|g| groups.get(g)) {
        constraints.extend(
            positions
                .iter()
                .enumerate()
                .filter(|&(p, _)| anchor.weight(p).is_some())
                .map(|(p, &pos)| forge_modify::EditConstraint {
                    vertex: p,
                    target: pos,
                }),
        );
    }
    let result = if v.method == 0 {
        forge_modify::arap(&positions, &triangles, &constraints, v.weight, v.iterations)
    } else {
        forge_modify::laplacian_edit(&positions, &triangles, &constraints, v.weight)
    };
    match result {
        Ok(out) => {
            let before = m.positions();
            let moved = out
                .iter()
                .enumerate()
                .filter_map(|(i, p)| {
                    let a = [p.x as f32, p.y as f32, p.z as f32];
                    (a != before[i]).then_some((i as u32, before[i], a))
                })
                .collect();
            Ok(Edit {
                moved,
                ..Edit::default()
            })
        }
        Err(e) => Err(e.to_string()),
    }
}

/// Builds Merge Detail's [`Edit`]: the `donor` object (which must share the
/// active object's topology) grafted onto the active object by Poisson merge
/// (method 0) or detail transfer (method 1), holding the boundary/anchor group
/// `boundary_g`. A topology mismatch, an empty boundary or a singular solve
/// yields an empty `Edit`.
fn merge_edit(
    mesh: &forge_mesh::raw::RawMesh,
    donor: u32,
    boundary_g: usize,
    v: &crate::settings::MergeSettings,
) -> Result<Edit, String> {
    let Some(donor_scoped) = forge_mesh::scope::extract(mesh, donor) else {
        return Err("Donor Object Not Found".into());
    };
    let donor_pos = forge_modify::mesh_positions(donor_scoped.mesh());
    let donor_tris = forge_modify::mesh_triangles(donor_scoped.mesh());
    let mut failure = None;
    let edit = forge_mesh::scope::scoped_edit(mesh, |m| {
        let tgt_pos = forge_modify::mesh_positions(m);
        let tris = forge_modify::mesh_triangles(m);
        if tris != donor_tris || donor_pos.len() != tgt_pos.len() {
            failure = Some("Donor Must Share This Object's Topology".to_owned());
            return Edit::default();
        }
        let groups = m.vertex_groups();
        let Some(boundary) = groups.get(boundary_g) else {
            failure = Some("Pick A Boundary Group".to_owned());
            return Edit::default();
        };
        let constraints: Vec<forge_modify::EditConstraint> = tgt_pos
            .iter()
            .enumerate()
            .filter(|&(p, _)| boundary.weight(p).is_some())
            .map(|(p, &pos)| forge_modify::EditConstraint {
                vertex: p,
                target: pos,
            })
            .collect();
        if constraints.is_empty() {
            failure = Some("The Boundary Group Has No Points".to_owned());
            return Edit::default();
        }
        let result = if v.method == 0 {
            let guidance = forge_modify::coordinate_gradients(&donor_pos, &tris);
            forge_modify::poisson_merge(&tgt_pos, &tris, &guidance, &constraints, v.weight)
        } else {
            forge_modify::transfer_detail(&donor_pos, &tris, &constraints, v.weight)
        };
        match result {
            Ok(out) => {
                let before = m.positions();
                let moved = out
                    .iter()
                    .enumerate()
                    .filter_map(|(i, p)| {
                        let a = [p.x as f32, p.y as f32, p.z as f32];
                        (a != before[i]).then_some((i as u32, before[i], a))
                    })
                    .collect();
                Edit {
                    moved,
                    ..Edit::default()
                }
            }
            Err(e) => {
                failure = Some(e.to_string());
                Edit::default()
            }
        }
    });
    match failure {
        Some(why) => Err(why),
        None => Ok(edit),
    }
}

/// `n` with thousands commas.
fn thousands_of(n: usize) -> String {
    let t = n.to_string();
    let mut out = String::new();
    for (i, c) in t.chars().enumerate() {
        if i > 0 && (t.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(c);
    }
    out
}

/// The wall in use and where it comes from (SD-MF-009): the part's
/// profile's minimum wall when it gives one, else the Printer → Minimum
/// Wall preference (`None` when not set).
fn wall_in_use(
    profile: Option<&forge_io::suite::Profile>,
    preference: Option<f64>,
) -> (Option<f64>, String) {
    match profile {
        Some(p) if p.min_wall_mm.is_some_and(|w| w > 0.0) => {
            (p.min_wall_mm, format!("From Profile {}", p.name))
        }
        _ => (preference, "From Preferences".to_owned()),
    }
}

#[cfg(test)]
mod tests {
    use super::trimmed;

    #[test]
    fn repair_toolbar_shortcuts_share_fuse_and_preserve_preferences() {
        use super::{AppPaths, Command, Shell, Step, commands::command};
        let root =
            std::env::temp_dir().join(format!("meshforge-repair-buttons-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let m = forge_mesh::test_meshes::bent_box(20., 1.);
        shell.show_mesh(m.clone());
        shell.settings.planar_flatten = true;
        shell.settings.inspect.non_flat_degrees = 1.;
        shell.faults.inspected = false;
        let split = command("Split Non-Planar Faces").unwrap();
        shell.run(split);
        assert!(!shell.fuse.open());
        shell.faults.inspected = true;
        shell.decimate_previewing = true;
        shell.run(split);
        assert!(!shell.fuse.open());
        shell.decimate_previewing = false;
        shell.run(command("Improve Triangles").unwrap());
        assert_eq!(shell.fuse.step, Some(Step::Improve));
        shell.run(command("Make Planar Faces").unwrap());
        assert_eq!(shell.fuse.step, Some(Step::Planar));
        assert!(!shell.fuse.split_only);
        shell.run(split);
        assert!(shell.fuse.split_only);
        let ctx = egui::Context::default();
        assert!(shell.run_fix(Step::Planar, None, &ctx));
        let after = shell.canvas.mesh().unwrap().clone();
        assert_eq!(after.positions(), m.positions());
        assert_eq!(after.live_face_count(), m.live_face_count() + 3);
        assert!(shell.settings.planar_flatten);
        shell.run(split);
        assert!(!shell.fuse.open() && !shell.fuse.split_only);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn batch_dialog_preserves_open_mesh_and_undo_on_success_and_conflict() {
        use super::{AppPaths, Command, Shell, Step};
        let root = std::env::temp_dir().join(format!(
            "meshforge-batch-dialog-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let source = root.join("source");
        let dest = root.join("results");
        std::fs::create_dir_all(&source).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let ctx = egui::Context::default();
        let original = forge_mesh::test_meshes::flipped_boxes(20.);
        shell.show_mesh(original.clone());
        assert!(shell.run_fix(Step::Orient, None, &ctx));
        let current = shell.canvas.mesh().unwrap().clone();
        let records = shell.routines.steps(&shell.history);
        crate::routines::save_named(&root, "Orient", records.clone()).unwrap();
        let input = source.join("test.obj");
        forge_io::write(
            &input,
            forge_io::Format::Obj,
            &forge_mesh::test_meshes::flipped_boxes(10.),
            1.,
            None,
            None,
        )
        .unwrap();
        let bytes = std::fs::read(&input).unwrap();
        shell.batch.open(&root);
        shell.batch.folders = [source.display().to_string(), dest.display().to_string()];
        for expected in ["1 succeeded, 0 failed", "0 succeeded, 1 failed"] {
            shell.batch.start(&ctx);
            assert!(shell.batch.running());
            shell.batch.start(&ctx);
            let start = std::time::Instant::now();
            while shell.batch.running() {
                shell.batch.poll();
                assert!(start.elapsed().as_secs() < 15);
                std::thread::yield_now();
            }
            assert!(
                shell.batch.status.contains(expected),
                "{}",
                shell.batch.status
            );
            assert_eq!(shell.canvas.mesh().unwrap(), &current);
            assert_eq!(shell.routines.steps(&shell.history), records);
            assert_eq!(std::fs::read(&input).unwrap(), bytes);
        }
        assert!(
            std::fs::read_to_string(dest.join("test.obj.report.txt"))
                .unwrap()
                .contains("Saved and reopened")
        );
        assert!(
            std::fs::read_to_string(dest.join("test.obj.report-1.txt"))
                .unwrap()
                .contains("Refusing to overwrite")
        );
        let result = forge_io::open(&dest.join("test.obj"), 1.).unwrap().mesh;
        assert!(forge_repair::orient::orient(&result, None).edit.is_empty());
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &original);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn menu_batch_matches_manual_fuse_export_and_remaining_faults() {
        use super::{AppPaths, Shell, Step};
        use forge_repair::inspect::{self, Kind};
        use std::fs;
        let root = std::env::temp_dir().join(format!(
            "meshforge-manual-batch-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let source = root.join("source");
        let dest = root.join("results");
        fs::create_dir_all(&source).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let ctx = egui::Context::default();
        let input = source.join("bent.obj");
        let mut mesh = forge_mesh::test_meshes::flipped_boxes(20.);
        mesh.set_position(0, [-30., -10., 1.]);
        forge_io::write(&input, forge_io::Format::Obj, &mesh, 1., None, None).unwrap();
        let original = fs::read(&input).unwrap();
        shell.show_mesh(forge_io::open(&input, 1.).unwrap().mesh);
        shell.settings.planar_flatten = false;
        shell.settings.inspect.non_flat_degrees = 0.01;
        assert!(shell.run_fix(Step::Orient, None, &ctx));
        assert!(shell.run_fix(Step::Planar, None, &ctx));
        let records = shell.routines.steps(&shell.history);
        assert_eq!(records.len(), 2);
        crate::routines::save_named(&root, "Manual", records).unwrap();
        let manual = root.join("manual.obj");
        forge_io::write(
            &manual,
            forge_io::Format::Obj,
            shell.canvas.mesh().unwrap(),
            1.,
            None,
            None,
        )
        .unwrap();
        // Replay must use the recorded settings even after the user changes them.
        shell.settings.inspect.non_flat_degrees = 90.;
        shell.settings.planar_flatten = true;
        shell.batch.open(&root);
        shell.batch.folders = [source.display().to_string(), dest.display().to_string()];
        shell.batch.start(&ctx);
        let start = std::time::Instant::now();
        while shell.batch.running() {
            shell.batch.poll();
            assert!(start.elapsed().as_secs() < 15);
            std::thread::yield_now();
        }
        assert!(
            shell.batch.status.contains("1 succeeded, 0 failed"),
            "{}",
            shell.batch.status
        );
        assert_eq!(fs::read(&input).unwrap(), original);
        assert_eq!(
            fs::read(dest.join("bent.obj")).unwrap(),
            fs::read(&manual).unwrap()
        );
        let saved = forge_io::open(&manual, 1.).unwrap().mesh;
        let expected = inspect::inspect(&saved, &Default::default());
        let report = fs::read_to_string(dest.join("bent.obj.report.txt")).unwrap();
        for kind in [Kind::FlippedNormals, Kind::NonFlatFaces, Kind::OpenEdges] {
            let row = report.lines().find(|l| l.starts_with(kind.name())).unwrap();
            assert_eq!(
                row.split_whitespace()
                    .last()
                    .unwrap()
                    .parse::<usize>()
                    .unwrap(),
                expected.count(kind).0
            );
        }
        drop(shell);
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn run_routine_matches_manual_repairs_and_discards_stale_results() {
        use super::{AppPaths, Command, Shell, Step};
        let root = std::env::temp_dir().join(format!(
            "meshforge-replay-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let ctx = egui::Context::default();
        let wait = |shell: &mut Shell| {
            let start = std::time::Instant::now();
            while shell.chain.is_some() {
                shell.poll_chain(&ctx);
                assert!(start.elapsed().as_secs() < 10);
                std::thread::yield_now();
            }
        };
        let mut input = forge_mesh::test_meshes::flipped_boxes(20.);
        input.set_position(0, [-30., -10., 1.]);
        shell.show_mesh(input.clone());
        shell.settings.planar_flatten = false;
        shell.settings.inspect.non_flat_degrees = 0.01;
        assert!(shell.run_fix(Step::Orient, None, &ctx));
        let intermediate = shell.canvas.mesh().unwrap().clone();
        assert!(shell.run_fix(Step::Planar, None, &ctx));
        let expected = shell.canvas.mesh().unwrap().clone();
        let records = shell.routines.steps(&shell.history);
        let path = crate::routines::save_named(&root, "Manual", records.clone()).unwrap();
        let load = || super::Routine::load(&path).unwrap();
        shell.show_mesh(input.clone());
        shell.settings.inspect.non_flat_degrees = 90.;
        shell.decimate_previewing = true;
        shell.start_routine(load(), &ctx);
        assert!(shell.chain.is_none());
        shell.decimate_previewing = false;
        shell.start_routine(load(), &ctx);
        wait(&mut shell);
        assert_eq!(shell.canvas.mesh().unwrap(), &expected);
        assert_eq!(shell.settings.inspect.non_flat_degrees, 90.);
        assert_eq!(shell.routines.steps(&shell.history), records);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &intermediate);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &input);
        shell.run(Command::Redo);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &expected);
        shell.show_mesh(input);
        shell.start_routine(load(), &ctx);
        shell.canvas.edit_mesh(|m| {
            m.set_position(0, [-30., -10., 2.]);
            true
        });
        let changed = shell.canvas.mesh().unwrap().clone();
        wait(&mut shell);
        assert_eq!(shell.canvas.mesh().unwrap(), &changed);
        assert!(!shell.history.can_undo());
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn routine_records_only_applied_repairs_and_resets_on_open() {
        use super::{AppPaths, Command, Recorded, Shell, Step};
        let root = std::env::temp_dir().join(format!(
            "meshforge-recording-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let ctx = egui::Context::default();
        shell.show_mesh(forge_mesh::test_meshes::bent_box(20., 1.));
        shell.fuse.split_only = true;
        shell.settings.planar_flatten = true;
        let expected = Recorded::capture(Step::Planar, &shell.settings, true, false, None);
        assert!(shell.run_fix(Step::Planar, None, &ctx));
        assert!(!shell.run_fix(Step::Planar, None, &ctx));
        shell.settings.planar_distance += 1.;
        assert_eq!(shell.routines.steps(&shell.history), vec![expected.clone()]);
        shell.run(Command::Undo);
        assert!(shell.routines.steps(&shell.history).is_empty());
        shell.run(Command::Redo);
        assert_eq!(shell.routines.steps(&shell.history), vec![expected]);
        shell.show_mesh(forge_mesh::test_meshes::flipped_boxes(20.));
        assert!(shell.routines.steps(&shell.history).is_empty());
        shell.start_chain(&ctx);
        let start = std::time::Instant::now();
        while shell.chain.is_some() {
            shell.poll_chain(&ctx);
            assert!(start.elapsed().as_secs() < 10);
            std::thread::yield_now();
        }
        assert!(
            shell
                .routines
                .steps(&shell.history)
                .contains(&Recorded::chain(Step::Orient, &shell.settings))
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn draw_quads_apply_adds_one_object_and_keeps_prior_history() {
        use super::{AppPaths, Command, Shell};
        use forge_geom::DVec3;
        let root =
            std::env::temp_dir().join(format!("meshforge-quad-apply-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let original = forge_mesh::test_meshes::quad_box(2.);
        shell.show_mesh(original.clone());
        let reference = shell.reference.clone().unwrap();
        shell.run(Command::Duplicate);
        let before = shell.canvas.mesh().unwrap().clone();
        assert_eq!(before.object_count(), 2);
        shell.run(Command::DrawQuads);
        shell.canvas.stage_test_quad(
            [
                [-0.5, -0.5, 2.],
                [0.5, -0.5, 2.],
                [0.5, 0.5, 2.],
                [-0.5, 0.5, 2.],
            ]
            .map(DVec3::from_array),
        );
        shell.apply_draw_quads();
        let after = shell.canvas.mesh().unwrap().clone();
        assert_eq!(forge_mesh::objects::face_counts(&after), [6, 6, 1]);
        assert_eq!(after.object_label(after.active_object()), "Retopo");
        assert_eq!(
            &after.positions()[..before.vertex_count()],
            before.positions()
        );
        assert_eq!(after.vertex_count(), before.vertex_count() + 4);
        assert!(std::sync::Arc::ptr_eq(
            &reference,
            shell.reference.as_ref().unwrap()
        ));
        assert!(!shell.draw_quads_open);
        assert_eq!(shell.canvas.draw_quads_tally(), (0, 0));
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &before);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &original);
        shell.run(Command::Redo);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn unsharp_preview_moves_points_and_cancel_restores() {
        use super::{AppPaths, Shell};
        let root = std::env::temp_dir().join(format!("meshforge-unsharp-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        // A box with one corner nudged, so smoothing has something to move.
        let mut mesh = forge_mesh::test_meshes::quad_box(2.);
        let p0 = mesh.positions()[0];
        mesh.set_position(0, [p0[0] + 0.5, p0[1], p0[2]]);
        let original = mesh.clone();
        shell.show_mesh(mesh);

        let ctx = egui::Context::default();
        shell.start_unsharp(&ctx);
        // Wait for the worker thread, then take the preview.
        for _ in 0..500 {
            shell.poll_unsharp(&ctx);
            if shell.unsharp_tool.running.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(
            shell.unsharp_tool.running.is_none(),
            "the worker did not finish"
        );
        assert!(shell.unsharp_tool.previewing, "no preview was shown");
        let previewed = shell.canvas.mesh().unwrap().clone();
        assert_ne!(
            previewed.positions(),
            original.positions(),
            "unsharp moved no points"
        );

        shell.cancel_unsharp();
        assert!(!shell.unsharp_tool.previewing);
        assert_eq!(
            shell.canvas.mesh().unwrap().positions(),
            original.positions(),
            "cancel did not restore the original surface"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    /// A fresh headless shell and its scratch directory (F02/F03 tests).
    fn demo_shell(label: &str) -> (super::Shell, std::path::PathBuf) {
        use super::{AppPaths, Shell};
        let root = std::env::temp_dir().join(format!(
            "meshforge-{label}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&root).unwrap();
        let shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        (shell, root)
    }

    #[test]
    fn a_dropped_worker_releases_the_tool_and_leaves_the_mesh() {
        // F03: a worker that ends without sending (a crash) must not leave the
        // tool waiting forever; it reports a failure and keeps the mesh.
        let (mut shell, root) = demo_shell("f03drop");
        shell.show_mesh(forge_mesh::test_meshes::quad_box(2.));
        let before = shell.canvas.mesh().unwrap().positions().to_vec();
        let (tx, rx) = std::sync::mpsc::channel::<super::EditOutcome>();
        drop(tx); // the sender is gone: try_recv sees Disconnected
        let token = shell.job_token();
        shell.unsharp_tool.running = Some((rx, token, std::time::Instant::now()));
        shell.poll_unsharp(&egui::Context::default());
        assert!(shell.unsharp_tool.running.is_none(), "busy state released");
        assert!(!shell.unsharp_tool.previewing, "no preview applied");
        assert_eq!(
            shell.canvas.mesh().unwrap().positions(),
            before.as_slice(),
            "a failed worker left the mesh unchanged"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn a_stale_preview_result_is_dropped_not_applied() {
        // F02: a real, non-empty edit whose token is from an older preview
        // generation (an undo/redo or a new mesh happened while it ran) must
        // not touch the current mesh.
        let (mut shell, root) = demo_shell("f02stale");
        shell.show_mesh(forge_mesh::test_meshes::quad_box(2.));
        let before = shell.canvas.mesh().unwrap().positions().to_vec();
        let edit = forge_mesh::history::Edit {
            moved: vec![(
                0,
                before[0],
                [before[0][0] + 5.0, before[0][1], before[0][2]],
            )],
            ..Default::default()
        };
        let (tx, rx) = std::sync::mpsc::channel::<super::EditOutcome>();
        tx.send(super::EditOutcome::Changed(Box::new(edit)))
            .unwrap();
        drop(tx);
        let stale = super::JobToken {
            source: shell.model_state(),
            object: shell.canvas.mesh().unwrap().active_object(),
            request: shell.preview_gen.wrapping_sub(1),
        };
        shell.unsharp_tool.running = Some((rx, stale, std::time::Instant::now()));
        shell.poll_unsharp(&egui::Context::default());
        assert!(shell.unsharp_tool.running.is_none());
        assert!(!shell.unsharp_tool.previewing, "a stale result was applied");
        assert_eq!(
            shell.canvas.mesh().unwrap().positions(),
            before.as_slice(),
            "a stale preview must not edit the mesh"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn an_unchanged_result_shows_no_preview() {
        // F03: a genuine no-op is distinct from a preview; nothing is applied.
        let (mut shell, root) = demo_shell("f03nochange");
        shell.show_mesh(forge_mesh::test_meshes::quad_box(2.));
        let (tx, rx) = std::sync::mpsc::channel::<super::EditOutcome>();
        tx.send(super::EditOutcome::Unchanged).unwrap();
        drop(tx);
        let token = shell.job_token();
        shell.unsharp_tool.running = Some((rx, token, std::time::Instant::now()));
        shell.poll_unsharp(&egui::Context::default());
        assert!(shell.unsharp_tool.running.is_none());
        assert!(
            !shell.unsharp_tool.previewing,
            "an unchanged result shows no preview"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn cancel_after_invalidation_does_not_roll_back() {
        // F02: once a shown preview is invalidated (as Undo/Redo/Clear/replace
        // do), Cancel must not undo — or it would remove an unrelated edit.
        let (mut shell, root) = demo_shell("f02cancel");
        let mut mesh = forge_mesh::test_meshes::quad_box(2.);
        let p0 = mesh.positions()[0];
        mesh.set_position(0, [p0[0] + 0.5, p0[1], p0[2]]);
        shell.show_mesh(mesh);
        let ctx = egui::Context::default();
        shell.start_unsharp(&ctx);
        for _ in 0..500 {
            shell.poll_unsharp(&ctx);
            if shell.unsharp_tool.running.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(shell.unsharp_tool.previewing, "no preview was shown");
        let shown = shell.canvas.mesh().unwrap().positions().to_vec();
        shell.invalidate_previews();
        assert!(!shell.unsharp_tool.previewing, "preview not invalidated");
        shell.cancel_unsharp();
        assert_eq!(
            shell.canvas.mesh().unwrap().positions(),
            shown.as_slice(),
            "cancel rolled back after the preview was invalidated"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn deform_arap_translates_a_single_handle_and_cancel_restores() {
        use super::{AppPaths, Shell};
        let root = std::env::temp_dir().join(format!("meshforge-deform-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        // A box with a one-vertex "handle" group; no anchor, so ARAP should
        // translate the whole (single-object) mesh rigidly by the handle move.
        let mut mesh = forge_mesh::test_meshes::quad_box(2.);
        let g = mesh.insert_vertex_group(0, "handle".to_string());
        mesh.set_weight(g, 0, Some(1.0));
        let original = mesh.clone();
        shell.show_mesh(mesh);
        shell.deform_handle = Some(g); // after show_mesh, which clears it
        shell.settings.deform.method = 0; // ARAP
        shell.settings.deform.translate = [1.0, 0.0, 0.0];

        let ctx = egui::Context::default();
        shell.start_deform(&ctx);
        for _ in 0..500 {
            shell.poll_deform(&ctx);
            if shell.deform_tool.running.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(
            shell.deform_tool.running.is_none(),
            "the worker did not finish"
        );
        assert!(shell.deform_tool.previewing, "no preview was shown");
        let previewed = shell.canvas.mesh().unwrap().positions().to_vec();
        let o = original.positions()[0];
        let target = [o[0] + 1.0, o[1], o[2]];
        let dist = |a: [f32; 3], b: [f32; 3]| {
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        };
        assert!(
            dist(previewed[0], target) < 1e-2,
            "handle not at its target: {:?} vs {:?}",
            previewed[0],
            target
        );

        shell.cancel_deform();
        assert!(!shell.deform_tool.previewing);
        assert_eq!(
            shell.canvas.mesh().unwrap().positions(),
            original.positions(),
            "cancel did not restore the original surface"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn merge_poisson_grafts_a_donor_and_cancel_restores() {
        use super::{AppPaths, Command, Shell};
        let root = std::env::temp_dir().join(format!("meshforge-merge-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        // A wavy grid target (object 0) with its four corners in a held group.
        let mut target = forge_mesh::test_meshes::wavy_surface(8);
        let n = target.vertex_count(); // 9 points for wavy_surface(8)
        let g = target.insert_vertex_group(0, "boundary".to_string());
        for p in [0usize, 2, 6, 8] {
            target.set_weight(g, p, Some(1.0));
        }
        shell.show_mesh(target);
        // Duplicate -> object 1 (donor, now active). Its points are appended at
        // ids n..2n but in face-encounter order, so find the donor's centre by
        // geometry (nearest the grid centre), bump it up, then re-activate the
        // target (object 0).
        shell.run(Command::Duplicate);
        let donor_c = {
            let m = shell.canvas.mesh().unwrap();
            (n..2 * n)
                .min_by(|&a, &b| {
                    let pa = m.positions()[a];
                    let pb = m.positions()[b];
                    (pa[0].powi(2) + pa[1].powi(2)).total_cmp(&(pb[0].powi(2) + pb[1].powi(2)))
                })
                .unwrap()
        };
        shell.canvas.edit_mesh(|m| {
            let p = m.positions()[donor_c];
            m.set_position(donor_c, [p[0], p[1], p[2] + 0.6]);
            m.set_active_object(0);
            true
        });
        let before = shell.canvas.mesh().unwrap().clone();
        assert_eq!(before.object_count(), 2);
        shell.merge_donor = Some(1);
        shell.merge_boundary = Some(g);
        shell.settings.merge.method = 0; // Poisson Merge

        let ctx = egui::Context::default();
        shell.start_merge(&ctx);
        for _ in 0..1000 {
            shell.poll_merge(&ctx);
            if shell.merge_tool.running.is_none() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert!(
            shell.merge_tool.running.is_none(),
            "the worker did not finish"
        );
        assert!(shell.merge_tool.previewing, "no preview was shown");
        // The donor's lifted centre is grafted onto the target (point 4).
        let previewed = shell.canvas.mesh().unwrap().positions().to_vec();
        assert!(
            previewed[4][2] > 0.1,
            "centre not grafted: z = {}",
            previewed[4][2]
        );

        shell.cancel_merge();
        assert!(!shell.merge_tool.previewing);
        assert_eq!(
            shell.canvas.mesh().unwrap().positions(),
            before.positions(),
            "cancel did not restore the original surface"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn draw_quads_toolbar_and_menu_share_canvas_mode() {
        use super::{AppPaths, Command, Shell, commands::command};
        let root = std::env::temp_dir().join(format!(
            "meshforge-draw-quads-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let m = forge_mesh::test_meshes::quad_box(2.);
        shell.show_mesh(m.clone());
        let slot = super::commands::find_slot("Draw Quads").unwrap();
        assert_eq!(command(slot.name), Some(Command::DrawQuads));
        let ctx = egui::Context::default();
        let click = |shell: &mut Shell, menu: bool| {
            let mut pos = egui::Pos2::ZERO;
            for frame in 0..3 {
                let mut input = egui::RawInput::default();
                if frame > 0 {
                    input.events.push(egui::Event::PointerMoved(pos));
                    input.events.push(egui::Event::PointerButton {
                        pos,
                        button: egui::PointerButton::Primary,
                        pressed: frame == 1,
                        modifiers: egui::Modifiers::NONE,
                    });
                }
                let mut output = ctx.run_ui(input, |ui| {
                    let r = ui.scope(|ui| {
                        if menu {
                            shell.draw_quads_menu(ui)
                        } else {
                            shell.tool_button(ui, slot)
                        }
                    });
                    pos = r.response.rect.center();
                });
                output.textures_delta.clear();
            }
        };
        shell.run(Command::Pan);
        click(&mut shell, false);
        assert!(shell.draw_quads_open);
        assert_eq!(shell.canvas.nav_tool(), super::NavTool::None);
        click(&mut shell, true);
        assert!(!shell.draw_quads_open);
        click(&mut shell, true);
        assert!(shell.draw_quads_open);
        click(&mut shell, false);
        assert!(!shell.draw_quads_open);
        shell.decimate_previewing = true;
        click(&mut shell, false);
        assert!(!shell.draw_quads_open);
        shell.decimate_previewing = false;
        shell.run(Command::GridStrokes);
        click(&mut shell, true);
        assert!(!shell.draw_quads_open);
        assert_eq!(shell.canvas.stroke_tool(), Some(Command::GridStrokes));
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        assert!(!shell.history.can_undo());
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[cfg(test)]
    fn key_shell(shell: &mut super::Shell, ctx: &egui::Context, key: egui::Key) {
        // One bare key press through the full shell frame.
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_max(
                egui::pos2(0., 0.),
                egui::pos2(1000., 800.),
            )),
            events: vec![egui::Event::Key {
                key,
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
    }

    #[cfg(test)]
    fn enter_shell(shell: &mut super::Shell, ctx: &egui::Context) {
        key_shell(shell, ctx, egui::Key::Enter);
    }

    #[cfg(test)]
    fn enter_test_shell(tag: &str) -> (super::Shell, std::path::PathBuf, forge_mesh::raw::RawMesh) {
        use super::{AppPaths, Shell};
        let root = std::env::temp_dir().join(format!(
            "meshforge-{tag}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let m = forge_mesh::test_meshes::quad_box(2.);
        shell.show_mesh(m.clone());
        (shell, root, m)
    }

    #[test]
    fn enter_confirms_grid_strokes() {
        let (mut shell, root, m) = enter_test_shell("enter-grid");
        let state = shell.model_state();
        let ctx = egui::Context::default();
        shell.canvas.stage_test_grid(&ctx, state);
        assert!(shell.canvas.strip_applicable(state));
        assert_eq!(shell.canvas.mesh().unwrap(), &m, "no history before Enter");
        assert!(!shell.history.can_undo());

        enter_shell(&mut shell, &ctx);

        assert!(
            shell.canvas.strip_source().is_none(),
            "Enter applied the grid and closed the strip"
        );
        assert_eq!(shell.canvas.mesh().unwrap().face_count(), 4);
        assert!(shell.history.can_undo());
        shell.run(super::Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn enter_leaves_an_unapplyable_grid_editable() {
        let (mut shell, root, m) = enter_test_shell("enter-grid-empty");
        shell.run(super::Command::GridStrokes);
        let state = shell.model_state();
        assert_eq!(shell.canvas.strip_source(), Some(state));
        assert!(!shell.canvas.strip_applicable(state));

        let ctx = egui::Context::default();
        enter_shell(&mut shell, &ctx);

        assert_eq!(
            shell.canvas.strip_source(),
            Some(state),
            "Enter on an empty grid leaves it open and editable"
        );
        assert_eq!(shell.canvas.mesh().unwrap(), &m, "mesh unchanged");
        assert!(!shell.history.can_undo());
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn enter_confirms_patch_fill_and_escape_still_cancels() {
        use super::{AppPaths, Shell};
        let root = std::env::temp_dir().join(format!(
            "meshforge-enter-patch-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        // A box with one face removed and a rim edge selected patches against
        // the whole box as reference.
        let reference = forge_mesh::test_meshes::quad_box(2.);
        let mut mesh = reference.clone();
        mesh.set_removed(1, true);
        mesh.set_edge_selected(4, 5, true);
        shell.show_mesh(mesh.clone());
        let state = shell.model_state();
        let ctx = egui::Context::default();

        // Escape still cancels an open patch, non-destructively.
        shell.canvas.open_patch(state, &reference).unwrap();
        assert_eq!(shell.canvas.patch_source(), Some(state));
        key_shell(&mut shell, &ctx, egui::Key::Escape);
        assert!(shell.canvas.patch_source().is_none());
        assert_eq!(shell.canvas.mesh().unwrap(), &mesh);
        assert!(!shell.history.can_undo());

        // Enter applies the patch, the Apply button's action.
        shell.canvas.open_patch(state, &reference).unwrap();
        key_shell(&mut shell, &ctx, egui::Key::Enter);
        assert!(
            shell.canvas.patch_source().is_none(),
            "Enter applied the patch and closed it"
        );
        assert!(shell.history.can_undo());
        assert_ne!(shell.canvas.mesh().unwrap(), &mesh, "patch joined the rim");
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn enter_confirms_draw_quads() {
        let (mut shell, root, _m) = enter_test_shell("enter-draw-quads");
        let ctx = egui::Context::default();
        shell.run(super::Command::DrawQuads);
        assert!(shell.draw_quads_open);

        // Stage one finished quad on the box front face (before any ui frame, so
        // the pick is still available to stage_test_quad).
        shell.canvas.stage_test_quad(
            [
                [-0.5, -0.5, 2.],
                [0.5, -0.5, 2.],
                [0.5, 0.5, 2.],
                [-0.5, 0.5, 2.],
            ]
            .map(forge_geom::DVec3::from_array),
        );
        assert_eq!(shell.canvas.draw_quads_tally(), (1, 0));

        // Enter adds the Retopo object and closes the tool.
        enter_shell(&mut shell, &ctx);
        assert!(!shell.draw_quads_open, "Enter applied the drawn quads");
        assert!(shell.history.can_undo());
        assert_eq!(shell.canvas.draw_quads_tally(), (0, 0));

        // With the tool closed, Enter is a harmless no-op.
        let after = shell.canvas.mesh().unwrap().clone();
        enter_shell(&mut shell, &ctx);
        assert_eq!(shell.canvas.mesh().unwrap(), &after);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn a_tap_dispatches_through_the_user_keymap() {
        use crate::keys;
        let (mut shell, root, _m) = enter_test_shell("keymap-tap");
        // Default pairing: Right Ctrl toggles the panel, Right Alt opens the
        // pie (leaves the panel alone).
        assert!(!shell.settings.panel_open);
        shell.key_tap(keys::TapKey::RightCtrl);
        assert!(shell.settings.panel_open, "Right Ctrl toggled the panel");
        shell.key_tap(keys::TapKey::RightAlt);
        assert!(
            shell.settings.panel_open,
            "Right Alt did not touch the panel"
        );
        shell.key_tap(keys::TapKey::RightCtrl);
        assert!(!shell.settings.panel_open);

        // Remap: give Right Alt to the panel, which steals it from the pie and
        // frees Right Ctrl.
        shell
            .settings
            .keys
            .set(keys::PANEL, Some(keys::TapKey::RightAlt));
        shell.key_tap(keys::TapKey::RightAlt);
        assert!(shell.settings.panel_open, "Right Alt now toggles the panel");
        let before = shell.settings.panel_open;
        shell.key_tap(keys::TapKey::RightCtrl);
        assert_eq!(
            shell.settings.panel_open, before,
            "Right Ctrl is unbound and does nothing"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn a_chord_runs_the_bound_command_only_on_an_exact_match() {
        use crate::keys;
        let (mut shell, root, _m) = enter_test_shell("keymap-chord");
        // A fresh context per frame, so a key pressed in one frame is not read
        // as auto-repeat in the next (which the dispatch rightly ignores).
        let chord_frame = |shell: &mut super::Shell, key: egui::Key, mods: egui::Modifiers| {
            let ctx = egui::Context::default();
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_max(
                    egui::pos2(0., 0.),
                    egui::pos2(1000., 800.),
                )),
                events: vec![egui::Event::Key {
                    key,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: mods,
                }],
                focused: true,
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| shell.ui(ui));
            out.textures_delta.clear();
        };

        // Bind Ctrl+Shift+D to Duplicate.
        shell.settings.keys.set_chord(
            "Duplicate",
            Some(keys::Chord {
                ctrl: true,
                shift: true,
                alt: false,
                key: "D".into(),
            }),
        );
        let before = shell.canvas.mesh().unwrap().object_count();

        // A near-miss (Ctrl+D, no Shift) must not fire: modifiers match exactly.
        let ctrl_only = egui::Modifiers {
            alt: false,
            ctrl: true,
            shift: false,
            mac_cmd: false,
            command: true,
        };
        chord_frame(&mut shell, egui::Key::D, ctrl_only);
        assert_eq!(
            shell.canvas.mesh().unwrap().object_count(),
            before,
            "Ctrl+D is not the chord"
        );

        // The exact chord duplicates the active object.
        let ctrl_shift = egui::Modifiers {
            alt: false,
            ctrl: true,
            shift: true,
            mac_cmd: false,
            command: true,
        };
        chord_frame(&mut shell, egui::Key::D, ctrl_shift);
        assert_eq!(
            shell.canvas.mesh().unwrap().object_count(),
            before + 1,
            "Ctrl+Shift+D ran Duplicate"
        );
        assert!(shell.history.can_undo());
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn applying_the_common_preset_binds_its_chords_and_reset_clears_them() {
        use crate::keys;
        let (mut shell, root, _m) = enter_test_shell("keymap-preset");
        let chord_frame = |shell: &mut super::Shell, key: egui::Key, mods: egui::Modifiers| {
            let ctx = egui::Context::default();
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_max(
                    egui::pos2(0., 0.),
                    egui::pos2(1000., 800.),
                )),
                events: vec![egui::Event::Key {
                    key,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: mods,
                }],
                focused: true,
                ..Default::default()
            };
            let mut out = ctx.run_ui(input, |ui| shell.ui(ui));
            out.textures_delta.clear();
        };
        let ctrl_shift = egui::Modifiers {
            alt: false,
            ctrl: true,
            shift: true,
            mac_cmd: false,
            command: true,
        };

        // The factory keymap leaves Duplicate unbound, so the chord does nothing.
        let before = shell.canvas.mesh().unwrap().object_count();
        chord_frame(&mut shell, egui::Key::D, ctrl_shift);
        assert_eq!(
            shell.canvas.mesh().unwrap().object_count(),
            before,
            "factory keymap has no Ctrl+Shift+D"
        );

        // Apply the Common preset (as the Preferences button does): its
        // Ctrl+Shift+D now runs Duplicate.
        let common = keys::presets()
            .into_iter()
            .find(|(n, _)| *n == "Common")
            .map(|(_, m)| m)
            .unwrap();
        shell.settings.keys = common;
        chord_frame(&mut shell, egui::Key::D, ctrl_shift);
        assert_eq!(
            shell.canvas.mesh().unwrap().object_count(),
            before + 1,
            "Common's Ctrl+Shift+D ran Duplicate"
        );

        // Reset to factory clears the command chords again.
        let now = shell.canvas.mesh().unwrap().object_count();
        shell.settings.keys = keys::Keymap::default();
        chord_frame(&mut shell, egui::Key::D, ctrl_shift);
        assert_eq!(
            shell.canvas.mesh().unwrap().object_count(),
            now,
            "reset to factory unbound Ctrl+Shift+D"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    // A single key-press frame with a fresh context (so a key pressed in one
    // frame is never read as auto-repeat in the next).
    fn press_frame(shell: &mut super::Shell, key: egui::Key, mods: egui::Modifiers) {
        let ctx = egui::Context::default();
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_max(
                egui::pos2(0., 0.),
                egui::pos2(1000., 800.),
            )),
            events: vec![egui::Event::Key {
                key,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: mods,
            }],
            focused: true,
            ..Default::default()
        };
        let mut out = ctx.run_ui(input, |ui| shell.ui(ui));
        out.textures_delta.clear();
    }

    #[test]
    fn capturing_a_chord_binds_it_and_suppresses_the_command() {
        use crate::keys;
        let (mut shell, root, _m) = enter_test_shell("keymap-capture");
        let ctrl_shift = egui::Modifiers {
            alt: false,
            ctrl: true,
            shift: true,
            mac_cmd: false,
            command: true,
        };
        // Duplicate already answers to Ctrl+Shift+D.
        shell.settings.keys.set_chord(
            "Duplicate",
            Some(keys::Chord {
                ctrl: true,
                shift: true,
                alt: false,
                key: "D".into(),
            }),
        );
        let before = shell.canvas.mesh().unwrap().object_count();

        // Arm Hide for capture, then press Ctrl+Shift+D: the press is captured,
        // not dispatched, so Duplicate does not run; Hide steals the chord and
        // capture disarms.
        shell.capturing_chord = Some("Hide".to_string());
        press_frame(&mut shell, egui::Key::D, ctrl_shift);
        assert_eq!(
            shell.canvas.mesh().unwrap().object_count(),
            before,
            "the captured press did not dispatch Duplicate"
        );
        assert_eq!(shell.capturing_chord, None, "capture disarmed");
        assert_eq!(
            shell.settings.keys.chord_for("Hide"),
            Some(&keys::Chord {
                ctrl: true,
                shift: true,
                alt: false,
                key: "D".into(),
            }),
            "Hide captured Ctrl+Shift+D"
        );
        assert_eq!(
            shell.settings.keys.chord_for("Duplicate"),
            None,
            "the chord was stolen from Duplicate"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn escape_cancels_capture_without_binding() {
        let (mut shell, root, _m) = enter_test_shell("keymap-capture-esc");
        shell.capturing_chord = Some("Hide".to_string());
        press_frame(&mut shell, egui::Key::Escape, egui::Modifiers::NONE);
        assert_eq!(shell.capturing_chord, None, "Esc disarmed capture");
        assert_eq!(
            shell.settings.keys.chord_for("Hide"),
            None,
            "nothing bound on cancel"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn a_bare_or_reserved_press_does_not_bind() {
        let (mut shell, root, _m) = enter_test_shell("keymap-capture-reject");
        // A bare key (no modifier) is not a valid chord.
        shell.capturing_chord = Some("Hide".to_string());
        press_frame(&mut shell, egui::Key::G, egui::Modifiers::NONE);
        assert_eq!(shell.capturing_chord, None, "a bare key disarmed capture");
        assert_eq!(
            shell.settings.keys.chord_for("Hide"),
            None,
            "a bare key bound nothing"
        );
        // Ctrl+Z is reserved for Undo and cannot be captured.
        let ctrl = egui::Modifiers {
            alt: false,
            ctrl: true,
            shift: false,
            mac_cmd: false,
            command: true,
        };
        shell.capturing_chord = Some("Hide".to_string());
        press_frame(&mut shell, egui::Key::Z, ctrl);
        assert_eq!(shell.capturing_chord, None, "a reserved chord disarmed");
        assert_eq!(
            shell.settings.keys.chord_for("Hide"),
            None,
            "a reserved chord bound nothing"
        );
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn object_toolbar_duplicate_hide_show_and_history() {
        use super::{AppPaths, Command, Shell, commands::command};
        let root = std::env::temp_dir().join(format!("meshforge-hide-show-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let m = forge_mesh::test_meshes::quad_box(2.);
        shell.show_mesh(m.clone());
        shell.decimate_previewing = true;
        shell.run(command("Duplicate").unwrap());
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.decimate_previewing = false;
        shell.run(command("Duplicate").unwrap());
        let copy = shell.canvas.mesh().unwrap().clone();
        assert_eq!(copy.active_object(), 1);
        shell.run(command("Hide").unwrap());
        let hidden = shell.canvas.mesh().unwrap().clone();
        assert!(hidden.face_visible(0) && !hidden.face_visible(6));
        shell.run(command("Show").unwrap());
        assert!(shell.canvas.mesh().unwrap().face_visible(6));
        for expected in [&hidden, &copy, &m] {
            shell.run(Command::Undo);
            assert_eq!(shell.canvas.mesh().unwrap(), expected);
        }
        for expected in [&copy, &hidden] {
            shell.run(Command::Redo);
            assert_eq!(shell.canvas.mesh().unwrap(), expected);
        }
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn dissolve_command_respects_preview_and_undo_redo() {
        check_edge_command("Dissolve", 1);
    }

    #[test]
    fn rotate_command_respects_preview_and_undo_redo() {
        check_edge_command("Rotate Edge", 2);
    }

    #[test]
    fn merge_command_respects_preview_and_undo_redo() {
        check_edge_command("Merge", 1);
    }

    #[test]
    fn delete_command_respects_preview_and_undo_redo() {
        check_edge_command("Delete", 1);
    }

    #[test]
    fn make_face_command_respects_preview_and_undo_redo() {
        check_edge_command("Make Face", 6);
    }

    fn check_edge_command(name: &str, expected: usize) {
        use super::{AppPaths, Command, RawMesh, Shell, commands};
        let root = std::env::temp_dir().join(format!("meshforge-{name}-{}", std::process::id()));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let mut m = RawMesh::new("square");
        for p in [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 2, 3]);
        if name == "Make Face" {
            m = forge_mesh::test_meshes::quad_box(2.);
            m.set_removed(1, true);
            let edit = forge_mesh::selection::change(
                &m,
                &forge_mesh::selection::Found::Edges(vec![[4, 5], [5, 6], [6, 7], [7, 4]]),
                forge_mesh::selection::Mode::Set,
            )
            .into_edit();
            forge_mesh::history::History::default().apply(&mut m, edit);
            shell
                .canvas
                .set_select_kind(forge_mesh::selection::Kind::Edges);
        } else if name == "Delete" {
            let edit = forge_mesh::selection::change(
                &m,
                &forge_mesh::selection::Found::Faces(vec![0]),
                forge_mesh::selection::Mode::Set,
            )
            .into_edit();
            forge_mesh::history::History::default().apply(&mut m, edit);
            shell
                .canvas
                .set_select_kind(forge_mesh::selection::Kind::Faces);
        } else if name == "Merge" {
            m.set_point_selected(0, true);
            m.set_point_selected(1, true);
            m.set_edge_selected(0, 1, true);
        } else {
            m.set_edge_selected(0, 2, true);
        }
        shell.show_mesh(m.clone());
        let cmd = commands::command(name).unwrap();
        shell.decimate_previewing = true;
        shell.run(cmd);
        assert!(!shell.history.can_undo());
        shell.decimate_previewing = false;
        shell.run(cmd);
        let changed = shell.canvas.mesh().unwrap().clone();
        assert_eq!(changed.live_face_count(), expected);
        if cmd == Command::MakeFace {
            assert!(changed.is_selected(6));
            assert_eq!(changed.face(6).len(), 4);
        }
        if cmd == Command::Delete {
            assert!(!changed.is_live(0));
            assert!(changed.is_live(1));
            assert_eq!(changed.face_count(), 2);
            assert_eq!(changed.selected_point_count(), 0);
            assert!(!shell.history.can_redo());
        }
        if cmd == Command::Merge {
            assert_eq!(changed.positions()[0], [0.5, 0., 0.]);
            assert_eq!(changed.selected_point_count(), 1);
            assert!(changed.selected_edges().is_empty());
        }
        assert!(!changed.is_edge_selected(0, 2));
        assert_eq!(changed.is_edge_selected(1, 3), cmd == Command::RotateEdge);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap(), &m);
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap(), &changed);
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn values_show_only_the_decimals_they_need() {
        assert_eq!(trimmed(1.0), "1");
        assert_eq!(trimmed(0.05), "0.05");
        assert_eq!(trimmed(0.0001), "0.0001");
        assert_eq!(trimmed(1.234_567_8), "1.234568");
        assert_eq!(trimmed(-0.000_000_1), "0");
        assert_eq!(trimmed(50.0), "50");
    }

    #[test]
    fn the_profile_wall_falls_back_to_the_preference() {
        use super::wall_in_use;
        let resin = forge_io::suite::Profile {
            name: "Resin".into(),
            min_wall_mm: Some(1.5),
            ..Default::default()
        };
        assert_eq!(
            wall_in_use(Some(&resin), Some(0.8)),
            (Some(1.5), "From Profile Resin".to_owned())
        );
        let blank = forge_io::suite::Profile {
            name: "Clay".into(),
            ..Default::default()
        };
        assert_eq!(
            wall_in_use(Some(&blank), Some(0.8)),
            (Some(0.8), "From Preferences".to_owned())
        );
        assert_eq!(
            wall_in_use(None, None),
            (None, "From Preferences".to_owned())
        );
    }
}

#[cfg(test)]
mod recovery_tests {
    use super::*;
    #[test]
    fn failed_recovery_write_retries_same_revision_before_forgetting_original() {
        let root = std::env::temp_dir().join(format!(
            "meshforge-recovery-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let paths = || AppPaths {
            config: root.clone(),
            data: root.clone(),
            state: root.clone(),
        };
        let ctx = egui::Context::default();
        let mut cloud = forge_mesh::raw::RawMesh::new("scan");
        cloud.add_vertex([5., 6., 7.]);
        let mut first = Shell::new(paths(), None);
        first.show_mesh(cloud);
        first.files.saved = false;
        first.autosave_now(&ctx);
        let wait = |s: &mut Shell| {
            let start = std::time::Instant::now();
            while s.autosaving.is_some() {
                assert!(start.elapsed().as_secs() < 10);
                s.autosave_tick(&ctx);
                std::thread::yield_now();
            }
        };
        wait(&mut first);
        assert_eq!(first.autosaved, Some(first.model_state()));
        drop(first);
        let mut s = Shell::new(paths(), None);
        let copy = s.recover.pop().unwrap();
        let original = copy.model.clone();
        s.show_mesh(forge_io::open(&original, 1.).unwrap().mesh);
        s.files.saved = false;
        s.settings.autosave_minutes = 1;
        s.recovery_original = Some(copy);
        let lock = std::fs::read_dir(root.join("autosave"))
            .unwrap()
            .flatten()
            .map(|e| e.path())
            .find(|p| {
                p.extension().is_some_and(|e| e == "lock") && p.with_extension("a.ply") != original
            })
            .unwrap();
        let blocked = lock.with_extension("a.ply.part");
        std::fs::create_dir(&blocked).unwrap();
        s.autosave_now(&ctx);
        wait(&mut s);
        assert!(original.exists());
        assert!(s.autosaved.is_none());
        assert!(s.autosave_due.is_some());
        std::fs::remove_dir(blocked).unwrap();
        s.autosave_due = Some(std::time::Instant::now());
        s.autosave_tick(&ctx);
        wait(&mut s);
        assert_eq!(s.autosaved, Some(s.model_state()));
        assert!(!original.exists());
        s.autosave.finish();
        assert_eq!(std::fs::read_dir(root.join("autosave")).unwrap().count(), 0);
        std::fs::remove_dir_all(root).unwrap();
    }
}
