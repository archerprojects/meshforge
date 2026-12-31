//! MeshForge — 3D canvas | v1.0.0 | Thursday 31 December 2026
//!
//! Hosts the camera and the renderer, and turns input into camera moves:
//!
//! * middle drag orbits; Shift + middle drag pans;
//! * the wheel zooms toward the point under the cursor: the mesh's surface
//!   there, found by a ray cast through a BVH (`forge_geom::bvh`); with no
//!   surface under the cursor, or while the BVH is still being built, the
//!   plane through the camera's target facing the camera;
//! * the navigation tools (Orbit, Pan, Zoom icons) make left drag orbit, pan
//!   or zoom; Esc stops them.
//!
//! **View pie.** Eight choices round a centre, in Blender's layout: Right,
//! Back, Top, Front, Left, Iso, Bottom and Zoom Extents. It opens at the
//! canvas centre from the Operations Bar's icon, and at the cursor from a
//! tap of right Alt (a second tap closes it); moving toward a choice highlights it, a click chooses
//! it, and a click in the centre or Esc closes it. Zoom Extents frames the
//! shown mesh; with none it is shown faded.
//!
//! **3D cursor and origin** (SD-MF-012 part two; SketchSmith 1.6.0,
//! 83ca34a). Shift + right-click puts the cursor on the surface under the
//! pointer, or on empty canvas in the plane through it facing the view; it
//! is drawn as Blender's red and white ring. Shift+S opens its snap pie
//! (`pivot::Snap`): release S over a choice, or click one; Esc closes. A
//! move of the selection is one undo step, handed over as a Tweak move is.
//! The object origin is drawn as a small orange dot; it goes back to the
//! world origin when a file opens.
//!
//! **Drain holes** (SD-MF-005). While Hollow's Place Holes is on, a click
//! on the surface places a hole there, its way in against the face's
//! normal, and a right-click near one takes it away; the holes are drawn as
//! rings, placed solid and proposed dashed.
//!
//! **Mesh.** One mesh is shown at a time for now ([`Canvas::set_mesh`]); it
//! is uploaded to the GPU once, and the view frames it. An edit
//! ([`Canvas::edit_mesh`]) uploads it again and keeps the view. [`Canvas::clear`]
//! (File → New) takes it away and puts the view back to its start.
//!
//! **Picking.** The BVH is built on a worker thread each time a mesh is
//! shown (a ten-million-triangle scan takes a moment); a newer mesh, or
//! File → New, drops a build still running. Its result arrives with the
//! next frame ([`Canvas::ui`]).
//!
//! **Fault overlay.** The fault outlines are drawn by the renderer through
//! the mesh ([`Canvas::set_overlay`]); the dots are drawn over the canvas by
//! `faults.rs`, which places them with [`Canvas::project`] and
//! [`Canvas::dot_line`] and frames a clicked fault with [`Canvas::frame`].
//!
//! **Selection** (`select.rs`). With a select tool on, left button input
//! selects points, edges or faces, by the select mode
//! ([`Canvas::set_select_kind`]): a click (Tweak), a dragged box, a drawn
//! lasso or a painted circle. In Solid, what shows is found in a face-ID
//! image of the view (`forge_render::renderer`), drawn again only when the
//! view, the canvas size or the mesh has changed since; in X-Ray and
//! Wireframe, by where things fall on screen, front and back. Box, Lasso
//! and Tweak hand their flips to the shell when the drag ends
//! ([`Canvas::take_selection`]), which applies them as one undo step
//! ([`Canvas::edit_marks`]); Circle shows what it paints as it goes and
//! hands the flips over when the button goes up. Tweak lights the face,
//! point or edge it would take. Middle drag and the wheel still move the
//! view.
//!
//! **Outline** (`outline.rs`). Clicks and drags put points on the surface,
//! each at the mesh point nearest the cursor's hit; the line between them
//! follows the mesh's edges and is drawn over the canvas. A click near the
//! first point closes it; a drag from a point moves it; a click on the line
//! adds a point there; a right-click on a point deletes it. A click inside
//! a closed outline selects what it rings, by the mode, as one undo step.
//! Esc, another tool, opening a file or a change to the mesh's shape drops
//! it.
//!
//! **Display.** The display switch's choices reach the renderer each frame
//! ([`Canvas::set_display`]); [`Canvas::full_display`] says whether this GPU
//! and mesh can show more than Solid and Flat.
//!
//! The scene is rendered into an offscreen texture (`forge_render::renderer`)
//! and shown as an image filling the canvas area.

mod strip;

use std::sync::mpsc::{Receiver, channel};

use egui::{Color32, Key, Modifiers, Pos2, Rect, Sense, Stroke, Ui, pos2};
use forge_geom::bvh::TriangleBvh;
use forge_geom::pick::RayHit;
use forge_geom::{DVec2, DVec3};
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection::{self, Element, Flips, Found, Kind, Mode, SelectHistory, Snapshot};
use forge_render::camera::{Camera, Projection, StandardView};
use forge_render::lines::{LineVertex, rel};
use forge_render::renderer::{CanvasRenderer, DrawMode, RenderStyle, Shade};

use crate::outline::{Links, Outline};
use crate::select::{
    IdImage, SelectTool, Shape, TWEAK_REACH, face_triangles, faces_by_centre, faces_of, nearest,
    segment_distance,
};
use crate::settings::{DisplayMode, Shading};

/// How far a fault dot stands off the surface: this share of the mesh's
/// size (its box's diagonal).
pub const STALK_SHARE: f64 = 0.10;
/// A fault dot's line is never shorter than this on screen, in points.
pub const STALK_MIN_PX: f32 = 30.0;
/// Nor longer than this, so zoomed in the dot stays beside its fault
/// (Overwatch, Tuesday 10 November 2026: it went off the canvas and
/// vanished as you closed in).
pub const STALK_MAX_PX: f32 = 90.0;

/// Wheel zoom sensitivity: factor = exp(−scroll_points × this).
const WHEEL_ZOOM: f64 = 0.0015;
/// Zoom-tool drag sensitivity, per point of vertical drag.
const DRAG_ZOOM: f64 = 0.01;

/// What left drag does while a navigation tool is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavTool {
    /// No navigation tool: left drag is free for the work tools.
    None,
    /// Left drag orbits.
    Orbit,
    /// Left drag pans.
    Pan,
    /// Left drag zooms toward the orbit target.
    Zoom,
}

/// A view pie choice.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PieChoice {
    View(StandardView),
    /// Frames the shown mesh.
    ZoomExtents,
}

/// View pie layout, Blender's: W Left, E Right, S Bottom, N Top, NW Front,
/// NE Back, SW Iso, SE Zoom Extents. Angles in screen degrees, 0° = east,
/// counter-clockwise (y up).
const PIE: [(&str, f32, PieChoice); 8] = [
    ("Right", 0.0, PieChoice::View(StandardView::Right)),
    ("Back", 45.0, PieChoice::View(StandardView::Back)),
    ("Top", 90.0, PieChoice::View(StandardView::Top)),
    ("Front", 135.0, PieChoice::View(StandardView::Front)),
    ("Left", 180.0, PieChoice::View(StandardView::Left)),
    ("Iso", 225.0, PieChoice::View(StandardView::Iso)),
    ("Bottom", 270.0, PieChoice::View(StandardView::Bottom)),
    ("Zoom Extents", 315.0, PieChoice::ZoomExtents),
];
/// Pie radius in points.
const PIE_RADIUS: f32 = 95.0;
/// Inner dead zone: the cursor must leave this circle to highlight a choice.
const PIE_DEAD: f32 = 22.0;
/// How near a point or edge a face of it must show for it to count as
/// showing, in points.
const SHOWS_REACH: f32 = 2.0;
/// A lasso takes a new point once the cursor has moved this far, in points.
const LASSO_STEP: f32 = 3.0;
/// Colour of the select shapes drawn over the canvas.
const SHAPE: Color32 = Color32::from_rgb(40, 40, 40);
/// Colour of the outline drawn on the surface.
const OUTLINE: Color32 = Color32::from_rgb(230, 120, 20);
/// A drawn outline takes a new point once the cursor has moved this far,
/// in points.
const OUTLINE_STEP: f32 = 8.0;
/// How near an outline point or its line a click must be to take it, in
/// points; a click this near the first point closes the outline.
const OUTLINE_REACH: f32 = 10.0;

/// What identifies the view a face-ID image was drawn for: the camera's
/// matrix, the image's size and the mesh upload.
type IdKey = ([f64; 16], u32, u32, u64);

/// A select drag under way.
enum Drag {
    /// A box from this corner, in points, joining by this mode.
    Box(Pos2, Mode),
    /// A lasso through these points, joining by this mode.
    Lasso(Vec<Pos2>, Mode),
    /// A circle painting: the selection when it started, the mode, what
    /// it has found so far, and in X-Ray where everything is on screen.
    Circle {
        start: Snapshot,
        mode: Mode,
        found: Found,
        screen: Option<Screen>,
    },
    /// A Tweak drag begun on the selection, moving it (SD-MF-018): the
    /// point under the press, the plane facing the camera through it (its
    /// normal), the points moving and where they started.
    Move {
        anchor: DVec3,
        normal: DVec3,
        points: Vec<u32>,
        before: Vec<[f32; 3]>,
    },
}

/// Above this many points a Tweak move is not shown live (SD-MF-018).
const LIVE_MOVE_LIMIT: usize = 200_000;

/// Where the shown mesh falls on screen, in face-ID image pixels; `None`
/// for what is removed or behind the camera.
struct Screen {
    /// Each point; only points of live faces.
    points: Vec<Option<Pos2>>,
    /// Each face's centre.
    centres: Vec<Option<Pos2>>,
    /// Every edge of a live face.
    edges: Vec<[u32; 2]>,
}

/// What Tweak would take.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Picked {
    Face(u32),
    Point(u32),
    Edge([u32; 2]),
}

/// The active element's colour: faint yellow `#fff2a0` (SD-MF-012;
/// Overwatch: "faint yellow is the active color"; SketchSmith 1.8.0's, 9561ce9).
const ACTIVE: Color32 = Color32::from_rgb(0xff, 0xf2, 0xa0);

/// The 3D cursor's ring colours, Blender's.
const CURSOR_RED: Color32 = Color32::from_rgb(230, 40, 40);
/// The object origin's dot.
const ORIGIN_DOT: Color32 = Color32::from_rgb(255, 122, 0);
/// Measure's picked points and the line between them (M08).
const MEASURE_DOT: Color32 = Color32::from_rgb(0, 170, 255);
/// Section's outline (M08).
const SECTION_LINE: Color32 = Color32::from_rgb(255, 150, 0);

/// Highlight colour of the chosen pie entry.
const PIE_HIGHLIGHT: Color32 = Color32::from_rgb(60, 110, 230);

/// The 3D canvas.
/// Measure's mode (M08, §4.8).
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum MeasureMode {
    /// Two clicks: straight-line distance and axis spans.
    Distance,
    /// One click: wall thickness straight in to the surface opposite.
    Thickness,
    /// The area and perimeter of the current face selection; clicks are left
    /// to normal selection.
    Selection,
}

pub struct Canvas {
    pub brush: crate::brush::Brush,
    pub guides: crate::guides::Paths,
    pub draft: crate::guides::Draft,
    camera: Camera,
    style: RenderStyle,
    render_state: Option<egui_wgpu::RenderState>,
    renderer: Option<CanvasRenderer>,
    /// The GPU can draw the shader-drawn display (`gpu::full_display`).
    full: bool,
    /// The rendered frame's handle in egui, once registered.
    texture: Option<egui::TextureId>,
    /// The canvas area of the last frame, in points.
    rect: Rect,
    nav: NavTool,
    /// Centre of the open view pie, if open.
    pie: Option<Pos2>,
    /// The shown mesh, if any.
    mesh: Option<RawMesh>,
    voxel_preview: Option<RawMesh>,
    relax_wire: bool,
    /// The mesh changed since it was last uploaded.
    mesh_changed: bool,
    /// The shown mesh's display triangles and their BVH, once built.
    pick: Option<Pick>,
    /// The BVH being built for the shown mesh, if any.
    building: Option<Receiver<Pick>>,
    /// The shown mesh's size: its box's diagonal, mm.
    mesh_size: f64,
    /// Inspector and Features share a GPU buffer, but close independently.
    overlay: Vec<([DVec3; 2], [f32; 4])>,
    feature_edges: Vec<([u32; 2], forge_field::features::Source)>,
    overlay_dirty: bool,
    /// Set when the pie is asked for, with where it opens (`true`: at the
    /// cursor); it opens on the canvas's next frame.
    pie_requested: Option<bool>,
    /// The select tool in use, if any.
    select: Option<SelectTool>,
    /// What the select tools pick.
    kind: Kind,
    /// The mode Operation Inputs gives the select tool in use.
    select_mode: Mode,
    /// Select Circle's diameter, in points.
    circle_diameter: f32,
    /// A select drag under way.
    drag: Option<Drag>,
    /// The face-ID image of the view, and what it was drawn for.
    ids: Option<(IdKey, IdImage)>,
    /// Each display triangle's face, for the shown mesh, once worked out.
    triangle_face: Option<Vec<u32>>,
    /// Counts the mesh's uploads, so an old face-ID image is not used.
    uploads: u64,
    /// The selection changed since it was last sent to the GPU.
    selection_changed: bool,
    /// Flips a select tool has finished, for the shell to apply.
    selection_done: Option<Flips>,
    /// A Tweak move finished, once: the shell applies it as one undo step.
    move_done: Option<Edit>,
    /// What Tweak would take, as lit.
    hover: Option<Picked>,
    /// The display triangles of the face Tweak would take.
    hover_triangles: (u32, u32),
    /// Each display triangle's three points, for the shown mesh, once
    /// worked out.
    triangle_corners: Option<Vec<u32>>,
    /// Pixels per point, as of the last frame.
    ppp: f32,
    /// Counts changes to the shown mesh's shape, for figures worked out
    /// from it.
    revision: u64,
    /// The vertex group whose weights are drawn, if any.
    weight_group: Option<usize>,
    /// The last item a Tweak click picked, where a path pick starts.
    last_pick: Option<Found>,
    /// The select history: the active element is its last item still
    /// selected (SD-MF-012).
    history: SelectHistory,
    /// The Pivot Point pie, open at this point (`.`; SD-MF-012).
    pivot_pie: Option<Pos2>,
    /// The Pivot Point in use, to ring in the pie.
    pivot: crate::pivot::PivotPoint,
    /// A Pivot Point chosen in the pie, once.
    pivot_chosen: Option<crate::pivot::PivotPoint>,
    /// The 3D cursor, mm (SD-MF-012 part two).
    cursor: DVec3,
    /// The object origin, mm, in the mesh's own space.
    origin: DVec3,
    /// The snap pie, open at this point (Shift+S).
    snap_pie: Option<Pos2>,
    /// Clicks place drain holes (SD-MF-005).
    placing_holes: bool,
    /// A per-point map drawn in the weights' place (SD-MF-008).
    point_map: Option<Vec<f32>>,
    /// The drain holes to draw: placed, then proposed; and their radius.
    holes: ([Vec<forge_rebuild::drain::Hole>; 2], f64),
    /// A drain hole placed by a click, once.
    hole_placed: Option<forge_rebuild::drain::Hole>,
    /// A placed drain hole right-clicked away, by number, once.
    hole_removed: Option<usize>,
    /// Measure (M08): clicks pick up to two surface points to measure between.
    measuring: bool,
    /// Measure's mode (M08).
    measure_mode: MeasureMode,
    /// The points picked for Measure, mm (0, 1 or 2).
    measure: Vec<DVec3>,
    /// Measure's thickness reading: the clicked point, and the far wall point
    /// with the thickness mm when the inward ray met it.
    thick: Option<(DVec3, Option<(DVec3, f64)>)>,
    strip: Option<strip::Strip>,
    patch: Option<((u64, u64), Edit)>,
    /// Draw Quads (M16): clicks place corners on the surface; four make a quad.
    drawing_quads: bool,
    /// The quad drawing in progress.
    draw: forge_retopo::draw::Draw,
    /// Section's outline segments to draw (M08), mm.
    section: Vec<[DVec3; 2]>,
    /// Which unweighted points show black (View → Zero Weights).
    zero_weights: forge_render::mesh::ZeroWeights,
    /// The last frame's input and draw times, ms (diagnostic, 0.0.47).
    pub times: (f64, f64),
    /// The outline on the surface, if any.
    outline: Option<Outline>,
    /// The shown mesh's point-to-face links and the revision they are
    /// for, once Outline needs them.
    links: Option<(u64, Links)>,
    /// The outline point being dragged.
    moving: Option<usize>,
    /// An outline being drawn by dragging.
    drawing: bool,
    /// A message for the status line, once.
    message: Option<String>,
}

impl Canvas {
    /// Creates the canvas. Without a render state nothing is drawn and a
    /// message says so.
    pub fn new(render_state: Option<egui_wgpu::RenderState>) -> Self {
        let full = render_state
            .as_ref()
            .is_some_and(|rs| crate::gpu::full_display(&rs.adapter, &rs.device));
        log::info!("canvas: full display {}", if full { "on" } else { "off" });
        Self {
            full,
            camera: Camera::default(),
            brush: Default::default(),
            guides: Default::default(),
            draft: Default::default(),
            style: RenderStyle::default(),
            render_state,
            renderer: None,
            texture: None,
            rect: Rect::NOTHING,
            nav: NavTool::None,
            pie: None,
            pie_requested: None,
            mesh: None,
            voxel_preview: None,
            relax_wire: false,
            mesh_changed: false,
            pick: None,
            building: None,
            overlay: Vec::new(),
            feature_edges: Vec::new(),
            overlay_dirty: false,
            mesh_size: 0.0,
            select: None,
            kind: Kind::Faces,
            select_mode: Mode::Set,
            circle_diameter: 50.0,
            drag: None,
            ids: None,
            triangle_face: None,
            uploads: 0,
            selection_changed: false,
            selection_done: None,
            move_done: None,
            hover: None,
            hover_triangles: (0, 0),
            triangle_corners: None,
            ppp: 1.0,
            weight_group: None,
            zero_weights: forge_render::mesh::ZeroWeights::None,
            last_pick: None,
            history: SelectHistory::default(),
            pivot_pie: None,
            pivot: crate::pivot::PivotPoint::MedianPoint,
            pivot_chosen: None,
            cursor: DVec3::ZERO,
            origin: DVec3::ZERO,
            snap_pie: None,
            placing_holes: false,
            point_map: None,
            holes: (Default::default(), 0.0),
            hole_placed: None,
            hole_removed: None,
            measuring: false,
            measure_mode: MeasureMode::Distance,
            measure: Vec::new(),
            thick: None,
            strip: None,
            patch: None,
            drawing_quads: false,
            draw: forge_retopo::draw::Draw::default(),
            section: Vec::new(),
            revision: 0,
            times: (0.0, 0.0),
            outline: None,
            links: None,
            moving: None,
            drawing: false,
            message: None,
        }
    }

    /// The navigation tool in use.
    pub fn nav_tool(&self) -> NavTool {
        self.nav
    }

    /// Turns navigation tool `tool` on, or off if it is already on. A
    /// select tool goes off.
    pub fn toggle_nav(&mut self, tool: NavTool) {
        self.nav = if self.nav == tool {
            NavTool::None
        } else {
            tool
        };
        if self.nav != NavTool::None {
            self.set_select(None);
        }
    }

    /// The select tool in use, if any.
    pub fn select_tool(&self) -> Option<SelectTool> {
        self.select
    }

    /// Turns select tool `tool` on, or off if it is already on. A
    /// navigation tool goes off.
    pub fn toggle_select(&mut self, tool: SelectTool) {
        if self.select == Some(tool) {
            self.set_select(None);
        } else {
            self.set_select(Some(tool));
            self.nav = NavTool::None;
        }
    }

    /// What the select tools pick.
    pub fn select_kind(&self) -> Kind {
        self.kind
    }

    /// Makes the select tools pick `kind`, dropping a drag under way. The
    /// shell changes the selection to suit (`selection::switch`).
    pub fn set_select_kind(&mut self, kind: Kind) {
        self.cancel_drag();
        self.kind = kind;
        self.hover = None;
    }

    /// Puts `tool` in use, dropping a drag under way and the outline.
    fn set_select(&mut self, tool: Option<SelectTool>) {
        self.cancel_drag();
        self.drop_outline();
        self.select = tool;
    }

    /// Drops the outline.
    fn drop_outline(&mut self) {
        self.outline = None;
        self.moving = None;
        self.drawing = false;
    }

    /// A message for the status line, once.
    pub fn take_message(&mut self) -> Option<String> {
        self.message.take()
    }

    /// The select tool's mode from Operation Inputs, and Select Circle's
    /// diameter in points.
    pub fn set_select_values(&mut self, mode: Mode, circle_diameter: f32) {
        self.select_mode = mode;
        self.circle_diameter = circle_diameter.max(1.0);
    }

    /// Flips a select tool has finished, once: the shell applies them as one
    /// undo step through [`Self::edit_selection`].
    pub fn take_selection(&mut self) -> Option<Flips> {
        self.selection_done.take()
    }

    /// A Tweak move finished, once (SD-MF-018): the shell applies it as one
    /// undo step through [`Self::edit_mesh`].
    pub fn take_move(&mut self) -> Option<Edit> {
        self.move_done.take()
    }

    /// Changes the shown mesh's selection or groups with `edit`, which
    /// returns whether it changed anything; only those go to the GPU again.
    pub fn edit_marks(&mut self, edit: impl FnOnce(&mut RawMesh) -> bool) -> bool {
        let Some(mesh) = self.mesh.as_mut() else {
            return false;
        };
        let changed = edit(mesh);
        self.selection_changed |= changed;
        changed
    }

    /// Visibility affects both hover and the cached GPU face IDs.
    pub fn edit_visibility(&mut self, edit: impl FnOnce(&mut RawMesh) -> bool) -> bool {
        self.cancel_drag();
        if !self.edit_marks(edit) {
            return false;
        }
        if self
            .renderer
            .as_ref()
            .is_some_and(CanvasRenderer::needs_visibility_upload)
        {
            self.mesh_changed = true;
        }
        self.hover = None;
        self.ids = None;
        self.outline = None;
        self.overlay_dirty = true;
        true
    }

    /// Ends a drag under way without selecting; a circle's painting is
    /// taken back.
    fn cancel_drag(&mut self) {
        match (self.drag.take(), &mut self.mesh) {
            (Some(Drag::Circle { start, .. }), Some(mesh)) => {
                start.restore(mesh);
                self.selection_changed = true;
            }
            (Some(Drag::Move { points, before, .. }), Some(mesh)) => {
                for (&p, &q) in points.iter().zip(&before) {
                    mesh.set_position(p as usize, q);
                }
                self.mesh_changed = true;
            }
            _ => {}
        }
    }

    /// Where the pointer at `pos` meets the plane through `anchor` with
    /// normal `normal`.
    fn on_plane(&self, pos: Pos2, anchor: DVec3, normal: DVec3) -> Option<DVec3> {
        let (o, d) = self.camera.ray(self.ndc(pos), self.aspect());
        let den = d.dot(normal);
        (den.abs() > 1e-12).then(|| o + d * ((anchor - o).dot(normal) / den))
    }

    /// Starts a Tweak drag at `from`: a move when it begins on the
    /// selection, else a box joining by `mode` (SD-MF-018).
    fn start_tweak_drag(&mut self, from: Pos2, mode: Mode) -> Drag {
        let on_selection = match (self.pick_at(from), &self.mesh) {
            (Some(picked), Some(mesh)) => {
                let found = match picked {
                    Picked::Face(f) => Found::Faces(vec![f]),
                    Picked::Point(v) => Found::Points(vec![v]),
                    Picked::Edge(e) => Found::Edges(vec![e]),
                };
                selection::is_selected(mesh, &found)
            }
            _ => false,
        };
        if on_selection && let Some(mesh) = &self.mesh {
            let points = selection::moving_points(mesh);
            if !points.is_empty() {
                let before = points
                    .iter()
                    .map(|&p| mesh.positions()[p as usize])
                    .collect();
                let anchor = self.surface_point(from);
                let normal = self.camera.ray(DVec2::ZERO, self.aspect()).1;
                return Drag::Move {
                    anchor,
                    normal,
                    points,
                    before,
                };
            }
        }
        Drag::Box(from, mode)
    }

    /// Shows `mesh` on the canvas, framed in the view.
    pub fn set_mesh(&mut self, mesh: RawMesh) {
        self.close_strip();
        self.close_patch();
        self.clear_draw_quads();
        self.pick = None;
        self.building = Some(build_pick(&mesh));
        self.mesh_size = mesh.bounds().map_or(0.0, |(lo, hi)| {
            let d = |i: usize| f64::from(hi[i]) - f64::from(lo[i]);
            (d(0) * d(0) + d(1) * d(1) + d(2) * d(2)).sqrt()
        });
        self.cancel_drag();
        self.drop_outline();
        self.mesh = Some(mesh);
        self.last_pick = None;
        self.history.clear();
        self.origin = DVec3::ZERO;
        self.set_point_map(None);
        self.mesh_changed = true;
        self.revision += 1;
        self.brush.invalidate();
        self.guides.invalidate();
        self.draft.dismiss();
        self.feature_edges.clear();
        self.overlay_dirty = true;
        self.zoom_extents();
    }

    /// A display-only preview. File commands and history still read the source.
    pub fn voxel_preview(&mut self, preview: Option<RawMesh>) {
        if preview.is_none() && self.voxel_preview.is_none() {
            return;
        }
        self.cancel_drag();
        self.relax_wire = false;
        self.voxel_preview = preview;
        self.mesh_changed = true;
        self.overlay_dirty = true;
        self.hover = None;
        self.ids = None;
    }

    /// Edits the shown mesh with `edit`, which returns whether it changed
    /// anything; if so the mesh is uploaded again and its picking rebuilt,
    /// the view kept. Returns whether it changed.
    pub fn edit_mesh(&mut self, edit: impl FnOnce(&mut RawMesh) -> bool) -> bool {
        self.cancel_drag();
        let Some(mesh) = self.mesh.as_mut() else {
            return false;
        };
        if !edit(mesh) {
            return false;
        }
        self.outline = None;
        self.moving = None;
        self.drawing = false;
        self.mesh_changed = true;
        self.revision += 1;
        self.brush.invalidate();
        self.guides.invalidate();
        self.draft.dismiss();
        self.feature_edges.clear();
        self.overlay_dirty = true;
        self.pick = None;
        self.building = Some(build_pick(mesh));
        self.clear_draw_quads();
        self.set_point_map(None);
        true
    }

    /// Clears the canvas: no mesh, and the camera back to its start view.
    pub fn clear(&mut self) {
        self.close_strip();
        self.close_patch();
        self.clear_draw_quads();
        self.cancel_drag();
        self.drop_outline();
        self.mesh = None;
        self.last_pick = None;
        self.history.clear();
        self.revision += 1;
        self.brush.invalidate();
        self.guides.invalidate();
        self.draft.dismiss();
        self.feature_edges.clear();
        self.overlay_dirty = true;
        self.mesh_changed = true;
        self.pick = None;
        self.building = None;
        self.camera = Camera::default();
        self.pie = None;
        self.snap_pie = None;
        self.cursor = DVec3::ZERO;
        self.origin = DVec3::ZERO;
    }

    /// Shows `lines` (segments and their linear colours) over everything,
    /// through the mesh; empty for none.
    pub fn set_overlay(&mut self, lines: Vec<([DVec3; 2], [f32; 4])>) {
        self.overlay = lines;
        self.overlay_dirty = true;
    }

    /// Replace feature lines without disturbing the Inspector.
    pub fn set_features(&mut self, edges: Vec<([u32; 2], forge_field::features::Source)>) {
        self.feature_edges = edges;
        self.overlay_dirty = true;
    }

    /// The canvas area, in points.
    pub fn rect(&self) -> Rect {
        self.rect
    }

    /// Where `p` shows on screen, if in front of the camera.
    pub fn project(&self, p: DVec3) -> Option<Pos2> {
        let ndc = self.camera.project(p, self.aspect())?;
        let r = self.rect;
        Some(pos2(
            r.min.x + ((ndc.x + 1.0) * 0.5) as f32 * r.width(),
            r.min.y + ((1.0 - ndc.y) * 0.5) as f32 * r.height(),
        ))
    }

    /// A fault dot's line, on screen: from `anchor` out along `outward`
    /// (the surface's normal there), as Meshmixer's pins stand off the
    /// surface, its length [`STALK_SHARE`] of the mesh's size as seen, held
    /// between [`STALK_MIN_PX`] and [`STALK_MAX_PX`] so the dot moves in
    /// with you as you zoom. Where the dot would leave the canvas it swings
    /// to a side that is on it. Where `outward` gives no direction, the line
    /// runs up and to the right. `None` if `anchor` is off the canvas or
    /// behind the camera.
    pub fn dot_line(&self, anchor: DVec3, outward: DVec3) -> Option<(Pos2, Pos2)> {
        let from = self.project(anchor)?;
        if !self.rect.contains(from) {
            return None;
        }
        let up_right = egui::vec2(0.6, -0.8);
        let tip = outward
            .try_normalize()
            .and_then(|n| self.project(anchor + n * self.mesh_size * STALK_SHARE));
        let (dir, len) = match tip {
            Some(t) if (t - from).length() > 1.0 => {
                let v = t - from;
                (v.normalized(), v.length().clamp(STALK_MIN_PX, STALK_MAX_PX))
            }
            _ => (up_right, STALK_MIN_PX),
        };
        // Its own way first, then the other way, then the four diagonals.
        let ways = [
            dir,
            -dir,
            up_right,
            egui::vec2(-0.6, -0.8),
            egui::vec2(0.6, 0.8),
            egui::vec2(-0.6, 0.8),
        ];
        let inside = self.rect.shrink(12.0);
        let to = ways
            .iter()
            .map(|w| from + *w * len)
            .find(|to| inside.contains(*to))
            .unwrap_or(from + dir * len);
        Some((from, to))
    }

    /// Frames the box `lo`–`hi`, keeping the view's direction.
    pub fn frame(&mut self, lo: DVec3, hi: DVec3) {
        let aspect = self.aspect();
        self.camera.zoom_extents((lo, hi), aspect);
    }

    /// Counts changes to the shown mesh's shape (set, edited, cleared).
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// The shown mesh, if any.
    pub fn mesh(&self) -> Option<&RawMesh> {
        self.mesh.as_ref()
    }

    /// Frames the shown mesh; does nothing without one.
    fn zoom_extents(&mut self) {
        let Some((lo, hi)) = self.mesh.as_ref().and_then(RawMesh::bounds) else {
            return;
        };
        let v = |p: [f32; 3]| DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
        let aspect = if self.rect.is_positive() {
            self.aspect()
        } else {
            1.5
        };
        self.camera.zoom_extents((v(lo), v(hi)), aspect);
    }

    /// The display switch's choices.
    pub fn set_display(&mut self, mode: DisplayMode, shading: Shading, xray: bool) {
        self.style.mode = match mode {
            DisplayMode::Wireframe => DrawMode::Wireframe,
            DisplayMode::Solid => DrawMode::Solid,
            DisplayMode::SolidEdges => DrawMode::SolidEdges,
        };
        self.style.shade = match shading {
            Shading::Flat => Shade::Flat,
            Shading::Smooth => Shade::Smooth,
            Shading::Matcap => Shade::Matcap,
        };
        self.style.xray = xray;
    }

    /// Whether more than Solid and Flat can be shown: the GPU allows it, and
    /// the shown mesh fits its buffers.
    pub fn full_display(&self) -> bool {
        match &self.renderer {
            Some(r) => r.full_display(),
            None => self.full,
        }
    }

    /// Draws the weights of vertex group `group` (Show Weights), or none.
    pub fn set_weight_group(
        &mut self,
        group: Option<usize>,
        zero: forge_render::mesh::ZeroWeights,
    ) {
        if self.weight_group != group || self.zero_weights != zero {
            self.weight_group = group;
            self.zero_weights = zero;
            self.selection_changed = true;
        }
        self.style.groups =
            group.is_some() || self.point_map.is_some() || self.brush.map().is_some();
    }

    /// Draws `map`, one value per point in the weight colours (red 1, blue
    /// 0, −1 black), in the weights' place: the Thickness map (SD-MF-008);
    /// `None` takes it away. A change to the mesh takes it away too.
    pub fn set_point_map(&mut self, map: Option<Vec<f32>>) {
        self.point_map = map;
        self.style.groups =
            self.weight_group.is_some() || self.point_map.is_some() || self.brush.map().is_some();
        self.selection_changed = true;
    }

    /// Shows or hides the axes (View → Show Axes).
    pub fn set_show_axes(&mut self, show: bool) {
        self.style.show_axes = show;
    }

    /// The Pivot Point in use, ringed in its pie.
    pub fn set_pivot(&mut self, pivot: crate::pivot::PivotPoint) {
        self.pivot = pivot;
    }

    /// A Pivot Point chosen in the `.` pie, once.
    pub fn take_pivot_choice(&mut self) -> Option<crate::pivot::PivotPoint> {
        self.pivot_chosen.take()
    }

    /// The active element (SD-MF-012), if any.
    pub fn active_element(&self) -> Option<Element> {
        self.history.active(self.mesh.as_ref()?)
    }

    /// What Transform turns about, for the Pivot Point in use: the active
    /// element's centre falls back to the median with none.
    pub fn transform_pivot(&self) -> forge_mesh::transform::Pivot {
        use crate::pivot::PivotPoint;
        use forge_mesh::transform::Pivot;
        match self.pivot {
            PivotPoint::MedianPoint => Pivot::Median,
            PivotPoint::BoundingBoxCenter => Pivot::BoundingBox,
            PivotPoint::Cursor => Pivot::At(self.cursor.to_array()),
            PivotPoint::IndividualOrigins => Pivot::Individual,
            PivotPoint::ActiveElement => self
                .mesh
                .as_ref()
                .and_then(|m| self.active_element()?.centre(m))
                .map_or(Pivot::Median, Pivot::At),
        }
    }

    /// The 3D cursor, mm.
    pub fn cursor(&self) -> [f64; 3] {
        self.cursor.to_array()
    }

    /// Puts the 3D cursor at `at`, mm.
    pub fn set_cursor(&mut self, at: [f64; 3]) {
        self.cursor = DVec3::from(at);
    }

    /// The object origin, mm, in the mesh's own space.
    pub fn origin(&self) -> [f64; 3] {
        self.origin.to_array()
    }

    /// Puts the object origin at `at`, mm.
    pub fn set_origin(&mut self, at: [f64; 3]) {
        self.origin = DVec3::from(at);
    }

    /// Whether snap item `s` can run now: a selection for those that use
    /// it, an active element for those that go to it.
    pub fn can_snap(&self, s: crate::pivot::Snap) -> bool {
        use crate::pivot::Snap;
        let Some(mesh) = &self.mesh else {
            return s == Snap::CursorToWorldOrigin;
        };
        let selected = || !selection::moving_points(mesh).is_empty();
        match s {
            Snap::CursorToWorldOrigin => true,
            Snap::CursorToActive => self.active_element().is_some(),
            Snap::SelectionToActive => self.active_element().is_some() && selected(),
            Snap::CursorToSelected | Snap::SelectionToCursor | Snap::SelectionToCursorKeep => {
                selected()
            }
        }
    }

    /// Runs snap item `s`. The cursor moves at once; a move of the
    /// selection is handed over as a Tweak move is ([`Self::take_move`]).
    pub fn snap(&mut self, s: crate::pivot::Snap) {
        use crate::pivot::{PivotPoint, Snap};
        if !self.can_snap(s) {
            self.message = Some(match s {
                Snap::CursorToActive | Snap::SelectionToActive
                    if self.mesh.is_some() && self.active_element().is_none() =>
                {
                    "There Is No Active Element".to_owned()
                }
                _ => "Nothing Is Selected".to_owned(),
            });
            return;
        }
        if s == Snap::CursorToWorldOrigin {
            self.cursor = DVec3::ZERO;
            return;
        }
        let Some(mesh) = &self.mesh else { return };
        let points = selection::moving_points(mesh);
        let active = self
            .active_element()
            .and_then(|e| e.centre(mesh))
            .map(DVec3::from);
        let centre = if self.pivot == PivotPoint::BoundingBoxCenter {
            selection::box_centre(mesh, &points)
        } else {
            selection::median(mesh, &points)
        };
        let edit = match s {
            Snap::CursorToSelected => {
                if let Some(c) = centre {
                    self.cursor = DVec3::from(c);
                }
                None
            }
            Snap::CursorToActive => {
                if let Some(a) = active {
                    self.cursor = a;
                }
                None
            }
            Snap::SelectionToCursor => Some(selection::gather_edit(
                mesh,
                &points,
                self.cursor.to_array(),
            )),
            Snap::SelectionToActive => {
                active.map(|a| selection::gather_edit(mesh, &points, a.to_array()))
            }
            Snap::SelectionToCursorKeep => selection::median(mesh, &points).map(|m| {
                let d = self.cursor - DVec3::from(m);
                selection::move_edit(mesh, &points, d.to_array())
            }),
            Snap::CursorToWorldOrigin => None,
        };
        self.move_done = edit.filter(|e| !e.is_empty());
    }

    /// Shift + right-click: the 3D cursor onto the surface under `pos`, or
    /// on empty canvas in the plane through the cursor facing the view
    /// (Blender's).
    fn place_cursor(&mut self, pos: Pos2) {
        let (ndc, aspect) = (self.ndc(pos), self.aspect());
        let at = self.surface_hit(ndc, aspect).map(|h| h.point).or_else(|| {
            let normal = self.camera.ray(DVec2::ZERO, aspect).1;
            self.on_plane(pos, self.cursor, normal)
        });
        if let Some(at) = at {
            self.cursor = at;
        }
    }

    /// Whether clicks place drain holes, and the holes to draw (placed,
    /// then proposed) with their radius, mm.
    pub fn set_holes(
        &mut self,
        placing: bool,
        holes: [Vec<forge_rebuild::drain::Hole>; 2],
        radius: f64,
    ) {
        self.placing_holes = placing;
        self.holes = (holes, radius);
    }

    /// A drain hole placed by a click, once.
    pub fn take_hole_placed(&mut self) -> Option<forge_rebuild::drain::Hole> {
        self.hole_placed.take()
    }

    /// A placed drain hole right-clicked away, by number, once.
    pub fn take_hole_removed(&mut self) -> Option<usize> {
        self.hole_removed.take()
    }

    pub fn prepare_brush(
        &mut self,
        history: &forge_mesh::history::History,
        settings: crate::settings::BrushSettings,
        ctx: &egui::Context,
    ) {
        self.brush.settings = settings;
        self.selection_changed |= self.brush.prepare(
            self.mesh.as_ref(),
            self.revision,
            self.guides.open,
            history,
            ctx,
        );
        self.guides.sync(
            self.mesh.as_ref(),
            self.brush.surface.as_ref(),
            (self.revision, history.guide_revision()),
        );
        self.style.groups =
            self.brush.map().is_some() || self.point_map.is_some() || self.weight_group.is_some();
    }

    pub fn prepare_directions(
        &mut self,
        history: &forge_mesh::history::History,
        features: crate::settings::FeatureSettings,
        ctx: &egui::Context,
    ) {
        let input = self
            .mesh
            .as_ref()
            .zip(self.brush.surface.as_ref())
            .filter(|_| self.guides.open);
        self.overlay_dirty |=
            self.guides
                .preview
                .update(input, self.revision, history, features, ctx);
    }

    pub fn prepare_draft(
        &mut self,
        key: Option<crate::guides::DraftKey>,
        enter: bool,
        escape: bool,
        ctx: &egui::Context,
    ) {
        let input = self
            .mesh
            .as_ref()
            .zip(key)
            .map(|(m, k)| (m, self.brush.surface.as_ref(), k));
        self.overlay_dirty |= self.draft.update(input, enter, escape, ctx);
    }

    pub fn toggle_paths(&mut self, reach: f64) {
        self.toggle_guide_tool(reach, false);
    }

    pub fn toggle_guide_tool(&mut self, reach: f64, poles: bool) {
        let open = !self.guides.open || self.guides.move_poles != poles;
        self.guides.invalidate();
        self.guides.move_poles = poles;
        self.guides.open = open;
        if poles {
            self.guides.preview.show_poles = true;
            self.guides.preview.enabled = true;
        }
        self.overlay_dirty = true;
        if self.guides.open {
            self.brush.open = false;
            self.guides.reach = reach;
            self.set_select(None);
            self.nav = NavTool::None;
            self.hover = None;
        }
    }

    pub fn paths_panel(&mut self, ui: &mut Ui) {
        ui.label(if self.guides.move_poles {
            "Move Poles"
        } else {
            "Paths"
        });
        let Some(mesh) = &self.mesh else {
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
        if self.brush.failed {
            ui.weak("Surface Scan Failed");
            return;
        }
        let Some(surface) = &self.brush.surface else {
            ui.weak("Preparing Surface…");
            return;
        };
        self.guides.panel(ui, mesh, surface, &self.feature_edges);
    }

    pub fn toggle_brush(&mut self) {
        self.brush.open = !self.brush.open;
        if self.brush.open {
            self.guides.open = false;
            self.set_select(None);
            self.nav = NavTool::None;
            self.hover = None;
        }
    }

    pub(crate) fn brush_hit(&self, p: Pos2) -> Option<RayHit> {
        if !self.rect.contains(p) {
            return None;
        }
        let hit = self.visible_surface_hit(self.ndc(p))?;
        self.brush
            .surface
            .as_ref()?
            .accepts(hit.triangle)
            .then_some(hit)
    }

    fn visible_surface_hit(&self, ndc: DVec2) -> Option<RayHit> {
        let surface = self.brush.surface.as_ref()?;
        let hit = self.surface_hit(ndc, self.aspect())?;
        if surface.visible(hit.triangle) {
            return Some(hit);
        }
        // Hidden objects don't occlude the active surface. Visible objects
        // do, even when locked.
        let pick = self.pick.as_ref()?;
        let (mut origin, dir) = self.camera.ray(ndc, self.aspect());
        if self.camera.projection == Projection::Parallel {
            origin -= dir * pick.reach;
        }
        let (t, triangle) = pick
            .bvh
            .ray_hits(
                self.mesh.as_ref()?.positions(),
                &pick.triangles,
                origin,
                dir,
            )
            .into_iter()
            .filter(|(_, t)| surface.visible(*t))
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        Some(RayHit {
            t,
            triangle,
            point: origin + dir * t,
        })
    }

    /// Test occlusion in double precision. At a silhouette the ray may
    /// miss the corner or hit a farther face. Only a nearer face hides it.
    pub(crate) fn pole_visible(&self, anchor: DVec3) -> bool {
        if self.style.xray || self.style.mode == DrawMode::Wireframe {
            return true;
        }
        let Some(ndc) = self.camera.project(anchor, self.aspect()) else {
            return false;
        };
        self.pick.is_some()
            && self.visible_surface_hit(ndc).is_none_or(|hit| {
                (anchor - hit.point).dot(self.camera.forward()) <= self.mesh_size * 1e-8
            })
    }

    fn brush_radius(&self, p: Pos2) -> Option<f32> {
        let q = self.brush_hit(p)?.point;
        let edge = q + self.camera.right() * self.brush.settings.diameter * 0.5;
        Some(self.project(q)?.distance(self.project(edge)?))
    }

    fn brush_input(&mut self, ui: &Ui, response: &egui::Response) {
        let Some(mesh) = self.mesh.as_ref() else {
            return;
        };
        let primary = egui::PointerButton::Primary;
        if !ui.input(|i| i.focused) || ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape))
        {
            self.selection_changed |= self.brush.cancel(mesh);
            return;
        }
        let click = response.clicked_by(primary);
        let mut dabs = Vec::new();
        if click || response.drag_started_by(primary) {
            let press = ui
                .input(|i| i.pointer.press_origin())
                .or_else(|| response.interact_pointer_pos());
            if let Some(p) = press
                && let Some(radius) = self.brush_radius(p)
            {
                self.brush.begin(f64::from(radius));
                self.brush.samples(p, &mut dabs);
            }
        }
        if !self.brush.painting() {
            return;
        }
        if !click {
            let points = crate::brush::pointer_samples(ui);
            for p in points {
                self.brush.samples(p, &mut dabs);
            }
        }
        for p in dabs {
            if let Some(hit) = self.brush_hit(p) {
                self.selection_changed |= self.brush.dab(mesh, hit);
            }
        }
        if click || response.drag_stopped_by(primary) || !ui.input(|i| i.pointer.primary_down()) {
            self.brush.finish(mesh);
            ui.ctx().request_repaint();
        }
    }

    /// Place Holes' clicks: a left click on the surface places a hole, a
    /// right-click within reach of a placed one's centre takes it away.
    fn hole_input(&mut self, response: &egui::Response) {
        let Some(pos) = response.interact_pointer_pos() else {
            return;
        };
        if response.clicked_by(egui::PointerButton::Primary) {
            let (ndc, aspect) = (self.ndc(pos), self.aspect());
            if let (Some(hit), Some(mesh), Some(pick)) =
                (self.surface_hit(ndc, aspect), &self.mesh, &self.pick)
            {
                let t = hit.triangle as usize * 3;
                let p = |k: usize| point_of(mesh, pick.triangles[t + k]);
                let n = (p(1) - p(0)).cross(p(2) - p(0));
                if let Some(n) = n.try_normalize() {
                    self.hole_placed = Some(forge_rebuild::drain::Hole {
                        at: hit.point.to_array(),
                        inward: (-n).to_array(),
                    });
                }
            }
        } else if response.clicked_by(egui::PointerButton::Secondary) {
            self.hole_removed = self.holes.0[0]
                .iter()
                .enumerate()
                .filter_map(|(i, h)| {
                    let d = self.project(DVec3::from(h.at))?.distance(pos);
                    (d < 14.0).then_some((i, d))
                })
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(i, _)| i);
        }
    }

    /// Measure's clicks: a left click on the surface adds a point; a third
    /// click starts over from it. At most two points are kept.
    fn measure_input(&mut self, response: &egui::Response) {
        if !response.clicked_by(egui::PointerButton::Primary) {
            return;
        }
        let Some(pos) = response.interact_pointer_pos() else {
            return;
        };
        let (ndc, aspect) = (self.ndc(pos), self.aspect());
        let Some(hit) = self.surface_hit(ndc, aspect) else {
            return;
        };
        if self.measure_mode == MeasureMode::Thickness {
            // Wall thickness: the clicked face's outward normal, the ray
            // straight in to the surface opposite.
            let reading = if let (Some(mesh), Some(pick)) = (&self.mesh, &self.pick) {
                let t = hit.triangle as usize * 3;
                let p = |k: usize| point_of(mesh, pick.triangles[t + k]);
                (p(1) - p(0)).cross(p(2) - p(0)).try_normalize().map(|out| {
                    forge_analyse::thickness::thickness_at(
                        mesh.positions(),
                        &pick.triangles,
                        &pick.bvh,
                        hit.point,
                        out,
                    )
                    .map(|(d, q)| (q, d))
                })
            } else {
                None
            };
            if let Some(far) = reading {
                self.thick = Some((hit.point, far));
            }
        } else {
            if self.measure.len() >= 2 {
                self.measure.clear();
            }
            self.measure.push(hit.point);
        }
    }

    /// Whether clicks pick for Measure (M08). Turning it off clears the
    /// reading.
    pub fn set_measuring(&mut self, on: bool) {
        self.measuring = on;
        if !on {
            self.measure.clear();
            self.thick = None;
        }
    }

    /// Measure's mode; switching clears the current reading.
    pub fn set_measure_mode(&mut self, mode: MeasureMode) {
        if mode != self.measure_mode {
            self.measure_mode = mode;
            self.measure.clear();
            self.thick = None;
        }
    }

    /// Measure's mode.
    pub fn measure_mode(&self) -> MeasureMode {
        self.measure_mode
    }

    /// The points picked for Measure, mm (0, 1 or 2).
    pub fn measure_points(&self) -> &[DVec3] {
        &self.measure
    }

    /// Measure's thickness reading: the clicked point, and the far wall point
    /// with the thickness mm when the inward ray met it.
    pub fn measure_thick_result(&self) -> Option<(DVec3, Option<(DVec3, f64)>)> {
        self.thick
    }

    /// Clears Measure's picked points and any thickness reading.
    pub fn clear_measure(&mut self) {
        self.measure.clear();
        self.thick = None;
    }

    /// Draw Quads' clicks (M16): a left click on the surface places a corner,
    /// every fourth completing a quad; a right-click steps back one corner,
    /// or one finished quad.
    fn draw_quads_input(&mut self, response: &egui::Response) {
        let Some(pos) = response.interact_pointer_pos() else {
            return;
        };
        if response.clicked_by(egui::PointerButton::Primary) {
            let (ndc, aspect) = (self.ndc(pos), self.aspect());
            if let Some(hit) = self.surface_hit(ndc, aspect)
                && let (Some(mesh), Some(pick)) = (&self.mesh, &self.pick)
                && !mesh.object_locked(mesh.active_object())
                && mesh.object_of(pick.faces[hit.triangle as usize] as usize)
                    == mesh.active_object()
            {
                self.draw.place(hit.point);
            }
        } else if response.clicked_by(egui::PointerButton::Secondary) {
            self.draw.undo();
        }
    }

    /// Whether clicks draw quads (M16). Turning it off keeps the quads drawn.
    pub fn set_drawing_quads(&mut self, on: bool) {
        if on {
            self.set_select(None);
            self.nav = NavTool::None;
        }
        self.drawing_quads = on;
    }

    /// Steps the quad drawing back one corner, or one finished quad.
    pub fn draw_quads_undo(&mut self) -> bool {
        self.draw.undo()
    }

    /// How many quads are drawn, and how many corners are pending.
    pub fn draw_quads_tally(&self) -> (usize, usize) {
        (self.draw.quad_count(), self.draw.pending().len())
    }

    /// Use only the active reference for winding, even when another
    /// object's faces coincide with the drawn patch.
    pub fn draw_quads_edit(&self) -> Result<forge_mesh::history::Edit, &'static str> {
        let mesh = self.mesh.as_ref().ok_or("Open a reference first")?;
        let pick = self.pick.as_ref().ok_or("Reference is still loading")?;
        if !self.draw.pending().is_empty() {
            return Err("Finish or undo the pending corners first");
        }
        let triangles;
        let bvh;
        let reference = if mesh.object_count() == 1 {
            forge_retopo::draw::Reference::new(&pick.bvh, mesh.positions(), &pick.triangles)
        } else {
            triangles = mesh
                .display_triangles()
                .filter(|(f, _)| {
                    mesh.face_visible(*f) && mesh.object_of(*f) == mesh.active_object()
                })
                .flat_map(|(_, t)| t)
                .collect::<Vec<_>>();
            if triangles.is_empty() {
                return Err("No visible reference faces");
            }
            bvh = TriangleBvh::build(mesh.positions(), &triangles);
            forge_retopo::draw::Reference::new(&bvh, mesh.positions(), &triangles)
        };
        forge_mesh::objects::append_retopo(mesh, &self.draw.build(&reference))
    }

    #[cfg(test)]
    pub(crate) fn stage_test_quad(&mut self, corners: [DVec3; 4]) {
        self.pick = Some(self.building.take().unwrap().recv().unwrap());
        for p in corners {
            self.draw.place(p);
        }
    }

    /// Clears every drawn quad.
    pub fn clear_draw_quads(&mut self) {
        self.draw = forge_retopo::draw::Draw::default();
    }

    /// Draws the quads in progress: each finished quad's four edges, and the
    /// corners of the one being drawn with the open line between them.
    fn draw_draw_quads(&self, ui: &Ui) {
        if !self.drawing_quads && self.draw.is_empty() {
            return;
        }
        let painter = ui.painter_at(self.rect);
        let stroke = Stroke::new(1.5, MEASURE_DOT);
        let dot = |p: Pos2| {
            painter.circle_filled(p, 4.0, MEASURE_DOT);
            painter.circle_stroke(p, 4.0, Stroke::new(1.0, Color32::BLACK));
        };
        for q in self.draw.quads() {
            let on: Vec<Option<Pos2>> = q.iter().map(|&p| self.project(p)).collect();
            for i in 0..4 {
                if let (Some(a), Some(b)) = (on[i], on[(i + 1) % 4]) {
                    painter.line_segment([a, b], stroke);
                }
            }
        }
        let pend: Vec<Pos2> = self
            .draw
            .pending()
            .iter()
            .filter_map(|&p| self.project(p))
            .collect();
        for w in pend.windows(2) {
            painter.line_segment([w[0], w[1]], stroke);
        }
        for &p in &pend {
            dot(p);
        }
    }

    /// The cross-section outline to draw (M08); an empty list clears it.
    pub fn set_section(&mut self, segments: Vec<[DVec3; 2]>) {
        self.section = segments;
    }

    /// Draws Measure: in distance mode the picked points and the line between
    /// two; in thickness mode the clicked point and the segment through the
    /// wall.
    fn draw_measure(&self, ui: &Ui) {
        let painter = ui.painter_at(self.rect);
        let stroke = Stroke::new(1.5, MEASURE_DOT);
        let dot = |p: Pos2| {
            painter.circle_filled(p, 4.0, MEASURE_DOT);
            painter.circle_stroke(p, 4.0, Stroke::new(1.0, Color32::BLACK));
        };
        match self.measure_mode {
            MeasureMode::Thickness => {
                let Some((near, far)) = self.thick else {
                    return;
                };
                if let Some(a) = self.project(near) {
                    if let Some((q, _)) = far
                        && let Some(b) = self.project(q)
                    {
                        painter.line_segment([a, b], stroke);
                        dot(b);
                    }
                    dot(a);
                }
            }
            MeasureMode::Distance => {
                let on: Vec<Pos2> = self
                    .measure
                    .iter()
                    .filter_map(|&p| self.project(p))
                    .collect();
                if on.len() == 2 {
                    painter.line_segment([on[0], on[1]], stroke);
                }
                for &p in &on {
                    dot(p);
                }
            }
            // Selection: the selected faces are drawn by the normal overlay.
            MeasureMode::Selection => {}
        }
    }

    /// Draws the cross-section outline (M08) as 2D line segments.
    fn draw_section(&self, ui: &Ui) {
        if self.section.is_empty() {
            return;
        }
        let painter = ui.painter_at(self.rect);
        let stroke = Stroke::new(1.5, SECTION_LINE);
        for seg in &self.section {
            if let (Some(a), Some(b)) = (self.project(seg[0]), self.project(seg[1])) {
                painter.line_segment([a, b], stroke);
            }
        }
    }

    /// Draws the drain holes as rings on the surface: placed solid,
    /// proposed dashed.
    fn draw_holes(&self, ui: &Ui) {
        let painter = ui.painter_at(self.rect);
        let (sets, r) = &self.holes;
        for (k, set) in sets.iter().enumerate() {
            for h in set {
                let (at, axis) = (DVec3::from(h.at), DVec3::from(h.inward));
                let Some(axis) = axis.try_normalize() else {
                    continue;
                };
                let u = axis.any_orthonormal_vector();
                let v = axis.cross(u);
                let ring: Vec<Pos2> = (0..=32)
                    .filter_map(|i| {
                        let a = f64::from(i) / 32.0 * std::f64::consts::TAU;
                        self.project(at + (u * a.cos() + v * a.sin()) * *r)
                    })
                    .collect();
                if ring.len() < 33 {
                    continue;
                }
                let stroke = Stroke::new(2.0, ORIGIN_DOT);
                if k == 0 {
                    painter.add(egui::Shape::line(ring, stroke));
                } else {
                    painter.add(egui::Shape::dashed_line(&ring, stroke, 4.0, 3.0));
                }
            }
        }
    }

    /// Export Canvas Image (SD-MF-007): the scene rendered afresh at
    /// `size` through the camera as it is, with `background` and, if
    /// `overlays`, the selection, hover and fault lines; sRGB RGBA rows and
    /// the size in pixels, or why not.
    pub fn export_image(
        &mut self,
        size: forge_render::export::Size,
        background: forge_render::export::Background,
        overlays: bool,
    ) -> Result<(Vec<u8>, u32, u32), String> {
        let (Some(rs), Some(renderer)) = (self.render_state.as_ref(), self.renderer.as_mut())
        else {
            return Err("No GPU Renderer".into());
        };
        let canvas = (
            (self.rect.width() * self.ppp).round().max(1.0) as u32,
            (self.rect.height() * self.ppp).round().max(1.0) as u32,
        );
        let max = rs.device.limits().max_texture_dimension_2d;
        let (w, h) = size.pixels(canvas, max)?;
        let mut style = self.style;
        style.background = background.clear(style.background);
        style.overlays = overlays;
        // Points and wire keep their look at the larger size.
        style.point_size *= w as f32 / canvas.0 as f32;
        let rgba = renderer
            .read_image(&rs.device, &rs.queue, &self.camera, &style, w, h)
            .ok_or_else(|| "The Image Could Not Be Read From The GPU".to_owned())?;
        Ok((rgba, w, h))
    }

    /// Asks for the view pie, at the canvas centre.
    pub fn open_pie(&mut self) {
        self.pie_requested = Some(false);
    }

    /// Opens the view pie at the cursor (the canvas centre if the cursor is
    /// off the canvas), or closes it if open.
    pub fn toggle_pie_at_cursor(&mut self) {
        if self.pie.is_some() {
            self.pie = None;
        } else {
            self.pie_requested = Some(true);
        }
    }

    /// The camera's projection.
    pub fn projection(&self) -> Projection {
        self.camera.projection
    }

    /// Switches between perspective and parallel projection.
    pub fn toggle_projection(&mut self) {
        self.camera.toggle_projection();
    }

    /// The hint for the status line: how to use what is active, without
    /// naming it.
    pub fn hint(&self) -> &'static str {
        if self.pie.is_some() || self.pie_requested.is_some() {
            return "Move Toward A View And Click · Esc Closes";
        }
        if self.pivot_pie.is_some() {
            return "Pivot Point: Release . Over A Choice, Or Click One · Esc Closes";
        }
        if self.snap_pie.is_some() {
            return "3D Cursor: Release S Over A Choice, Or Click One · Esc Closes";
        }
        if self.placing_holes {
            return "Click On The Surface To Place A Drain Hole · Right-Click One To Take It Away";
        }
        if let Some(tool) = self.select {
            return tool.hint();
        }
        match self.nav {
            NavTool::Orbit | NavTool::Pan => "Drag With The Left Button · Esc Stops",
            NavTool::Zoom => "Drag Up Or Down With The Left Button · Esc Stops",
            NavTool::None => {
                "Middle Drag Orbits · Middle + Right Or Shift + Middle Drag Pans · Wheel Zooms · Shift + Wheel Orbits · Ctrl + Wheel Pans · Shift + Right-Click Places The 3D Cursor"
            }
        }
    }

    /// Lays out the canvas over the whole of `ui` and handles its input.
    pub fn ui(&mut self, ui: &mut Ui) {
        let rect = ui.max_rect();
        self.rect = rect;
        self.ppp = ui.ctx().pixels_per_point();
        let response = ui.allocate_rect(rect, Sense::click_and_drag());
        if let Some(built) = self.building.as_ref().and_then(|r| r.try_recv().ok()) {
            self.pick = Some(built);
            self.building = None;
        }
        let started = std::time::Instant::now();
        // Keys for the pies, never while a value is being typed: `` ` ``
        // opens the view pie as a Right Alt tap does; `.` the Pivot Point
        // pie (SD-MF-012).
        if !ui.ctx().egui_wants_keyboard_input()
            && self.pivot_pie.is_none()
            && self.snap_pie.is_none()
        {
            if ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Backtick)) {
                self.toggle_pie_at_cursor();
            }
            if self.pie.is_none()
                && self.mesh.is_some()
                && ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Period))
            {
                let at = ui
                    .input(|i| i.pointer.hover_pos())
                    .filter(|p| rect.contains(*p));
                self.pivot_pie = Some(at.unwrap_or_else(|| rect.center()));
            }
            // Shift+S: the 3D cursor's snap pie (SD-MF-012 part two).
            if self.pie.is_none()
                && self.pivot_pie.is_none()
                && ui.input_mut(|i| i.consume_key(Modifiers::SHIFT, Key::S))
            {
                let at = ui
                    .input(|i| i.pointer.hover_pos())
                    .filter(|p| rect.contains(*p));
                self.snap_pie = Some(at.unwrap_or_else(|| rect.center()));
            }
        }
        if !self.snap_pie_input(ui) && !self.pivot_pie_input(ui) && !self.pie_input(ui) {
            self.handle_input(ui, &response);
            if self.voxel_preview.is_some() || self.patch.is_some() {
                // Navigation remains available. Source picking is suspended.
            } else if self.strip.is_some() {
                self.strip_input(ui, &response);
            } else if self.guides.open && self.nav == NavTool::None {
                let mut guides = std::mem::take(&mut self.guides);
                guides.input(self, ui, &response);
                self.guides = guides;
            } else if self.brush.open && self.nav == NavTool::None {
                self.brush_input(ui, &response);
            } else if self.placing_holes && !ui.input(|i| i.modifiers.shift) {
                self.hole_input(&response);
            } else if self.measuring {
                self.measure_input(&response);
            } else if self.drawing_quads {
                self.draw_quads_input(&response);
            } else {
                self.select_input(ui, &response);
            }
        }
        let input = started.elapsed().as_secs_f64() * 1e3;
        self.draw(ui, rect);
        if self.guides.open {
            self.guides.draw(self, ui);
        } else if self.brush.open {
            if self.nav == NavTool::None
                && response.hovered()
                && let Some(p) = ui.input(|i| i.pointer.hover_pos())
                && let Some(r) = self.brush_radius(p)
            {
                let painter = ui.painter().with_clip_rect(rect);
                painter.circle_stroke(p, r, Stroke::new(3., Color32::BLACK));
                painter.circle_stroke(p, r, Stroke::new(1., Color32::WHITE));
            }
        } else {
            self.draw_select(ui, &response);
        }
        self.draw_active(ui);
        self.draw_holes(ui);
        self.draw_origin_and_cursor(ui);
        self.draw_measure(ui);
        if self.patch.is_some() {
            self.draw_patch(ui);
        } else if self.strip.is_some() {
            self.draw_strip(ui);
        } else {
            self.draw_draw_quads(ui);
        }
        self.draw_section(ui);
        self.draw_pie(ui);
        self.draw_pivot_pie(ui);
        self.draw_snap_pie(ui);
        self.times = (input, started.elapsed().as_secs_f64() * 1e3 - input);
    }

    /// Opens, drives and closes the view pie. Returns `true` while it is
    /// open, so the canvas ignores other input.
    fn pie_input(&mut self, ui: &Ui) -> bool {
        if let Some(at_cursor) = self.pie_requested.take() {
            // The click that asked for it is not a choice.
            let cursor = ui
                .input(|i| i.pointer.hover_pos())
                .filter(|p| at_cursor && self.rect.contains(*p));
            self.pie = Some(cursor.unwrap_or_else(|| self.rect.center()));
            return true;
        }
        let Some(centre) = self.pie else { return false };
        let cursor = ui.input(|i| i.pointer.hover_pos()).unwrap_or(centre);
        let choice = pie_choice(centre, cursor);
        if ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
            self.pie = None;
        } else if ui.input(|i| i.pointer.primary_clicked()) {
            self.pie = None;
            match choice.map(|c| PIE[c].2) {
                Some(PieChoice::View(view)) => self.camera.set_view(view),
                Some(PieChoice::ZoomExtents) => self.zoom_extents(),
                None => {}
            }
        }
        true
    }

    /// Drives the Pivot Point pie: release `.` over a choice, or click one;
    /// Esc closes. Returns `true` while it is open.
    fn pivot_pie_input(&mut self, ui: &Ui) -> bool {
        let Some(centre) = self.pivot_pie else {
            return false;
        };
        let cursor = ui.input(|i| i.pointer.hover_pos()).unwrap_or(centre);
        let choice = pie_choice(centre, cursor).and_then(crate::pivot::PivotPoint::at_sector);
        let released = ui.input(|i| {
            i.events.iter().any(|e| {
                matches!(
                    e,
                    egui::Event::Key {
                        key: Key::Period,
                        pressed: false,
                        ..
                    }
                )
            })
        });
        if ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
            self.pivot_pie = None;
        } else if ui.input(|i| i.pointer.primary_clicked()) || (released && choice.is_some()) {
            self.pivot_pie = None;
            self.pivot_chosen = choice;
        }
        true
    }

    /// Drives the snap pie: release S over a choice, or click one; Esc
    /// closes. Returns `true` while it is open.
    fn snap_pie_input(&mut self, ui: &Ui) -> bool {
        let Some(centre) = self.snap_pie else {
            return false;
        };
        let cursor = ui.input(|i| i.pointer.hover_pos()).unwrap_or(centre);
        let choice = pie_choice(centre, cursor).and_then(crate::pivot::Snap::at_sector);
        let released = ui.input(|i| {
            i.events.iter().any(|e| {
                matches!(
                    e,
                    egui::Event::Key {
                        key: Key::S,
                        pressed: false,
                        ..
                    }
                )
            })
        });
        if ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
            self.snap_pie = None;
        } else if ui.input(|i| i.pointer.primary_clicked()) || (released && choice.is_some()) {
            self.snap_pie = None;
            if let Some(s) = choice {
                self.snap(s);
            }
        }
        true
    }

    /// Draws the snap pie; what cannot run now is faded.
    fn draw_snap_pie(&self, ui: &Ui) {
        let Some(centre) = self.snap_pie else { return };
        let painter = ui.painter();
        let cursor = ui.input(|i| i.pointer.hover_pos()).unwrap_or(centre);
        let choice = pie_choice(centre, cursor).and_then(crate::pivot::Snap::at_sector);
        painter.circle_stroke(centre, PIE_DEAD, Stroke::new(1.0, Color32::from_gray(120)));
        let font = egui::FontId::proportional(14.0);
        for s in crate::pivot::Snap::ALL {
            let a = (s.sector() as f32 * 45.0).to_radians();
            let at = centre + egui::vec2(a.cos(), -a.sin()) * PIE_RADIUS;
            let galley = painter.layout_no_wrap(s.label().to_owned(), font.clone(), Color32::BLACK);
            let box_rect = Rect::from_center_size(at, galley.size() + egui::vec2(18.0, 10.0));
            let live = self.can_snap(s);
            let selected = live && choice == Some(s);
            let fill = if selected {
                PIE_HIGHLIGHT
            } else {
                Color32::from_gray(248)
            };
            let text = match (selected, live) {
                (true, _) => Color32::WHITE,
                (false, true) => Color32::BLACK,
                (false, false) => Color32::from_gray(150),
            };
            painter.rect_filled(box_rect, 6.0, fill);
            painter.rect_stroke(
                box_rect,
                6.0,
                Stroke::new(1.0, Color32::from_gray(110)),
                egui::StrokeKind::Inside,
            );
            painter.text(
                at,
                egui::Align2::CENTER_CENTER,
                s.label(),
                font.clone(),
                text,
            );
        }
        if let Some(s) = choice.filter(|s| self.can_snap(*s)) {
            let a = (s.sector() as f32 * 45.0).to_radians();
            painter.line_segment(
                [
                    centre,
                    centre + egui::vec2(a.cos(), -a.sin()) * (PIE_RADIUS - 30.0),
                ],
                Stroke::new(2.0, PIE_HIGHLIGHT),
            );
        }
    }

    /// Draws the object origin (a small orange dot, with a mesh shown) and
    /// the 3D cursor: Blender's ring of red and white with cross hairs.
    fn draw_origin_and_cursor(&self, ui: &Ui) {
        let painter = ui.painter_at(self.rect);
        if self.mesh.is_some()
            && let Some(p) = self.project(self.origin)
        {
            painter.circle_filled(p, 3.5, ORIGIN_DOT);
            painter.circle_stroke(p, 3.5, Stroke::new(1.0, Color32::BLACK));
        }
        let Some(c) = self.project(self.cursor) else {
            return;
        };
        let r = 9.0;
        for k in 0..8 {
            let colour = if k % 2 == 0 {
                CURSOR_RED
            } else {
                Color32::WHITE
            };
            let points: Vec<Pos2> = (0..=6)
                .map(|i| {
                    let a = (k as f32 + i as f32 / 6.0) * std::f32::consts::FRAC_PI_4;
                    c + egui::vec2(a.cos(), a.sin()) * r
                })
                .collect();
            painter.add(egui::Shape::line(points, Stroke::new(2.0, colour)));
        }
        let hair = Stroke::new(1.5, Color32::from_gray(25));
        for d in [
            egui::vec2(1.0, 0.0),
            egui::vec2(-1.0, 0.0),
            egui::vec2(0.0, 1.0),
            egui::vec2(0.0, -1.0),
        ] {
            painter.line_segment([c + d * (r + 3.0), c + d * (r + 10.0)], hair);
        }
    }

    /// Draws the Pivot Point pie, the current choice ringed.
    fn draw_pivot_pie(&self, ui: &Ui) {
        let Some(centre) = self.pivot_pie else { return };
        let painter = ui.painter();
        let cursor = ui.input(|i| i.pointer.hover_pos()).unwrap_or(centre);
        let choice = pie_choice(centre, cursor).and_then(crate::pivot::PivotPoint::at_sector);
        painter.circle_stroke(centre, PIE_DEAD, Stroke::new(1.0, Color32::from_gray(120)));
        let font = egui::FontId::proportional(14.0);
        for p in crate::pivot::PivotPoint::ALL {
            let a = (p.sector() as f32 * 45.0).to_radians();
            let at = centre + egui::vec2(a.cos(), -a.sin()) * PIE_RADIUS;
            let galley = painter.layout_no_wrap(p.label().to_owned(), font.clone(), Color32::BLACK);
            let box_rect =
                Rect::from_center_size(at, galley.size() + egui::vec2(18.0 + 22.0, 10.0));
            let selected = choice == Some(p);
            let fill = if selected {
                PIE_HIGHLIGHT
            } else {
                Color32::from_gray(248)
            };
            let text = if selected {
                Color32::WHITE
            } else {
                Color32::BLACK
            };
            painter.rect_filled(box_rect, 6.0, fill);
            let ring = if p == self.pivot {
                Stroke::new(2.0, PIE_HIGHLIGHT)
            } else {
                Stroke::new(1.0, Color32::from_gray(110))
            };
            painter.rect_stroke(box_rect, 6.0, ring, egui::StrokeKind::Inside);
            let icon =
                Rect::from_center_size(pos2(box_rect.left() + 14.0, at.y), egui::vec2(16.0, 16.0));
            crate::icons::paint(painter, icon, p.label(), text);
            painter.text(
                pos2(at.x + 11.0, at.y),
                egui::Align2::CENTER_CENTER,
                p.label(),
                font.clone(),
                text,
            );
        }
        if let Some(p) = choice {
            let a = (p.sector() as f32 * 45.0).to_radians();
            painter.line_segment(
                [
                    centre,
                    centre + egui::vec2(a.cos(), -a.sin()) * (PIE_RADIUS - 30.0),
                ],
                Stroke::new(2.0, PIE_HIGHLIGHT),
            );
        }
    }

    /// Draws the active element over the canvas, faint yellow at the
    /// selection's weight (SD-MF-012; SketchSmith 1.8.0's values): a point
    /// a 7 px square, an edge a 1.5 px line, a face a 1.5 px outline.
    fn draw_active(&self, ui: &Ui) {
        let (Some(mesh), Some(e)) = (&self.mesh, self.active_element()) else {
            return;
        };
        let painter = ui.painter_at(self.rect);
        let line = Stroke::new(1.5, ACTIVE);
        let at = |v: u32| self.project(point_of(mesh, v));
        match e {
            Element::Point(v) => {
                if let Some(p) = at(v) {
                    painter.rect_filled(
                        Rect::from_center_size(p, egui::vec2(7.0, 7.0)),
                        0.0,
                        ACTIVE,
                    );
                }
            }
            Element::Edge([a, b]) => {
                if let (Some(p), Some(q)) = (at(a), at(b)) {
                    painter.line_segment([p, q], line);
                }
            }
            Element::Face(f) => {
                let mut ring: Vec<Pos2> = mesh
                    .face(f as usize)
                    .iter()
                    .filter_map(|&v| at(v))
                    .collect();
                if ring.len() == mesh.face(f as usize).len()
                    && let Some(&first) = ring.first()
                {
                    ring.push(first);
                    painter.add(egui::Shape::line(ring, line));
                }
            }
        }
    }

    fn draw_pie(&self, ui: &Ui) {
        let Some(centre) = self.pie else { return };
        let painter = ui.painter();
        let cursor = ui.input(|i| i.pointer.hover_pos()).unwrap_or(centre);
        let choice = pie_choice(centre, cursor);
        painter.circle_stroke(centre, PIE_DEAD, Stroke::new(1.0, Color32::from_gray(120)));
        let font = egui::FontId::proportional(14.0);
        for (i, (label, deg, what)) in PIE.iter().enumerate() {
            let a = deg.to_radians();
            let at = centre + egui::vec2(a.cos(), -a.sin()) * PIE_RADIUS;
            let galley = painter.layout_no_wrap((*label).to_owned(), font.clone(), Color32::BLACK);
            let box_rect = Rect::from_center_size(at, galley.size() + egui::vec2(18.0, 10.0));
            let live = *what != PieChoice::ZoomExtents || self.mesh.is_some();
            let selected = live && choice == Some(i);
            let fill = if selected {
                PIE_HIGHLIGHT
            } else {
                Color32::from_gray(248)
            };
            let text = match (selected, live) {
                (true, _) => Color32::WHITE,
                (false, true) => Color32::BLACK,
                (false, false) => Color32::from_gray(150),
            };
            painter.rect_filled(box_rect, 6.0, fill);
            painter.rect_stroke(
                box_rect,
                6.0,
                Stroke::new(1.0, Color32::from_gray(110)),
                egui::StrokeKind::Inside,
            );
            painter.text(at, egui::Align2::CENTER_CENTER, *label, font.clone(), text);
        }
        if let Some(i) =
            choice.filter(|i| PIE[*i].2 != PieChoice::ZoomExtents || self.mesh.is_some())
        {
            let a = PIE[i].1.to_radians();
            painter.line_segment(
                [
                    centre,
                    centre + egui::vec2(a.cos(), -a.sin()) * (PIE_RADIUS - 30.0),
                ],
                Stroke::new(2.0, PIE_HIGHLIGHT),
            );
        }
    }

    fn handle_input(&mut self, ui: &Ui, response: &egui::Response) {
        let shift = ui.input(|i| i.modifiers.shift);
        let delta = response.drag_delta();
        let (dx, dy) = (f64::from(delta.x), f64::from(delta.y));
        let height = f64::from(self.rect.height());

        if response.dragged_by(egui::PointerButton::Middle) {
            // Middle + right pans, as Shift + middle (Overwatch, Tuesday 17
            // November 2026: "middle+right will work for pan").
            let right = ui.input(|i| i.pointer.button_down(egui::PointerButton::Secondary));
            if shift || right {
                self.camera.pan(dx, dy, height);
            } else {
                self.camera.orbit(dx, dy);
            }
        } else if response.dragged_by(egui::PointerButton::Primary) {
            match self.nav {
                NavTool::Orbit => self.camera.orbit(dx, dy),
                NavTool::Pan => self.camera.pan(dx, dy, height),
                NavTool::Zoom => {
                    let target = self.camera.target;
                    self.camera.zoom_toward(target, (dy * DRAG_ZOOM).exp());
                }
                NavTool::None => {}
            }
        }
        // Shift + right-click places the 3D cursor (SD-MF-012 part two).
        if shift
            && response.clicked_by(egui::PointerButton::Secondary)
            && let Some(pos) = response.interact_pointer_pos()
        {
            self.place_cursor(pos);
        }
        if self.nav != NavTool::None
            && ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape))
        {
            self.nav = NavTool::None;
        }

        // The wheel and the touchpad (SD-MF-020, as SketchSmith 1.8.0's,
        // 9561ce9): Shift orbits, Ctrl pans, a pinch zooms; otherwise the
        // wheel (or a two-finger drag) zooms toward the cursor.
        if response.hovered() {
            let w = wheel_input(ui, self.rect.height());
            if w.shift != egui::Vec2::ZERO {
                self.camera
                    .orbit(f64::from(w.shift.x), f64::from(w.shift.y));
            }
            if w.ctrl != egui::Vec2::ZERO {
                self.camera
                    .pan(f64::from(w.ctrl.x), f64::from(w.ctrl.y), height);
            }
            if w.pinch != 1.0
                && let Some(pos) = ui.input(|i| i.pointer.hover_pos())
            {
                self.zoom_at(pos, 1.0 / f64::from(w.pinch));
            }
            // egui turns Shift and Ctrl scrolling into its own sideways
            // scroll and zoom; with either held the plain zoom stands aside.
            let held = ui.input(|i| i.modifiers.shift || i.modifiers.command || i.modifiers.ctrl);
            let scroll = if held {
                0.0
            } else {
                f64::from(ui.input(|i| i.smooth_scroll_delta.y))
            };
            if scroll != 0.0
                && let Some(pos) = ui.input(|i| i.pointer.hover_pos())
            {
                self.zoom_at(pos, (-scroll * WHEEL_ZOOM).exp());
            }
        }
    }

    /// Zooms by `factor` toward whatever is under screen position `pos`.
    fn zoom_at(&mut self, pos: Pos2, factor: f64) {
        let point = self.surface_point(pos);
        self.camera.zoom_toward(point, factor);
    }

    /// The point under `pos`: the mesh's surface there, else the camera's
    /// target plane.
    fn surface_point(&self, pos: Pos2) -> DVec3 {
        let (ndc, aspect) = (self.ndc(pos), self.aspect());
        self.surface_hit(ndc, aspect)
            .map(|h| h.point)
            .unwrap_or_else(|| self.camera.point_on_target_plane(ndc, aspect))
    }

    /// The nearest point of the shown mesh along the cursor ray through
    /// `ndc`, once its BVH is built.
    fn surface_hit(&self, ndc: DVec2, aspect: f64) -> Option<RayHit> {
        let (mesh, pick) = (self.mesh.as_ref()?, self.pick.as_ref()?);
        let (mut origin, dir) = self.camera.ray(ndc, aspect);
        if self.camera.projection == Projection::Parallel {
            // A parallel view shows what lies behind the eye as well: start
            // the ray behind everything.
            origin -= dir * pick.reach;
        }
        let started = std::time::Instant::now();
        let hit = pick
            .bvh
            .ray_cast(mesh.positions(), &pick.triangles, origin, dir);
        let visible = |t: u32| mesh.face_visible(pick.faces[t as usize] as usize);
        let hit = if hit.is_some_and(|h| !visible(h.triangle)) {
            pick.bvh
                .ray_hits(mesh.positions(), &pick.triangles, origin, dir)
                .into_iter()
                .filter(|&(_, t)| visible(t))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(t, triangle)| RayHit {
                    t,
                    triangle,
                    point: origin + dir * t,
                })
        } else {
            hit
        };
        log::debug!(
            "pick: {} in {} µs",
            if hit.is_some() { "hit" } else { "miss" },
            started.elapsed().as_micros()
        );
        hit
    }

    /// Screen position (points) → normalised device coordinates, y up.
    fn ndc(&self, pos: Pos2) -> DVec2 {
        let r = self.rect;
        DVec2::new(
            f64::from((pos.x - r.min.x) / r.width()) * 2.0 - 1.0,
            1.0 - f64::from((pos.y - r.min.y) / r.height()) * 2.0,
        )
    }

    fn aspect(&self) -> f64 {
        f64::from(self.rect.width()) / f64::from(self.rect.height().max(1.0))
    }

    /// Makes the renderer if there is none yet, and sends it the mesh, the
    /// selection and the hover where they have changed.
    fn sync(&mut self) {
        let Some(rs) = self.render_state.as_ref() else {
            return;
        };
        let renderer = self
            .renderer
            .get_or_insert_with(|| CanvasRenderer::new(&rs.device, self.full));
        if std::mem::take(&mut self.mesh_changed) {
            renderer.set_mesh(
                &rs.device,
                self.voxel_preview.as_ref().or(self.mesh.as_ref()),
            );
            self.uploads += 1;
            self.ids = None;
            self.triangle_face = None;
            self.triangle_corners = None;
            self.hover = None;
            // The weights go up apart from the mesh.
            self.selection_changed = true;
        }
        if self.voxel_preview.is_some() {
            renderer.set_hover(0, 0);
            renderer.set_hover_points(None, None);
            return;
        }
        if std::mem::take(&mut self.selection_changed)
            && let Some(mesh) = &self.mesh
        {
            renderer.set_marks(
                &rs.queue,
                mesh,
                self.weight_group,
                self.zero_weights,
                self.brush.map().or(self.point_map.as_deref()),
            );
        }
        let (first, end) = match self.hover {
            Some(Picked::Face(_)) => self.hover_triangles,
            _ => (0, 0),
        };
        renderer.set_hover(first, end);
        let (a, b) = match self.hover {
            Some(Picked::Point(p)) => (Some(p), None),
            Some(Picked::Edge([a, b])) => (Some(a), Some(b)),
            _ => (None, None),
        };
        renderer.set_hover_points(a, b);
    }

    fn draw(&mut self, ui: &mut Ui, rect: Rect) {
        self.sync();
        let Some(rs) = self.render_state.as_ref() else {
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "No GPU renderer available",
                egui::FontId::proportional(14.0),
                Color32::DARK_RED,
            );
            return;
        };
        let Some(renderer) = self.renderer.as_mut() else {
            return;
        };
        if let Some(preview) = self.voxel_preview.as_ref()
            && std::mem::take(&mut self.overlay_dirty)
        {
            renderer.set_hatches(&rs.device, &[]);
            let mut lines = Vec::new();
            if let Some(original) = self.mesh.as_ref() {
                let mut line = |a, b| {
                    for v in [a, b] {
                        lines.push(LineVertex {
                            position: rel(point_of(preview, v), renderer.origin()),
                            color: [0.02, 0.82, 0.94, 1.],
                            along: 0.,
                            dashed: 0.,
                        });
                    }
                };
                if self.relax_wire {
                    // Planar relaxation is invisible in shaded view without these edges.
                    let moved = |v: u32| {
                        preview.positions()[v as usize] != original.positions()[v as usize]
                    };
                    for f in 0..preview.face_count() {
                        if preview.face_visible(f) {
                            for [a, b] in selection::face_edges(preview.face(f)) {
                                if moved(a) || moved(b) {
                                    line(a, b);
                                }
                            }
                        }
                    }
                } else {
                    // Insert Loop selects edges between newly added vertices.
                    for &[a, b] in preview.selected_edges() {
                        if (a as usize) >= original.vertex_count()
                            && (b as usize) >= original.vertex_count()
                        {
                            line(a, b);
                        }
                    }
                }
            }
            if !preview.point_normals().is_empty()
                && let Some((lo, hi)) = preview.bounds()
            {
                let length = DVec3::from_array(lo.map(f64::from))
                    .distance(DVec3::from_array(hi.map(f64::from)))
                    * 0.015;
                let origin = renderer.origin();
                let step = preview.vertex_count().div_ceil(2048);
                for i in (0..preview.vertex_count()).step_by(step) {
                    let p = point_of(preview, i as u32);
                    let n = DVec3::from_array(preview.point_normals()[i].map(f64::from));
                    for q in [p, p + n * length] {
                        lines.push(LineVertex {
                            position: rel(q, origin),
                            color: [0.02, 0.82, 0.94, 1.],
                            along: 0.,
                            dashed: 0.,
                        });
                    }
                }
            }
            renderer.set_overlay(&rs.device, &lines);
        } else if std::mem::take(&mut self.overlay_dirty) {
            use forge_field::features::Source;
            let origin = renderer.origin();
            let features = self.feature_edges.iter().filter_map(|&(edge, source)| {
                let mesh = self.mesh.as_ref()?;
                let color = match source {
                    Source::Fold => [0., 0.42, 1., 1.],
                    Source::Tag => [0.93, 0.025, 0.45, 1.],
                    Source::Group => [0., 0.66, 0.23, 1.],
                };
                Some((edge.map(|v| point_of(mesh, v)), color))
            });
            let vertices = |(s, color): ([DVec3; 2], [f32; 4])| {
                s.map(|p| LineVertex {
                    position: rel(p, origin),
                    color,
                    along: 0.,
                    dashed: 0.,
                })
            };
            // The draft replaces hatches while visible. Reuse the same
            // depth-tested surface buffer, separate from Inspector lines.
            let hatches: Vec<_> = if let Some(lines) = self.draft.lines() {
                lines
                    .iter()
                    .flat_map(|&line| {
                        let mut pair = vertices((line, [0.02, 0.82, 0.94, 1.]));
                        // A chord on a convex patch sits just below the surface.
                        for v in &mut pair {
                            v.along = (0.035 * line[0].distance(line[1])) as f32;
                        }
                        pair
                    })
                    .collect()
            } else {
                self.guides
                    .preview
                    .lines
                    .iter()
                    .flat_map(|&line| vertices((line, [0.03, 0.76, 0.53, 1.])))
                    .collect()
            };
            renderer.set_hatches(&rs.device, &hatches);
            let vertices: Vec<_> = features
                .chain(self.overlay.iter().copied())
                .flat_map(vertices)
                .collect();
            renderer.set_overlay(&rs.device, &vertices);
        }
        let ppp = ui.ctx().pixels_per_point();
        self.style.elements = self.kind;
        self.style.point_size = 3.0 * ppp;
        self.style.wire = self.select.is_some() && self.kind != Kind::Vertices;
        let width = (rect.width() * ppp).round().max(1.0) as u32;
        let height = (rect.height() * ppp).round().max(1.0) as u32;
        let out = renderer.render(
            &rs.device,
            &rs.queue,
            &self.camera,
            &self.style,
            width,
            height,
        );

        let mut egui_renderer = rs.renderer.write();
        let id = match self.texture {
            None => egui_renderer.register_native_texture(
                &rs.device,
                out.view,
                wgpu::FilterMode::Linear,
            ),
            Some(id) => {
                if out.recreated {
                    egui_renderer.update_egui_texture_from_wgpu_texture(
                        &rs.device,
                        out.view,
                        wgpu::FilterMode::Linear,
                        id,
                    );
                }
                id
            }
        };
        drop(egui_renderer);
        self.texture = Some(id);
        ui.painter().image(
            id,
            rect,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    }
}

impl Canvas {
    /// Drives the select tool in use from the left button.
    fn select_input(&mut self, ui: &Ui, response: &egui::Response) {
        let Some(tool) = self.select else {
            self.hover = None;
            return;
        };
        if self.mesh.is_none() {
            return;
        }
        if ui.input_mut(|i| i.consume_key(Modifiers::NONE, Key::Escape)) {
            self.cancel_drag();
            self.drop_outline();
            return;
        }
        let (shift, ctrl) = ui.input(|i| (i.modifiers.shift, i.modifiers.ctrl));
        let mode = tool.mode_with(self.select_mode, shift, ctrl);
        let pointer = ui.input(|i| i.pointer.interact_pos());
        let press = ui.input(|i| i.pointer.press_origin());
        let primary = egui::PointerButton::Primary;
        if tool == SelectTool::Outline {
            self.hover = None;
            self.outline_input(response, mode, pointer, press);
            return;
        }

        // Tweak lights what it would take.
        self.hover = None;
        if tool == SelectTool::Tweak
            && self.drag.is_none()
            && response.hovered()
            && let Some(p) = ui.input(|i| i.pointer.hover_pos())
        {
            self.hover = self.pick_at(p);
        }

        if response.drag_started_by(primary) {
            let from = press.unwrap_or_default();
            self.drag = match tool {
                SelectTool::Tweak => {
                    let tweak_mode = SelectTool::Tweak.mode_with(Mode::Set, shift, ctrl);
                    Some(self.start_tweak_drag(from, tweak_mode))
                }
                SelectTool::Box => Some(Drag::Box(from, mode)),
                SelectTool::Lasso => Some(Drag::Lasso(vec![from], mode)),
                SelectTool::Circle => Some(self.start_circle(mode)),
                SelectTool::Outline | SelectTool::Loop | SelectTool::Ring => None,
            };
        }
        if response.dragged_by(primary)
            && let Some(p) = pointer
        {
            match &mut self.drag {
                Some(Drag::Lasso(points, _)) => {
                    if points
                        .last()
                        .is_none_or(|q| (p - *q).length() >= LASSO_STEP)
                    {
                        points.push(p);
                    }
                }
                Some(Drag::Circle { .. }) => self.paint_circle(p),
                Some(Drag::Move { .. }) => self.move_to(p),
                _ => {}
            }
        }
        if response.drag_stopped_by(primary) {
            match self.drag.take() {
                Some(Drag::Box(from, mode)) => {
                    let to = pointer.unwrap_or(from);
                    let shape = Shape::Box(Rect::from_two_pos(self.pixel(from), self.pixel(to)));
                    self.finish(&shape, mode, crate::select::box_crossing(from, to));
                }
                Some(Drag::Lasso(points, mode)) if points.len() >= 3 => {
                    let crossing = crate::select::lasso_crossing(&points);
                    let shape = Shape::Lasso(points.iter().map(|p| self.pixel(*p)).collect());
                    self.finish(&shape, mode, crossing);
                }
                Some(Drag::Circle {
                    start, mode, found, ..
                }) => self.finish_circle(&start, &found, mode),
                Some(Drag::Move {
                    anchor,
                    normal,
                    points,
                    before,
                }) => {
                    // Back where they started; the shell applies the move as
                    // one undo step.
                    let delta = pointer
                        .and_then(|p| self.on_plane(p, anchor, normal))
                        .map(|h| h - anchor);
                    if let Some(mesh) = &mut self.mesh {
                        for (&p, &q) in points.iter().zip(&before) {
                            mesh.set_position(p as usize, q);
                        }
                        self.mesh_changed = true;
                        if let Some(d) = delta.filter(|d| d.length() > 0.0) {
                            self.move_done =
                                Some(selection::move_edit(mesh, &points, d.to_array()));
                        }
                    }
                }
                _ => {}
            }
        }
        if response.clicked_by(primary)
            && let Some(p) = pointer
        {
            match tool {
                SelectTool::Tweak => {
                    let found = match (self.kind, self.pick_at(p)) {
                        (_, Some(Picked::Face(f))) => Found::Faces(vec![f]),
                        (_, Some(Picked::Point(v))) => Found::Points(vec![v]),
                        (_, Some(Picked::Edge(e))) => Found::Edges(vec![e]),
                        (kind, None) => Found::none(kind),
                    };
                    // The suite's keys (SD-MF-004): Ctrl adds, Shift takes
                    // away, Ctrl + Shift selects the path from the last
                    // item picked.
                    let found = if shift && ctrl {
                        self.path_to(&found).unwrap_or(found)
                    } else {
                        found
                    };
                    let mode = match (shift, ctrl) {
                        (true, true) | (false, true) => Mode::Extend,
                        (true, false) => Mode::Subtract,
                        (false, false) => Mode::Set,
                    };
                    self.last_pick = match &found {
                        Found::Points(v) => v.last().map(|&p| Found::Points(vec![p])),
                        Found::Edges(v) => v.last().map(|&e| Found::Edges(vec![e])),
                        Found::Faces(v) => v.last().map(|&f| Found::Faces(vec![f])),
                    };
                    // The select history (SD-MF-012): a plain click starts
                    // it afresh; Ctrl (and the path's end) makes the item
                    // active, even when already selected; Shift takes it out.
                    let picked = match &found {
                        Found::Points(v) => v.last().map(|&p| Element::Point(p)),
                        Found::Edges(v) => v.last().map(|&e| Element::Edge(e)),
                        Found::Faces(v) => v.last().map(|&f| Element::Face(f)),
                    };
                    match (shift, ctrl) {
                        (false, false) => self.history.set(picked),
                        (true, false) => {
                            if let Some(e) = picked {
                                self.history.remove(e);
                            }
                        }
                        _ => {
                            if let Some(e) = picked {
                                self.history.add(e);
                            }
                        }
                    }
                    self.done(&found, mode);
                }
                SelectTool::Circle => {
                    // A click paints one dab.
                    self.drag = Some(self.start_circle(mode));
                    self.paint_circle(p);
                    if let Some(Drag::Circle {
                        start, mode, found, ..
                    }) = self.drag.take()
                    {
                        self.finish_circle(&start, &found, mode);
                    }
                }
                SelectTool::Outline => {}
                SelectTool::Loop | SelectTool::Ring => {
                    let kind = self.kind;
                    let found = if let Some(e) = self.pick_edge_at(p) {
                        self.mesh
                            .as_ref()
                            .map(|m| {
                                use forge_mesh::select_ops as ops;
                                match (tool, kind == Kind::Faces) {
                                    (SelectTool::Loop, false) => Found::Edges(ops::edge_loop(m, e)),
                                    (SelectTool::Ring, false) => {
                                        Found::Edges(ops::edge_ring(m, e).0)
                                    }
                                    _ => Found::Faces(ops::edge_ring(m, e).1),
                                }
                            })
                            .unwrap_or_else(|| Found::none(kind))
                    } else {
                        Found::none(kind)
                    };
                    let mode = match (shift, ctrl) {
                        (_, true) => Mode::Extend,
                        (true, false) => Mode::Subtract,
                        (false, false) => Mode::Set,
                    };
                    self.done(&found, mode);
                }
                SelectTool::Box | SelectTool::Lasso => {
                    // A click with no drag finds nothing: Set clears, as a
                    // box round nothing does in Blender.
                    self.done(&Found::none(self.kind), mode);
                }
            }
        }
    }

    /// What Tweak takes at `p` (points): the face under it, or the point or
    /// edge nearest it within reach.
    fn pick_at(&mut self, p: Pos2) -> Option<Picked> {
        let px = self.pixel(p);
        if self.kind == Kind::Faces {
            let t = self.triangle_at(p)?;
            let tri_face = self.triangle_faces();
            let face = tri_face[t as usize];
            self.hover_triangles = face_triangles(t, tri_face);
            return Some(Picked::Face(face));
        }
        let reach = TWEAK_REACH * self.ppp;
        let by_centre = self.by_centre();
        let screen = self.screen();
        if by_centre {
            return match self.kind {
                Kind::Vertices => nearest(
                    screen
                        .points
                        .iter()
                        .enumerate()
                        .filter_map(|(i, q)| q.map(|q| (i as u32, (q - px).length()))),
                    reach,
                )
                .map(Picked::Point),
                _ => nearest(
                    screen.edges.iter().filter_map(|&[a, b]| {
                        let (qa, qb) = (screen.points[a as usize]?, screen.points[b as usize]?);
                        Some(([a, b], segment_distance(px, qa, qb)))
                    }),
                    reach,
                )
                .map(Picked::Edge),
            };
        }
        if !self.prepare() {
            return None;
        }
        let faces = {
            let (image, _, tri_face, _) = self.picking()?;
            faces_of(&image.near(px, reach), tri_face)
        };
        match self.kind {
            Kind::Vertices => {
                let candidates = self.face_points(&faces);
                nearest(
                    candidates.into_iter().filter_map(|v| {
                        let q = screen.points[v as usize]?;
                        self.point_shows(v, q).then(|| (v, (q - px).length()))
                    }),
                    reach,
                )
                .map(Picked::Point)
            }
            _ => {
                let candidates = self.face_edge_list(&faces);
                nearest(
                    candidates.into_iter().filter_map(|[a, b]| {
                        let (qa, qb) = (screen.points[a as usize]?, screen.points[b as usize]?);
                        self.edge_shows([a, b], qa, qb)
                            .then(|| ([a, b], segment_distance(px, qa, qb)))
                    }),
                    reach,
                )
                .map(Picked::Edge)
            }
        }
    }

    /// The edge nearest `p` within reach, whatever the select mode — for the
    /// Loop and Ring tools, which always start from an edge.
    fn pick_edge_at(&mut self, p: Pos2) -> Option<[u32; 2]> {
        let px = self.pixel(p);
        let reach = TWEAK_REACH * self.ppp;
        let screen = self.screen();
        if self.by_centre() {
            return nearest(
                screen.edges.iter().filter_map(|&[a, b]| {
                    let (qa, qb) = (screen.points[a as usize]?, screen.points[b as usize]?);
                    Some(([a, b], segment_distance(px, qa, qb)))
                }),
                reach,
            );
        }
        if !self.prepare() {
            return None;
        }
        let faces = {
            let (image, _, tri_face, _) = self.picking()?;
            faces_of(&image.near(px, reach), tri_face)
        };
        let candidates = self.face_edge_list(&faces);
        nearest(
            candidates.into_iter().filter_map(|[a, b]| {
                let (qa, qb) = (screen.points[a as usize]?, screen.points[b as usize]?);
                self.edge_shows([a, b], qa, qb)
                    .then(|| ([a, b], segment_distance(px, qa, qb)))
            }),
            reach,
        )
    }

    /// What lies in `shape` (image pixels), of the select mode's kind:
    /// edges by both ends inside, or with `crossing` (or none inside and
    /// `fall_back`) by touching it. `screen` is where everything is on
    /// screen, for X-Ray.
    fn found_in(
        &mut self,
        shape: &Shape,
        screen: Option<&Screen>,
        crossing: bool,
        directed: bool,
    ) -> Found {
        let kind = self.kind;
        // Box and Lasso (`directed`) take by window or crossing, so no
        // edge falls back from inside to touching (SD-MF-013).
        let fall_back = false;
        if let Some(screen) = screen {
            let inside = |q: Option<Pos2>| q.is_some_and(|q| shape.contains(q));
            return match kind {
                Kind::Faces if directed => {
                    Found::Faces(self.faces_by_direction(screen, shape, crossing, None))
                }
                Kind::Faces => Found::Faces(faces_by_centre(&screen.centres, shape)),
                Kind::Vertices => Found::Points(
                    (0..screen.points.len() as u32)
                        .filter(|&v| inside(screen.points[v as usize]))
                        .collect(),
                ),
                Kind::Edges => {
                    let ends = |e: &[u32; 2]| {
                        Some((screen.points[e[0] as usize]?, screen.points[e[1] as usize]?))
                    };
                    Found::Edges(pick_edges(
                        screen
                            .edges
                            .iter()
                            .filter_map(|e| ends(e).map(|(a, b)| (*e, a, b))),
                        shape,
                        crossing,
                        fall_back,
                    ))
                }
            };
        }
        if kind == Kind::Faces {
            let shown = self.faces_in_image(shape);
            if !directed || crossing || !self.prepare() {
                return Found::Faces(shown);
            }
            // A window: of the faces showing, those wholly inside.
            let screen = self.screen();
            return Found::Faces(self.faces_by_direction(&screen, shape, false, Some(&shown)));
        }
        let faces = self.faces_in_image(shape);
        if !self.prepare() {
            return Found::none(kind);
        }
        let screen = self.screen();
        match kind {
            Kind::Vertices => {
                let candidates = self.face_points(&faces);
                Found::Points(
                    candidates
                        .into_iter()
                        .filter(|&v| {
                            screen.points[v as usize]
                                .is_some_and(|q| shape.contains(q) && self.point_shows(v, q))
                        })
                        .collect(),
                )
            }
            _ => {
                let candidates = self.face_edge_list(&faces);
                let shown: Vec<([u32; 2], Pos2, Pos2)> = candidates
                    .into_iter()
                    .filter_map(|[a, b]| {
                        let (qa, qb) = (screen.points[a as usize]?, screen.points[b as usize]?);
                        self.edge_shows([a, b], qa, qb).then_some(([a, b], qa, qb))
                    })
                    .collect();
                Found::Edges(pick_edges(shown.into_iter(), shape, crossing, fall_back))
            }
        }
    }

    /// The faces `shape` takes by window or `crossing`: of `among` if
    /// given (the faces showing), else every live face.
    fn faces_by_direction(
        &self,
        screen: &Screen,
        shape: &Shape,
        crossing: bool,
        among: Option<&[u32]>,
    ) -> Vec<u32> {
        let Some(mesh) = &self.mesh else {
            return Vec::new();
        };
        let take = |f: u32| {
            let corners: Vec<Option<Pos2>> = mesh
                .face(f as usize)
                .iter()
                .map(|&v| screen.points.get(v as usize).copied().flatten())
                .collect();
            let middle = screen.centres.get(f as usize).copied().flatten();
            crate::select::face_taken(&corners, middle, shape, crossing)
        };
        match among {
            Some(list) => list.iter().copied().filter(|&f| take(f)).collect(),
            None => (0..mesh.face_count() as u32)
                .filter(|&f| mesh.face_visible(f as usize) && take(f))
                .collect(),
        }
    }

    /// Starts painting a circle by `mode`: Set clears the selection of the
    /// select mode's kind first.
    fn start_circle(&mut self, mode: Mode) -> Drag {
        let kind = self.kind;
        let screen = self.by_centre().then(|| self.screen());
        let Some(mesh) = self.mesh.as_mut() else {
            return Drag::Circle {
                start: Snapshot::default(),
                mode,
                found: Found::none(kind),
                screen,
            };
        };
        let start = Snapshot::of(mesh);
        if mode == Mode::Set {
            match kind {
                Kind::Faces => (0..mesh.face_count()).for_each(|f| mesh.set_selected(f, false)),
                Kind::Vertices => {
                    (0..mesh.vertex_count()).for_each(|p| mesh.set_point_selected(p, false))
                }
                Kind::Edges => {
                    let on: Vec<[u32; 2]> = mesh.selected_edges().iter().copied().collect();
                    for [a, b] in on {
                        mesh.set_edge_selected(a, b, false);
                    }
                }
            }
            self.selection_changed = true;
        }
        Drag::Circle {
            start,
            mode,
            found: Found::none(kind),
            screen,
        }
    }

    /// Paints the circle at `p` (points): what is under it shows the drag's
    /// mode at once.
    fn paint_circle(&mut self, p: Pos2) {
        let shape = Shape::Circle(self.pixel(p), self.circle_diameter * 0.5 * self.ppp);
        let Some(Drag::Circle {
            start,
            mode,
            mut found,
            screen,
        }) = self.drag.take()
        else {
            return;
        };
        let dab = self.found_in(&shape, screen.as_ref(), true, false);
        let on = mode != Mode::Subtract;
        if let Some(mesh) = self.mesh.as_mut() {
            match &dab {
                Found::Faces(fs) => {
                    for &f in fs {
                        if mesh.face_visible(f as usize) {
                            mesh.set_selected(f as usize, on);
                        }
                    }
                }
                Found::Points(ps) => ps
                    .iter()
                    .for_each(|&v| mesh.set_point_selected(v as usize, on)),
                Found::Edges(es) => es
                    .iter()
                    .for_each(|&[a, b]| mesh.set_edge_selected(a, b, on)),
            }
            self.selection_changed = true;
        }
        found.extend(dab);
        self.drag = Some(Drag::Circle {
            start,
            mode,
            found,
            screen,
        });
    }

    /// Ends a circle's painting: the selection goes back to `start` and
    /// what it found joins by `mode`, handed over as one undo step.
    fn finish_circle(&mut self, start: &Snapshot, found: &Found, mode: Mode) {
        let Some(mesh) = self.mesh.as_mut() else {
            return;
        };
        start.restore(mesh);
        self.selection_changed = true;
        self.done(found, mode);
    }

    /// Ends a box or lasso: what is in `shape` joins by `mode`.
    fn finish(&mut self, shape: &Shape, mode: Mode, crossing: bool) {
        let screen = self.by_centre().then(|| self.screen());
        let found = self.found_in(shape, screen.as_ref(), crossing, true);
        self.done(&found, mode);
    }

    /// Moves a Tweak drag's points with the pointer at `p`, shown live.
    fn move_to(&mut self, p: Pos2) {
        let Some(Drag::Move {
            anchor,
            normal,
            points,
            before,
        }) = &self.drag
        else {
            return;
        };
        // A large mesh would be sent to the GPU again every frame (the raven,
        // 8.7 million points: 1.7 s a frame): it moves when the button is
        // let go, the guide line showing the way meanwhile.
        if self
            .mesh
            .as_ref()
            .is_some_and(|m| m.vertex_count() > LIVE_MOVE_LIMIT)
        {
            return;
        }
        let Some(hit) = self.on_plane(p, *anchor, *normal) else {
            return;
        };
        let d = hit - *anchor;
        let moved: Vec<(usize, [f32; 3])> = points
            .iter()
            .zip(before)
            .map(|(&v, q)| {
                (
                    v as usize,
                    [
                        (f64::from(q[0]) + d.x) as f32,
                        (f64::from(q[1]) + d.y) as f32,
                        (f64::from(q[2]) + d.z) as f32,
                    ],
                )
            })
            .collect();
        if let Some(mesh) = &mut self.mesh {
            for (v, q) in moved {
                mesh.set_position(v, q);
            }
            self.mesh_changed = true;
        }
    }

    /// The path pick: from the last item picked to the one in `found`,
    /// the shortest way, in order (`forge_mesh::selection`). `None` with
    /// nothing picked before, a different kind, or no way between.
    fn path_to(&self, found: &Found) -> Option<Found> {
        let mesh = self.mesh.as_ref()?;
        match (self.last_pick.as_ref()?, found) {
            (Found::Points(a), Found::Points(b)) => Some(Found::Points(selection::point_path(
                mesh,
                *a.first()?,
                *b.first()?,
            )?)),
            (Found::Edges(a), Found::Edges(b)) => Some(Found::Edges(selection::edge_path(
                mesh,
                *a.first()?,
                *b.first()?,
            )?)),
            (Found::Faces(a), Found::Faces(b)) => Some(Found::Faces(selection::face_path(
                mesh,
                *a.first()?,
                *b.first()?,
            )?)),
            _ => None,
        }
    }

    /// Hands over the flips that join `found` to the selection by `mode`.
    fn done(&mut self, found: &Found, mode: Mode) {
        if let Some(mesh) = &self.mesh {
            let flips = selection::change(mesh, found, mode);
            if !flips.is_empty() {
                self.selection_done = Some(flips);
            }
        }
    }

    /// Whether shapes take faces by their centres, front and back (X-Ray,
    /// Wireframe, or a display without the face-ID pass), rather than by
    /// what shows.
    fn by_centre(&self) -> bool {
        self.style.xray
            || self.style.mode == DrawMode::Wireframe
            || !self
                .renderer
                .as_ref()
                .is_some_and(CanvasRenderer::full_display)
    }

    /// Screen position (points) → face-ID image pixel.
    fn pixel(&self, p: Pos2) -> Pos2 {
        ((p - self.rect.min) * self.ppp).to_pos2()
    }

    /// The faces showing inside `shape` (image pixels).
    fn faces_in_image(&mut self, shape: &Shape) -> Vec<u32> {
        let triangles = match self.id_image() {
            Some(image) => image.triangles_in(shape),
            None => return Vec::new(),
        };
        faces_of(&triangles, self.triangle_faces())
    }

    /// The display triangle showing at `p` (points), if any.
    fn triangle_at(&mut self, p: Pos2) -> Option<u32> {
        let px = self.pixel(p);
        self.id_image()?.at(px)
    }

    /// Mesh point `q` on screen, in image pixels; `None` behind the camera.
    fn to_pixel(&self, q: DVec3) -> Option<Pos2> {
        let (aspect, size) = (self.aspect(), self.rect.size() * self.ppp);
        let ndc = self.camera.project(q, aspect)?;
        Some(pos2(
            ((ndc.x + 1.0) * 0.5) as f32 * size.x,
            ((1.0 - ndc.y) * 0.5) as f32 * size.y,
        ))
    }

    /// Where the shown mesh falls on screen.
    fn screen(&self) -> Screen {
        let Some(mesh) = &self.mesh else {
            return Screen {
                points: Vec::new(),
                centres: Vec::new(),
                edges: Vec::new(),
            };
        };
        let p = mesh.positions();
        let at = |v: u32| {
            let q = p[v as usize];
            DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
        };
        let mut used = vec![false; mesh.vertex_count()];
        let centres = (0..mesh.face_count())
            .map(|f| {
                if !mesh.face_visible(f) {
                    return None;
                }
                let c = mesh.face(f);
                c.iter().for_each(|&v| used[v as usize] = true);
                let sum = c.iter().fold(DVec3::ZERO, |s, &v| s + at(v));
                self.to_pixel(sum / c.len() as f64)
            })
            .collect();
        let points = (0..mesh.vertex_count() as u32)
            .map(|v| {
                if used[v as usize] {
                    self.to_pixel(at(v))
                } else {
                    None
                }
            })
            .collect();
        let mut edges: Vec<[u32; 2]> = if self.kind == Kind::Edges {
            selection::live_edges(mesh).into_iter().collect()
        } else {
            Vec::new()
        };
        edges.sort_unstable();
        Screen {
            points,
            centres,
            edges,
        }
    }

    /// Makes the face-ID image and each display triangle's face and points
    /// ready for [`Self::picking`]. Returns whether they are.
    fn prepare(&mut self) -> bool {
        if self.id_image().is_none() {
            return false;
        }
        self.triangle_faces();
        if self.triangle_corners.is_none() {
            self.triangle_corners =
                Some(self.mesh.as_ref().map_or_else(Vec::new, RawMesh::triangles));
        }
        true
    }

    /// The face-ID image, each display triangle's points and face, and the
    /// mesh, once [`Self::prepare`]d.
    fn picking(&self) -> Option<(&IdImage, &[u32], &[u32], &RawMesh)> {
        Some((
            &self.ids.as_ref()?.1,
            self.triangle_corners.as_deref()?,
            self.triangle_face.as_deref()?,
            self.mesh.as_ref()?,
        ))
    }

    /// The points of the faces `faces`, sorted, each once.
    fn face_points(&self, faces: &[u32]) -> Vec<u32> {
        let Some(mesh) = &self.mesh else {
            return Vec::new();
        };
        let mut out: Vec<u32> = faces
            .iter()
            .flat_map(|&f| mesh.face(f as usize).iter().copied())
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// The edges of the faces `faces`, sorted, each once.
    fn face_edge_list(&self, faces: &[u32]) -> Vec<[u32; 2]> {
        let Some(mesh) = &self.mesh else {
            return Vec::new();
        };
        let mut out: Vec<[u32; 2]> = faces
            .iter()
            .flat_map(|&f| selection::face_edges(mesh.face(f as usize)).collect::<Vec<_>>())
            .collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// Whether point `v`, at `q` on screen, shows in the face-ID image: a
    /// triangle of its shows right by it. Needs [`Self::prepare`].
    fn point_shows(&self, v: u32, q: Pos2) -> bool {
        let Some((image, corners, _, _)) = self.picking() else {
            return false;
        };
        image.shows(q, SHOWS_REACH * self.ppp, |t| {
            corners[3 * t as usize..3 * t as usize + 3].contains(&v)
        })
    }

    /// Whether edge `e`, from `a` to `b` on screen, shows in the face-ID
    /// image somewhere along it: a face of the edge shows there. Needs
    /// [`Self::prepare`].
    fn edge_shows(&self, e: [u32; 2], a: Pos2, b: Pos2) -> bool {
        let Some((image, _, tri_face, mesh)) = self.picking() else {
            return false;
        };
        let has = |t: u32| {
            let c = mesh.face(tri_face[t as usize] as usize);
            c.contains(&e[0]) && c.contains(&e[1])
        };
        [0.25, 0.5, 0.75]
            .iter()
            .any(|&k| image.shows(a + (b - a) * k, SHOWS_REACH * self.ppp, has))
    }

    /// Each display triangle's face, worked out once per upload.
    fn triangle_faces(&mut self) -> &[u32] {
        let mesh = self.mesh.as_ref();
        self.triangle_face
            .get_or_insert_with(|| mesh.map_or_else(Vec::new, selection::triangle_faces))
    }

    /// The face-ID image of the view as it is now, drawn again if the view,
    /// the canvas size or the mesh has changed since the last one. `None`
    /// without the shader-drawn display.
    fn id_image(&mut self) -> Option<&IdImage> {
        if self.voxel_preview.is_some() {
            return None;
        }
        self.sync();
        let width = (self.rect.width() * self.ppp).round().max(1.0) as u32;
        let height = (self.rect.height() * self.ppp).round().max(1.0) as u32;
        let aspect = f64::from(width) / f64::from(height);
        let key: IdKey = (
            self.camera.view_proj(aspect, DVec3::ZERO).to_cols_array(),
            width,
            height,
            self.uploads,
        );
        if self.ids.as_ref().is_none_or(|(k, _)| *k != key) {
            let rs = self.render_state.as_ref()?;
            let renderer = self.renderer.as_mut()?;
            let started = std::time::Instant::now();
            let ids = renderer.face_ids(&rs.device, &rs.queue, &self.camera, width, height)?;
            log::debug!(
                "select: face ids {width} × {height} in {} ms",
                started.elapsed().as_millis()
            );
            self.ids = Some((key, IdImage { width, height, ids }));
        }
        self.ids.as_ref().map(|(_, image)| image)
    }

    /// Draws the select shapes over the canvas: the box or lasso being
    /// dragged, and Select Circle's brush at the cursor.
    fn draw_select(&self, ui: &Ui, response: &egui::Response) {
        let Some(tool) = self.select else { return };
        let painter = ui.painter_at(self.rect);
        let stroke = Stroke::new(1.0, SHAPE);
        let pointer = ui.input(|i| i.pointer.interact_pos());
        match &self.drag {
            Some(Drag::Box(from, _)) => {
                if let Some(to) = pointer {
                    painter.rect_stroke(
                        Rect::from_two_pos(*from, to),
                        0.0,
                        stroke,
                        egui::StrokeKind::Middle,
                    );
                }
            }
            Some(Drag::Move { anchor, .. }) => {
                // The move's guide: from the grab to the pointer (on large
                // meshes it is all that shows until the button is let go).
                if let (Some(from), Some(to)) = (self.project(*anchor), pointer) {
                    painter.line_segment([from, to], stroke);
                    painter.circle_stroke(from, 3.0, stroke);
                }
            }
            Some(Drag::Lasso(points, _)) => {
                let mut line = points.clone();
                if let Some(p) = pointer {
                    line.push(p);
                }
                if let Some(&first) = line.first() {
                    line.push(first);
                }
                painter.add(egui::Shape::line(line, stroke));
            }
            _ => {}
        }
        if let Some(outline) = &self.outline {
            let thick = Stroke::new(2.0, OUTLINE);
            let mesh = self.mesh.as_ref();
            for way in outline.lines() {
                let line: Vec<Pos2> = way
                    .iter()
                    .filter_map(|&v| mesh.and_then(|m| self.project(point_of(m, v))))
                    .collect();
                painter.add(egui::Shape::line(line, thick));
            }
            for (i, &v) in outline.anchors.iter().enumerate() {
                if let Some(at) = mesh.and_then(|m| self.project(point_of(m, v))) {
                    let r = if i == 0 { 5.0 } else { 3.5 };
                    painter.circle_filled(at, r, OUTLINE);
                    painter.circle_stroke(at, r, Stroke::new(1.0, SHAPE));
                }
            }
        }
        if tool == SelectTool::Circle
            && (response.hovered() || self.drag.is_some())
            && let Some(p) = ui.input(|i| i.pointer.hover_pos())
        {
            painter.circle_stroke(p, self.circle_diameter * 0.5, stroke);
        }
    }
}

/// The edges among `edges` (each with its ends on screen) that `shape`
/// takes: with `crossing`, those touching it; otherwise those with both
/// ends inside, or with `fall_back` and none such, those touching it, as
/// Blender's Box and Lasso take edges.
fn pick_edges(
    edges: impl Iterator<Item = ([u32; 2], Pos2, Pos2)>,
    shape: &Shape,
    crossing: bool,
    fall_back: bool,
) -> Vec<[u32; 2]> {
    let edges: Vec<_> = edges.collect();
    let touching = || {
        edges
            .iter()
            .filter(|(_, a, b)| shape.crosses(*a, *b))
            .map(|(e, ..)| *e)
            .collect()
    };
    if crossing {
        return touching();
    }
    let inside: Vec<[u32; 2]> = edges
        .iter()
        .filter(|(_, a, b)| shape.contains(*a) && shape.contains(*b))
        .map(|(e, ..)| *e)
        .collect();
    if inside.is_empty() && fall_back {
        touching()
    } else {
        inside
    }
}

/// What picking needs of the shown mesh.
struct Pick {
    faces: Vec<u32>,
    /// Display triangles, three point indices each.
    triangles: Vec<u32>,
    /// The BVH over them.
    bvh: TriangleBvh,
    /// The mesh box's diagonal, mm: how far a parallel view's ray starts
    /// back.
    reach: f64,
}

/// Builds `mesh`'s BVH on a worker thread; the result arrives on the
/// returned channel. Dropping the channel lets the result fall away.
fn build_pick(mesh: &RawMesh) -> Receiver<Pick> {
    let (send, receive) = channel();
    let points = mesh.positions().to_vec();
    let triangles = mesh.triangles();
    let faces = selection::triangle_faces(mesh);
    let reach = mesh.bounds().map_or(0.0, |(lo, hi)| {
        let d = |i: usize| f64::from(hi[i]) - f64::from(lo[i]);
        (d(0) * d(0) + d(1) * d(1) + d(2) * d(2)).sqrt()
    }) * 2.0;
    std::thread::spawn(move || {
        let started = std::time::Instant::now();
        let bvh = TriangleBvh::build(&points, &triangles);
        log::info!(
            "pick: BVH over {} triangles in {} ms, {} MB",
            bvh.triangle_count(),
            started.elapsed().as_millis(),
            bvh.bytes() / 1_000_000
        );
        let _ = send.send(Pick {
            faces,
            triangles,
            bvh,
            reach,
        });
    });
    receive
}

/// The pie entry the cursor points at, outside the dead zone.
fn pie_choice(centre: Pos2, cursor: Pos2) -> Option<usize> {
    let d = cursor - centre;
    if d.length() < PIE_DEAD {
        return None;
    }
    // Screen y grows downward; the pie's angles are counter-clockwise, y up.
    let deg = (-d.y).atan2(d.x).to_degrees().rem_euclid(360.0);
    Some(((deg + 22.5) / 45.0) as usize % 8)
}

/// Points per wheel line, as egui counts them.
const LINE_POINTS: f32 = 40.0;

/// One frame's wheel and touchpad input, from the raw events so the keys
/// are those held (egui's own Shift and Ctrl conversions are left as they
/// are for the panels). Taken from SketchSmith 1.8.0's `wheel_input`
/// (`canvas.rs` at 9561ce9; SD-MF-020).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Wheel {
    /// Scrolling with Shift held, in points (content direction).
    shift: egui::Vec2,
    /// Scrolling with Ctrl (or Cmd) held, in points.
    ctrl: egui::Vec2,
    /// Pinch zoom factor (above 1 zooms in).
    pinch: f32,
}

/// Reads this frame's [`Wheel`]; a page counts as the canvas height.
fn wheel_input(ui: &Ui, page: f32) -> Wheel {
    ui.input(|i| wheel_from(&i.events, page))
}

/// The [`Wheel`] that `events` make.
fn wheel_from(events: &[egui::Event], page: f32) -> Wheel {
    let mut w = Wheel {
        shift: egui::Vec2::ZERO,
        ctrl: egui::Vec2::ZERO,
        pinch: 1.0,
    };
    for e in events {
        match e {
            egui::Event::MouseWheel {
                unit,
                delta,
                modifiers,
                ..
            } => {
                let d = *delta
                    * match unit {
                        egui::MouseWheelUnit::Point => 1.0,
                        egui::MouseWheelUnit::Line => LINE_POINTS,
                        egui::MouseWheelUnit::Page => page,
                    };
                if modifiers.command || modifiers.ctrl {
                    w.ctrl += d;
                } else if modifiers.shift {
                    w.shift += d;
                }
            }
            egui::Event::Zoom(f) => w.pinch *= *f,
            _ => {}
        }
    }
    w
}

/// Mesh point `v`'s position.
fn point_of(mesh: &RawMesh, v: u32) -> DVec3 {
    let q = mesh.positions()[v as usize];
    DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
}

impl Canvas {
    /// Drives Outline from the mouse: see the module's notes.
    fn outline_input(
        &mut self,
        response: &egui::Response,
        mode: Mode,
        pointer: Option<Pos2>,
        press: Option<Pos2>,
    ) {
        let primary = egui::PointerButton::Primary;
        if response.drag_started_by(primary) {
            let from = press.unwrap_or_default();
            self.moving = self.near_anchor(from);
            self.drawing =
                self.moving.is_none() && !self.outline.as_ref().is_some_and(|o| o.closed);
            if self.drawing {
                self.add_outline_point(from);
            }
        }
        if response.dragged_by(primary)
            && let Some(p) = pointer
        {
            if let Some(i) = self.moving {
                if let Some(v) = self.outline_point(p) {
                    self.with_outline(|o, mesh, links| o.move_to(mesh, links, i, v));
                }
            } else if self.drawing {
                let last = self
                    .outline
                    .as_ref()
                    .and_then(|o| o.anchors.last().copied());
                let far = last
                    .and_then(|v| self.anchor_at(v))
                    .is_none_or(|q| (p - q).length() >= OUTLINE_STEP);
                if far {
                    self.add_outline_point(p);
                }
            }
        }
        if response.drag_stopped_by(primary) {
            if self.drawing
                && let Some(p) = pointer
            {
                self.close_near_start(p);
            }
            self.moving = None;
            self.drawing = false;
        }
        if response.clicked_by(primary)
            && let Some(p) = pointer
        {
            self.outline_click(p, mode);
        }
        if response.clicked_by(egui::PointerButton::Secondary)
            && !response.ctx.input(|i| i.modifiers.shift)
            && let Some(p) = pointer
            && let Some(i) = self.near_anchor(p)
        {
            self.with_outline(|o, mesh, links| o.remove(mesh, links, i));
            if self.outline.as_ref().is_some_and(|o| o.anchors.is_empty()) {
                self.outline = None;
            }
        }
    }

    /// A click with Outline: closes, adds a point, or selects inside.
    fn outline_click(&mut self, p: Pos2, mode: Mode) {
        let closed = self.outline.as_ref().is_some_and(|o| o.closed);
        if self.near_anchor(p).is_some() {
            if !closed {
                self.close_near_start(p);
            }
            return;
        }
        if let Some(j) = self.near_join(p) {
            if let Some(v) = self.outline_point(p) {
                self.with_outline(|o, mesh, links| o.insert(mesh, links, j, v));
            }
            return;
        }
        if closed {
            self.select_inside(p, mode);
        } else {
            self.add_outline_point(p);
        }
    }

    /// Closes the outline if `p` is near its first point; a last point
    /// dropped that near the start goes, as it would only double it.
    fn close_near_start(&mut self, p: Pos2) {
        let first = self
            .outline
            .as_ref()
            .and_then(|o| o.anchors.first().copied());
        let near = first
            .and_then(|v| self.anchor_at(v))
            .is_some_and(|q| (p - q).length() <= OUTLINE_REACH);
        if !near {
            return;
        }
        let last = self.outline.as_ref().and_then(|o| {
            let n = o.anchors.len();
            (n > 3).then(|| o.anchors[n - 1])
        });
        if let Some(v) = last
            && self
                .anchor_at(v)
                .is_some_and(|q| (p - q).length() <= OUTLINE_REACH)
        {
            self.with_outline(|o, mesh, links| {
                let n = o.anchors.len();
                o.remove(mesh, links, n - 1);
            });
        }
        let mut closed = false;
        self.with_outline(|o, mesh, links| closed = o.close(mesh, links));
        if !closed && self.outline.as_ref().is_some_and(|o| !o.closed) {
            self.message = Some("Outline Needs Three Points To Close".to_owned());
        }
    }

    /// Adds the surface point under `p` to the end of the outline,
    /// starting one if there is none.
    fn add_outline_point(&mut self, p: Pos2) {
        let Some(v) = self.outline_point(p) else {
            return;
        };
        self.outline.get_or_insert_with(Outline::default);
        self.with_outline(|o, mesh, links| o.push(mesh, links, v));
    }

    /// Runs `edit` on the outline with the mesh and its links, working the
    /// links out first if they are missing or old.
    fn with_outline(&mut self, edit: impl FnOnce(&mut Outline, &RawMesh, &Links)) {
        let Some(mesh) = self.mesh.as_ref() else {
            return;
        };
        if self.links.as_ref().is_none_or(|(r, _)| *r != self.revision) {
            self.links = Some((self.revision, Links::of(mesh)));
        }
        if let (Some(o), Some((_, links))) = (self.outline.as_mut(), self.links.as_ref()) {
            edit(o, mesh, links);
        }
    }

    /// The mesh point nearest the surface under `p`: a corner of the
    /// triangle hit.
    fn outline_point(&self, p: Pos2) -> Option<u32> {
        let hit = self.surface_hit(self.ndc(p), self.aspect())?;
        let (mesh, pick) = (self.mesh.as_ref()?, self.pick.as_ref()?);
        let t = hit.triangle as usize * 3;
        pick.triangles
            .get(t..t + 3)?
            .iter()
            .copied()
            .min_by(|&a, &b| {
                let d = |v: u32| (point_of(mesh, v) - hit.point).length_squared();
                d(a).total_cmp(&d(b))
            })
    }

    /// Where mesh point `v` shows, in points.
    fn anchor_at(&self, v: u32) -> Option<Pos2> {
        self.project(point_of(self.mesh.as_ref()?, v))
    }

    /// The outline point within reach of `p`, nearest first.
    fn near_anchor(&self, p: Pos2) -> Option<usize> {
        let o = self.outline.as_ref()?;
        nearest(
            o.anchors
                .iter()
                .enumerate()
                .filter_map(|(i, &v)| Some((i, (self.anchor_at(v)? - p).length()))),
            OUTLINE_REACH,
        )
    }

    /// The join whose line passes within reach of `p`.
    fn near_join(&self, p: Pos2) -> Option<usize> {
        let o = self.outline.as_ref()?;
        nearest(
            o.paths.iter().enumerate().filter_map(|(j, way)| {
                let way = way.as_ref()?;
                let screen: Vec<Pos2> = way.iter().filter_map(|&v| self.anchor_at(v)).collect();
                let d = screen
                    .windows(2)
                    .map(|s| segment_distance(p, s[0], s[1]))
                    .fold(f32::INFINITY, f32::min);
                Some((j, d))
            }),
            OUTLINE_REACH,
        )
    }

    /// Select Inside: what the closed outline rings on the side of the
    /// face under `p` joins the selection by `mode`.
    fn select_inside(&mut self, p: Pos2, mode: Mode) {
        let Some(hit) = self.surface_hit(self.ndc(p), self.aspect()) else {
            return;
        };
        let seed = self.triangle_faces().get(hit.triangle as usize).copied();
        let edges = match self.outline.as_ref().map(Outline::edges) {
            Some(Ok(edges)) => edges,
            Some(Err(_)) => {
                self.message = Some(
                    "Outline Not Closed: Its Points Are On Separate Pieces · Nothing Selected"
                        .to_owned(),
                );
                return;
            }
            None => return,
        };
        let Some(seed) = seed else { return };
        let mut faces = Vec::new();
        self.with_outline(|_, mesh, links| {
            faces = crate::outline::inside(mesh, links, &edges, seed);
        });
        let Some(mesh) = self.mesh.as_ref() else {
            return;
        };
        let found = match self.kind {
            Kind::Faces => Found::Faces(faces),
            Kind::Vertices => {
                let mut points: Vec<u32> = faces
                    .iter()
                    .flat_map(|&f| mesh.face(f as usize).iter().copied())
                    .collect();
                points.sort_unstable();
                points.dedup();
                Found::Points(points)
            }
            Kind::Edges => {
                let mut edges: Vec<[u32; 2]> = faces
                    .iter()
                    .flat_map(|&f| selection::face_edges(mesh.face(f as usize)).collect::<Vec<_>>())
                    .collect();
                edges.sort_unstable();
                edges.dedup();
                Found::Edges(edges)
            }
        };
        self.done(&found, mode);
    }
}

impl Canvas {
    pub fn relax_preview(&mut self, preview: Option<RawMesh>) {
        self.voxel_preview(preview);
        self.relax_wire = self.voxel_preview.is_some();
    }
    pub fn open_patch(
        &mut self,
        source: (u64, u64),
        reference: &RawMesh,
    ) -> Result<(), &'static str> {
        let m = self.mesh().ok_or("Open a mesh first")?;
        let edit = forge_retopo::patch::build(m, reference)?;
        self.set_select(None);
        self.nav = NavTool::None;
        self.patch = Some((source, edit));
        Ok(())
    }
    pub fn patch_source(&self) -> Option<(u64, u64)> {
        self.patch.as_ref().map(|(s, _)| *s)
    }
    pub fn close_patch(&mut self) {
        self.patch = None;
    }
    pub fn patch_edit(&mut self, source: (u64, u64)) -> Option<Edit> {
        let (state, edit) = self.patch.take()?;
        (source == state).then_some(edit)
    }
    pub fn patch_controls(&mut self, ui: &mut Ui) -> bool {
        let Some((_, edit)) = &self.patch else {
            return false;
        };
        ui.strong("Patch Fill");
        ui.label(format!(
            "Quads · {}   New points · {}",
            edit.added_faces.len(),
            edit.added_points.len()
        ));
        ui.weak("Apply joins the patch to the selected rim. Undo reopens it.");
        ui.horizontal(|ui| {
            let apply = ui.button("Apply").clicked();
            if ui.button("Cancel").clicked() {
                self.close_patch();
            }
            apply
        })
        .inner
    }
    fn draw_patch(&self, ui: &Ui) {
        let (Some(m), Some((_, edit))) = (self.mesh(), &self.patch) else {
            return;
        };
        let painter = ui.painter_at(self.rect);
        let screen = |v: u32| {
            let i = v as usize;
            let p = if i < m.vertex_count() {
                point_of(m, v)
            } else {
                DVec3::from_array(edit.added_points[i - m.vertex_count()].map(f64::from))
            };
            self.project(p)
        };
        for face in &edit.added_faces {
            for [a, b] in selection::face_edges(face) {
                if let (Some(a), Some(b)) = (screen(a), screen(b)) {
                    painter.line_segment([a, b], Stroke::new(2., MEASURE_DOT));
                }
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn patch_preview_is_non_destructive_and_expires_with_source() {
        let mut c = Canvas::new(None);
        let reference = forge_mesh::test_meshes::quad_box(2.);
        let mut mesh = reference.clone();
        mesh.set_removed(1, true);
        mesh.set_edge_selected(4, 5, true);
        c.set_mesh(mesh);
        let state = (c.revision(), 0);
        c.open_patch(state, &reference).unwrap();
        assert_eq!(c.patch_source(), Some(state));
        c.close_patch();
        assert!(c.patch_edit(state).is_none());
        c.open_patch(state, &reference).unwrap();
        assert!(c.patch_edit((state.0, 1)).is_none());
        c.open_patch(state, &reference).unwrap();
        let edit = c.patch_edit(state).unwrap();
        assert_eq!(edit.added_faces.len(), 1);
        assert!(!c.mesh().unwrap().is_live(1));
        let mut history = forge_mesh::history::History::default();
        c.edit_mesh(|m| {
            history.apply(m, edit);
            true
        });
        assert_eq!(
            forge_mesh::promotion::validate(c.mesh().unwrap()).boundary_edges,
            0
        );
        c.edit_mesh(|m| history.undo(m));
        assert_eq!(
            forge_mesh::promotion::validate(c.mesh().unwrap()).boundary_edges,
            4
        );
    }

    #[test]
    fn hidden_faces_allow_picking_through_to_the_back() {
        let mut c = Canvas::new(None);
        c.rect = Rect::from_min_max(pos2(0., 0.), pos2(480., 480.));
        c.set_mesh(forge_mesh::test_meshes::quad_box(2.));
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        let ndc = DVec2::new(0.04, 0.02);
        let front = c.surface_hit(ndc, 1.).unwrap();
        let f = c.pick.as_ref().unwrap().faces[front.triangle as usize];
        c.edit_visibility(|m| {
            m.set_selected(f as usize, true);
            let e = selection::visibility(m, Kind::Faces, false).unwrap();
            forge_mesh::history::History::default().apply(m, e);
            true
        });
        let back = c.surface_hit(ndc, 1.).unwrap();
        assert!(back.t > front.t);
        assert_ne!(c.pick.as_ref().unwrap().faces[back.triangle as usize], f);
    }

    #[test]
    fn pole_markers_respect_silhouettes_and_visible_depth() {
        let mut c = Canvas::new(None);
        c.rect = Rect::from_min_max(pos2(0., 0.), pos2(480., 480.));
        c.set_mesh(forge_mesh::test_meshes::quad_box(2.));
        c.pick = Some(c.building.take().unwrap().recv().unwrap());
        c.brush.surface = Some(forge_field::density::Surface::build(c.mesh().unwrap()));
        for projection in [Projection::Perspective, Projection::Parallel] {
            c.camera.projection = projection;
            assert!(c.pole_visible(DVec3::new(1., 1., 2.)));
            assert!(!c.pole_visible(DVec3::new(0.2, 0.3, 0.)));
        }
        c.style.xray = true;
        assert!(c.pole_visible(DVec3::new(0.2, 0.3, 0.)));
    }

    // Parallel adapter initialization crashes the software graphics driver.
    // Serialize the offscreen device lifetimes.
    static OFFSCREEN: std::sync::Mutex<()> = std::sync::Mutex::new(());

    #[test]
    fn scan_pixels_and_statistics_survive_import_and_clear_on_replacement() {
        let _guard = OFFSCREEN.lock().unwrap();
        let instance = wgpu::Instance::default();
        let Ok(adapter) =
            pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
        else {
            eprintln!("No offscreen adapter available");
            return;
        };
        eprintln!("Scan test adapter: {}", adapter.get_info().name);
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).unwrap();
        let style = RenderStyle {
            show_axes: false,
            overlays: false,
            ..Default::default()
        };
        let dir = std::env::temp_dir().join(format!(
            "meshforge-scan-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        let xyz = dir.join("sample.xyz");
        let ply = dir.join("sample.ply");
        std::fs::write(&xyz, "10 -5 1\n11 0 2\n14 3 -4\n").unwrap();
        let cloud = forge_io::open(&xyz, 1.).unwrap().mesh;
        forge_io::write(&ply, forge_io::Format::Ply, &cloud, 1., None, None).unwrap();
        let reopened = forge_io::open(&ply, 1.).unwrap().mesh;
        std::fs::remove_dir_all(dir).unwrap();
        assert_eq!(cloud.positions(), reopened.positions());
        let mut scans = vec![cloud, reopened];
        if let Some(path) = std::env::var_os("MF_E57_SCAN") {
            let scan = forge_io::open(std::path::Path::new(&path), 1.)
                .unwrap()
                .mesh;
            assert!(scan.vertex_count() > 29000);
            scans.push(scan);
        }
        for mut scan in scans {
            let stats = forge_analyse::statistics::statistics(&scan);
            assert_eq!(stats.points, scan.vertex_count());
            assert_eq!((stats.faces, stats.shells, stats.volume), (0, 0, None));
            assert!(stats.size.iter().all(|&s| s > 0.));
            let mut canvas = Canvas::new(None);
            canvas.set_mesh(scan.clone());
            for full in [false, true] {
                let mut renderer = CanvasRenderer::new(&device, full);
                let mut image = |mesh: Option<&RawMesh>| {
                    renderer.set_mesh(&device, mesh);
                    renderer
                        .read_image(&device, &queue, &canvas.camera, &style, 256, 256)
                        .unwrap()
                };
                let empty = image(None);
                let shown = image(Some(&scan));
                let pixels = shown
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .zip(empty.as_chunks::<4>().0)
                    .filter(|(a, b)| a != b)
                    .count();
                eprintln!(
                    "full={full} samples={} size_mm={:?} visible_pixels={pixels}",
                    stats.points, stats.size
                );
                assert!(pixels >= stats.points.min(1000));
                scan.set_object_visible(0, false);
                assert!(image(Some(&scan)) == empty);
                scan.set_object_visible(0, true);
                assert!(image(Some(&scan)) == shown);
                let mut removed = forge_mesh::test_meshes::quad_box(2.);
                for f in 0..removed.face_count() {
                    removed.set_removed(f, true);
                }
                assert!(image(Some(&removed)) == empty);
                assert!(image(None) == empty);
            }
        }
    }

    #[test]
    fn hidden_faces_are_absent_from_gpu_pick_ids() {
        let _guard = OFFSCREEN.lock().unwrap();
        let instance = wgpu::Instance::default();
        let Ok(adapter) =
            pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
        else {
            eprintln!("No offscreen adapter available");
            return;
        };
        eprintln!("Pick test adapter: {}", adapter.get_info().name);
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).unwrap();
        let mut renderer = CanvasRenderer::new(&device, true);
        let mut mesh = forge_mesh::test_meshes::quad_box(2.);
        renderer.set_mesh(&device, Some(&mesh));
        let camera = Camera {
            distance: 6.,
            ..Default::default()
        };
        let ids = renderer.face_ids(&device, &queue, &camera, 64, 64).unwrap();
        let (pixel, &id) = ids.iter().enumerate().find(|(_, id)| **id != 0).unwrap();
        let faces = selection::triangle_faces(&mesh);
        let f = faces[id as usize - 1];
        mesh.set_selected(f as usize, true);
        let edit = selection::visibility(&mesh, Kind::Faces, false).unwrap();
        forge_mesh::history::History::default().apply(&mut mesh, edit);
        renderer.set_marks(&queue, &mesh, None, Default::default(), None);
        let after = renderer.face_ids(&device, &queue, &camera, 64, 64).unwrap();
        assert_ne!(after[pixel], id);
        assert!(after.iter().all(|&i| i == 0 || faces[i as usize - 1] != f));
    }

    #[test]
    fn solid_hatches_show_only_on_the_visible_surface() {
        let _guard = OFFSCREEN.lock().unwrap();
        let instance = wgpu::Instance::default();
        let Ok(adapter) =
            pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions::default()))
        else {
            eprintln!("No offscreen adapter available");
            return;
        };
        eprintln!("Hatch test adapter: {}", adapter.get_info().name);
        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).unwrap();
        let mut renderer = CanvasRenderer::new(&device, true);
        renderer.set_mesh(&device, Some(&forge_mesh::test_meshes::quad_box(2.)));
        let camera = Camera {
            distance: 6.,
            ..Default::default()
        };
        let style = RenderStyle {
            show_axes: false,
            mode: DrawMode::Solid,
            ..Default::default()
        };
        let mut render = |z: Option<f64>, along: f32| {
            let lines: Vec<_> = z
                .into_iter()
                .flat_map(|z| {
                    [-0.7, 0.7].map(|x| LineVertex {
                        position: rel(DVec3::new(x, 0.1, z), renderer.origin()),
                        color: [0., 1., 0., 1.],
                        along,
                        dashed: 0.,
                    })
                })
                .collect();
            renderer.set_hatches(&device, &lines);
            renderer
                .read_image(&device, &queue, &camera, &style, 96, 96)
                .unwrap()
        };
        let plain = render(None, 0.);
        assert!(plain == render(Some(0.), 0.), "rear hatches leaked through");
        assert!(plain != render(Some(2.), 0.), "front hatches were hidden");
        assert!(plain == render(None, 0.), "disabled hatches remained");
        assert!(plain == render(Some(0.), 0.05), "rear draft leaked through");
        assert!(
            plain != render(Some(1.98), 0.05),
            "shallow draft chord was hidden"
        );
    }

    #[test]
    fn density_brush_drag_commits_on_release_and_escape_discards_preview() {
        use egui::{Event, PointerButton, RawInput};
        use forge_mesh::history::History;
        let ctx = egui::Context::default();
        let mut canvas = Canvas::new(None);
        let screen = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        canvas.rect = screen;
        canvas.set_mesh(forge_mesh::test_meshes::quad_box(2.));
        canvas.toggle_brush();
        let history = History::default();
        let frame = |canvas: &mut Canvas, events| {
            canvas.prepare_brush(&history, Default::default(), &ctx);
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
        let end = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while canvas.pick.is_none() || canvas.brush.surface.is_none() {
            assert!(std::time::Instant::now() < end);
            frame(&mut canvas, vec![]);
        }
        let a = screen.center();
        let b = a + egui::vec2(24., 2.);
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        for cancel in [true, false] {
            frame(&mut canvas, vec![Event::PointerMoved(a), button(a, true)]);
            frame(&mut canvas, vec![Event::PointerMoved(b)]);
            assert!(canvas.brush.painting());
            assert!(canvas.brush.map().unwrap().iter().any(|&x| x > 0.5));
            assert!(canvas.brush.pending.is_none());
            if cancel {
                frame(
                    &mut canvas,
                    vec![Event::Key {
                        key: Key::Escape,
                        physical_key: None,
                        pressed: true,
                        repeat: false,
                        modifiers: Modifiers::NONE,
                    }],
                );
                assert!(canvas.brush.map().unwrap().iter().all(|&x| x == 0.5));
            }
            frame(&mut canvas, vec![button(b, false)]);
            assert!(!canvas.brush.painting());
            assert_eq!(canvas.brush.pending.is_none(), cancel);
        }
        assert!(canvas.brush.pending.take().unwrap().keeps_shape());
    }

    #[test]
    fn feature_overlay_closes_independently_and_rejects_stale_mesh_results() {
        use crate::features::Features;
        use crate::settings::FeatureSettings;
        use forge_mesh::test_meshes::quad_box;
        use std::time::{Duration, Instant};
        let mut canvas = Canvas::new(None);
        let mut tool = Features::default();
        tool.open = true;
        let ctx = egui::Context::default();
        let settings = FeatureSettings::default();
        let fault = ([DVec3::X, DVec3::Y], [1., 0., 0., 1.]);
        canvas.set_mesh(quad_box(2.));
        canvas.set_overlay(vec![fault]);
        tool.update(&mut canvas, 0, settings, &ctx);
        assert!(tool.pending());
        canvas.clear();
        let deadline = Instant::now() + Duration::from_secs(5);
        while tool.pending() {
            assert!(Instant::now() < deadline);
            tool.update(&mut canvas, 0, settings, &ctx);
            std::thread::yield_now();
        }
        assert!(canvas.feature_edges.is_empty());
        assert_eq!(tool.counts, [0; 3]);
        canvas.set_mesh(quad_box(3.));
        tool.update(&mut canvas, 0, settings, &ctx);
        while tool.pending() {
            assert!(Instant::now() < deadline);
            tool.update(&mut canvas, 0, settings, &ctx);
            std::thread::yield_now();
        }
        assert_eq!(tool.counts, [12, 0, 0]);
        assert_eq!(canvas.feature_edges.len(), 12);
        tool.update(&mut canvas, 0, settings, &ctx);
        assert!(!tool.pending());
        tool.open = false;
        tool.update(&mut canvas, 0, settings, &ctx);
        assert!(canvas.feature_edges.is_empty());
        assert_eq!(canvas.overlay, [fault]);
    }

    #[test]
    fn the_wheel_sorts_shift_ctrl_plain_and_pinch() {
        let wheel = |modifiers: Modifiers, y: f32| egui::Event::MouseWheel {
            unit: egui::MouseWheelUnit::Line,
            delta: egui::vec2(0.0, y),
            modifiers,
            phase: egui::TouchPhase::Move,
        };
        let w = wheel_from(
            &[
                wheel(Modifiers::SHIFT, 1.0),
                wheel(Modifiers::CTRL, -2.0),
                wheel(Modifiers::NONE, 3.0),
                egui::Event::Zoom(1.5),
                egui::Event::Zoom(2.0),
            ],
            600.0,
        );
        assert_eq!(w.shift, egui::vec2(0.0, LINE_POINTS));
        assert_eq!(w.ctrl, egui::vec2(0.0, -2.0 * LINE_POINTS));
        assert_eq!(w.pinch, 3.0);
    }

    #[test]
    fn pie_choice_follows_the_cursor_direction() {
        let c = pos2(100.0, 100.0);
        assert_eq!(pie_choice(c, pos2(105.0, 100.0)), None, "dead zone");
        assert_eq!(pie_choice(c, pos2(200.0, 100.0)), Some(0), "east: Right");
        assert_eq!(pie_choice(c, pos2(100.0, 0.0)), Some(2), "north: Top");
        assert_eq!(pie_choice(c, pos2(0.0, 100.0)), Some(4), "west: Left");
        assert_eq!(pie_choice(c, pos2(100.0, 200.0)), Some(6), "south: Bottom");
        assert_eq!(pie_choice(c, pos2(200.0, 200.0)), Some(7), "south-east");
    }

    #[test]
    fn pie_matches_blenders_layout() {
        let labels: Vec<_> = PIE.iter().map(|p| p.0).collect();
        assert_eq!(
            labels,
            [
                "Right",
                "Back",
                "Top",
                "Front",
                "Left",
                "Iso",
                "Bottom",
                "Zoom Extents"
            ]
        );
    }
}
