//! MeshForge — user settings | v1.0.0 | Thursday 31 December 2026
//!
//! Persistent user settings, stored as `settings.toml` in the config folder.
//! A missing or unreadable file falls back to defaults; saving never panics.
//! A setting missing from an older file takes its default.

use std::collections::BTreeMap;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::keys::Keymap;
use crate::panel_layout::PanelLayout;

/// File name inside the config folder.
const FILE: &str = "settings.toml";

/// Which side of the window the Operations Bar (its tabs, with
/// Operation Inputs below their panels) sits on.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PanelSide {
    /// Right side (default).
    #[default]
    Right,
    /// Left side.
    Left,
}

/// Default autosave interval in minutes.
pub const DEFAULT_AUTOSAVE_MINUTES: u32 = 5;

fn default_autosave() -> u32 {
    DEFAULT_AUTOSAVE_MINUTES
}

/// How the canvas draws meshes (the display switch on the bottom bar).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DisplayMode {
    /// Edges only.
    Wireframe,
    /// Shaded faces, no edges.
    Solid,
    /// Shaded faces with their edges (default).
    #[default]
    SolidEdges,
}

/// How solid faces are shaded.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Shading {
    /// One shade per face (default).
    #[default]
    Flat,
    /// Shades blended across faces.
    Smooth,
    /// A lit-sphere material.
    Matcap,
}

/// The unit typed values and readouts are shown in; stored values are
/// always millimetres.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Units {
    /// Millimetres (default).
    #[default]
    Mm,
    /// Centimetres.
    Cm,
    /// Metres.
    M,
    /// Inches.
    In,
}

impl Units {
    /// Every unit, in the order offered.
    pub const ALL: [Units; 4] = [Units::Mm, Units::Cm, Units::M, Units::In];

    /// The unit's symbol.
    pub fn symbol(self) -> &'static str {
        match self {
            Units::Mm => "mm",
            Units::Cm => "cm",
            Units::M => "m",
            Units::In => "in",
        }
    }

    /// Millimetres in one of this unit.
    pub fn mm(self) -> f64 {
        match self {
            Units::Mm => 1.0,
            Units::Cm => 10.0,
            Units::M => 1000.0,
            Units::In => 25.4,
        }
    }
}

/// The unit of a file that names none (STL, OBJ), chosen on opening and
/// exporting (production notes §2 item 16); the last choice is kept.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum FileUnits {
    /// Metres, as Blender works in.
    Blender,
    /// Millimetres, as printers work in (default).
    #[default]
    Print,
    /// A chosen unit.
    Custom(Units),
}

impl FileUnits {
    /// Millimetres per file unit.
    pub fn mm_per_unit(self) -> f64 {
        match self {
            FileUnits::Blender => 1000.0,
            FileUnits::Print => 1.0,
            FileUnits::Custom(u) => u.mm(),
        }
    }
}

fn one() -> f32 {
    1.0
}

fn yes() -> bool {
    true
}

/// User settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Settings {
    /// Operations Bar side.
    #[serde(default)]
    pub panel_side: PanelSide,
    /// Minutes between autosaves of unsaved work; 0 turns autosave off.
    #[serde(default = "default_autosave")]
    pub autosave_minutes: u32,
    /// The Operations Bar tab last open: 0 Inspect, 1 Clean & Repair,
    /// 2 Generate.
    #[serde(default)]
    pub panel_tab: u8,
    /// Whether that tab's panel is open.
    #[serde(default)]
    pub panel_open: bool,
    /// Each panel arrangement, once customised: the Select group's under
    /// "Select", each tab's own groups under the tab's name. Arrangements
    /// under names no longer used are ignored.
    #[serde(default)]
    pub panel_layouts: BTreeMap<String, PanelLayout>,
    /// The unit values are shown in.
    #[serde(default)]
    pub units: Units,
    /// View → Show Axes.
    #[serde(default = "yes")]
    pub show_axes: bool,
    /// View → Show Objects box.
    #[serde(default = "yes")]
    pub show_objects: bool,
    /// The display switch's mode.
    #[serde(default)]
    pub display: DisplayMode,
    /// The display switch's shading.
    #[serde(default)]
    pub shading: Shading,
    /// X-Ray on the display switch.
    #[serde(default)]
    pub xray: bool,
    /// The unit last chosen for files that name none.
    #[serde(default)]
    pub file_units: FileUnits,
    /// View → Show fault dots.
    #[serde(default = "yes")]
    pub show_fault_dots: bool,
    /// View → Show Statistics: the overlay in the canvas's corner.
    #[serde(default = "yes")]
    pub show_statistics: bool,
    /// The Inspect tool's values.
    #[serde(default)]
    pub inspect: InspectValues,
    /// Fuse's Weld Distance, in mm.
    #[serde(default = "default_weld")]
    pub weld_distance: f64,
    /// Fuse's Degenerate Distance, in mm: slivers thinner than this clear.
    #[serde(default = "default_degenerate")]
    pub degenerate_distance: f64,
    /// Fuse's Zip Distance, in mm: cracks narrower than this close.
    #[serde(default = "default_zip")]
    pub zip_distance: f64,
    /// Fuse's Max Hole Size, in mm: Fill's Select All takes holes up to it.
    #[serde(default = "default_max_hole")]
    pub max_hole_size: f64,
    /// Fuse's Fill: Faired (refined and blended into the surface) rather
    /// than Flat. Faired by default (Overwatch, Tuesday 3 November 2026).
    #[serde(default = "yes")]
    pub fill_faired: bool,
    /// Improve Triangles' Fold Distance, in mm: the furthest the surface
    /// moves to unfold a fold.
    #[serde(default = "default_fold")]
    pub fold_distance: f64,
    /// Improve Triangles' Needle Distance, in mm: a needle's short edge
    /// collapses only where the surface moves no further than this.
    #[serde(default = "default_needle")]
    pub needle_distance: f64,
    /// Make Planar Faces: Flatten rather than Split (the default).
    #[serde(default)]
    pub planar_flatten: bool,
    /// Make Planar Faces' Planar Distance, in mm: Flatten moves no point
    /// further than this.
    #[serde(default = "default_planar")]
    pub planar_distance: f64,
    /// The select tools' modes and Select Circle's diameter.
    #[serde(default)]
    pub select: SelectValues,
    /// Select by Condition's values (`forge_mesh::select_ops`).
    #[serde(default)]
    pub select_by_condition: SelectByConditionSettings,
    /// Detection controls only. Manual marks belong to the open mesh.
    #[serde(default)]
    pub features: FeatureSettings,
    /// Brush controls only, independent of the painted values.
    #[serde(default)]
    pub brush: BrushSettings,
    /// Initial influence reach for new paths, mm.
    #[serde(default = "default_path_reach")]
    pub path_reach: f64,
    /// Show direction hatches when Paths opens.
    #[serde(default)]
    pub direction_preview: bool,
    /// Show predicted field singularities while Paths is open.
    #[serde(default)]
    pub show_poles: bool,
    /// View → Vertex Group Weights: the active group's weights drawn.
    #[serde(default)]
    pub show_weights: bool,
    /// View → Zero Weights: which unweighted points show black.
    #[serde(default)]
    pub zero_weights: ZeroWeights,
    /// The Pivot Point (SD-MF-012): Median Point by default.
    #[serde(default)]
    pub pivot_point: crate::pivot::PivotPoint,
    /// Vertex groups: the weight Assign gives.
    #[serde(default = "one")]
    pub group_weight: f32,
    /// Hollow's Wall Thickness, in mm, once typed; until then it starts at
    /// the Minimum Wall or 2 mm, the larger.
    #[serde(default)]
    pub hollow_wall: Option<f64>,
    /// Voxel spacing in mm. Initially derived from the active object.
    #[serde(default)]
    pub voxel_size: Option<f64>,
    /// Hollow's Grid Size, in mm.
    #[serde(default = "default_hollow_grid")]
    pub hollow_grid: f64,
    /// Hollow's Drain Hole Diameter, mm (SD-MF-005).
    #[serde(default = "default_drain_diameter")]
    pub drain_diameter: f64,
    /// The printer's Minimum Drain Hole, mm (Edit → Preferences → Printer;
    /// 2.5 to start, Formlabs' Form 3 figure; Overwatch, Monday 23 November
    /// 2026): a smaller hole is refused.
    #[serde(default = "default_minimum_drain")]
    pub minimum_drain: f64,
    /// Hollow proposes two drain holes on each cavity.
    #[serde(default = "yes")]
    pub drain_propose: bool,
    /// The print direction for proposed holes, by number in
    /// `hollow::DIRECTIONS` (0: −Z).
    #[serde(default)]
    pub drain_direction: usize,
    /// Export Canvas Image's last choices (SD-MF-007).
    #[serde(default)]
    pub image: ImageValues,
    /// Smooth's and Denoise's values (M12).
    #[serde(default)]
    pub smooth: SmoothSettings,
    /// Unsharp Mask's values (Modify).
    #[serde(default)]
    pub unsharp: UnsharpSettings,
    /// Deform's values (Modify).
    #[serde(default)]
    pub deform: DeformSettings,
    /// Merge Detail's values (Modify).
    #[serde(default)]
    pub merge: MergeSettings,
    /// Project's values (M16).
    #[serde(default)]
    pub project: ProjectSettings,
    /// Decimate's values (M12).
    #[serde(default)]
    pub decimate: DecimateSettings,
    /// Align's values (M02).
    #[serde(default)]
    pub align: AlignSettings,
    /// Thicken Walls: the table's Meld, in mm.
    #[serde(default = "default_meld")]
    pub thicken_meld: f64,
    /// Thicken Walls: the row for points in no vertex group.
    #[serde(default)]
    pub thicken_ungrouped: ThickenRow,
    /// Thicken Shell: the thickness for points in no group taking part, mm;
    /// until typed, the Minimum Wall.
    #[serde(default)]
    pub shell_thickness: Option<f64>,
    /// Thicken Shell: the table's Meld, mm.
    #[serde(default = "default_meld")]
    pub shell_meld: f64,
    /// Thicken Shell: the copy goes In (against the normals) rather than
    /// Out.
    #[serde(default)]
    pub shell_in: bool,
    /// Remesh: the row for faces in no vertex group.
    #[serde(default)]
    pub remesh_ungrouped: crate::remesh::RemeshRow,
    /// Remesh: the Feature Angle, degrees; 0 is not set, and no crease is
    /// held (Overwatch, Thursday 12 November 2026).
    #[serde(default)]
    pub remesh_feature_angle: f64,
    /// Remesh: the Minimum Crease, mm; joined creases shorter in all are
    /// not held; 0 is not set, and every crease is held (Overwatch,
    /// Friday 13 November 2026).
    #[serde(default)]
    pub remesh_min_crease: f64,
    /// Remesh: the Shortest Edge for Tolerance and Count rows, mm; 0 is
    /// not set, and the area's median edge serves (Overwatch, Friday 13
    /// November 2026).
    #[serde(default)]
    pub remesh_shortest: f64,
    /// Remesh: the Longest Edge for Tolerance and Count rows, mm; 0 is not
    /// set, and there is no limit.
    #[serde(default)]
    pub remesh_longest: f64,
    /// Remesh: how a Tolerance is met, Worst or Average.
    #[serde(default)]
    pub remesh_measured: crate::remesh::Measured,
    /// Remesh: Tris, Quads or Mixed.
    #[serde(default)]
    pub remesh_output: crate::remesh::Output,
    /// Remesh: Mixed's Weighting, 0–100 (0 merges every triangle pair it
    /// can).
    #[serde(default)]
    pub remesh_weighting: f64,
    /// Remesh: the Variant seeding the quad field.
    #[serde(default)]
    pub remesh_variant: u64,
    /// The key bindings. Last, because it always holds entries and TOML wants
    /// a table's plain values emitted before any sub-table.
    #[serde(default)]
    pub keys: Keymap,
}

/// Blender's Zero Weights, as saved.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ZeroWeights {
    /// Every point coloured.
    #[default]
    None,
    /// Points with no weight in the active group black.
    Active,
    /// Points with no weight in any group black.
    All,
}

impl From<ZeroWeights> for forge_render::mesh::ZeroWeights {
    fn from(z: ZeroWeights) -> Self {
        match z {
            ZeroWeights::None => Self::None,
            ZeroWeights::Active => Self::Active,
            ZeroWeights::All => Self::All,
        }
    }
}

/// How a select tool's faces join the selection, as saved.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SelectMode {
    /// A new selection.
    #[default]
    Set,
    /// Added (+).
    Extend,
    /// Taken away (−).
    Subtract,
    /// Flipped.
    Difference,
    /// Only the overlap kept.
    Intersect,
}

impl SelectMode {
    /// As the selection takes it.
    pub fn mode(self) -> forge_mesh::selection::Mode {
        use forge_mesh::selection::Mode;
        match self {
            Self::Set => Mode::Set,
            Self::Extend => Mode::Extend,
            Self::Subtract => Mode::Subtract,
            Self::Difference => Mode::Difference,
            Self::Intersect => Mode::Intersect,
        }
    }

    /// From the selection's mode.
    pub fn from_mode(mode: forge_mesh::selection::Mode) -> Self {
        use forge_mesh::selection::Mode;
        match mode {
            Mode::Set => Self::Set,
            Mode::Extend => Self::Extend,
            Mode::Subtract => Self::Subtract,
            Mode::Difference => Self::Difference,
            Mode::Intersect => Self::Intersect,
        }
    }
}

/// The select tools' values, typed in Operation Inputs.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SelectValues {
    /// Select Box's mode.
    pub box_mode: SelectMode,
    /// Select Lasso's mode.
    pub lasso_mode: SelectMode,
    /// Select Circle's mode: Set, Extend or Subtract.
    pub circle_mode: SelectMode,
    /// Outline's mode, used by Select Inside.
    pub outline_mode: SelectMode,
    /// Select Circle's diameter, in screen pixels: Blender's default radius
    /// is 25.
    pub circle_diameter: f32,
}

impl Default for SelectValues {
    fn default() -> Self {
        Self {
            box_mode: SelectMode::Set,
            lasso_mode: SelectMode::Set,
            circle_mode: SelectMode::Set,
            outline_mode: SelectMode::Set,
            circle_diameter: 50.0,
        }
    }
}

fn default_weld() -> f64 {
    forge_repair::weld::DEFAULT_DISTANCE
}

fn default_degenerate() -> f64 {
    forge_repair::degenerate::DEFAULT_DISTANCE
}

fn default_zip() -> f64 {
    forge_repair::zip::DEFAULT_DISTANCE
}

fn default_max_hole() -> f64 {
    forge_repair::fill::DEFAULT_MAX_HOLE
}

fn default_fold() -> f64 {
    forge_repair::improve::DEFAULT_DISTANCE
}

fn default_needle() -> f64 {
    forge_repair::improve::DEFAULT_NEEDLE_DISTANCE
}

fn default_meld() -> f64 {
    crate::thicken::DEFAULT_MELD
}

/// A Thicken Walls row, as saved.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThickenRow {
    /// 0 Off, 1 Keep, 2 Thicken.
    pub role: u8,
    /// Its thickness, mm; until typed, the Minimum Wall.
    pub thickness: Option<f64>,
    /// Exactly rather than At Least.
    pub exactly: bool,
    /// 0 Centre, 1 Out, 2 In.
    pub justify: u8,
    /// Its own Meld, mm.
    pub meld: Option<f64>,
}

impl Default for ThickenRow {
    fn default() -> Self {
        // Every wall in no group thickened to the Minimum Wall.
        Self {
            role: 2,
            thickness: None,
            exactly: false,
            justify: 0,
            meld: None,
        }
    }
}

impl ThickenRow {
    /// As the tool takes it, a thickness not yet typed being `min_wall`.
    pub fn row(self, min_wall: f64) -> forge_rebuild::thicken::Row {
        use forge_rebuild::thicken::{Justify, Role, Row, Rule};
        Row {
            role: [Role::Off, Role::Keep, Role::Thicken][usize::from(self.role.min(2))],
            thickness: self.thickness.unwrap_or(min_wall),
            rule: if self.exactly {
                Rule::Exactly
            } else {
                Rule::AtLeast
            },
            justify: [Justify::Centre, Justify::Out, Justify::In][usize::from(self.justify.min(2))],
            meld: self.meld,
        }
    }

    /// From the tool's row.
    pub fn from_row(row: forge_rebuild::thicken::Row) -> Self {
        use forge_rebuild::thicken::{Justify, Role, Rule};
        Self {
            role: match row.role {
                Role::Off => 0,
                Role::Keep => 1,
                Role::Thicken => 2,
            },
            thickness: Some(row.thickness),
            exactly: row.rule == Rule::Exactly,
            justify: match row.justify {
                Justify::Centre => 0,
                Justify::Out => 1,
                Justify::In => 2,
            },
            meld: row.meld,
        }
    }
}

/// Align's choices (`forge_mesh::align`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct AlignSettings {
    /// 0 Face To Plane, 1 Principal Axes, 2 Axes Only.
    pub way: u8,
    /// Face To Plane's direction, by number in [`AlignSettings::DIRECTIONS`]
    /// (0: down −Z).
    pub direction: u8,
    /// 0 none, 1 Centre At Origin, 2 On The Plate.
    pub place: u8,
}

impl Default for AlignSettings {
    fn default() -> Self {
        Self {
            way: 0,
            direction: 0,
            place: 2,
        }
    }
}

impl AlignSettings {
    /// Face To Plane's directions: names and unit vectors.
    pub const DIRECTIONS: [(&str, [f64; 3]); 6] = [
        ("−Z", [0.0, 0.0, -1.0]),
        ("+Z", [0.0, 0.0, 1.0]),
        ("−X", [-1.0, 0.0, 0.0]),
        ("+X", [1.0, 0.0, 0.0]),
        ("−Y", [0.0, -1.0, 0.0]),
        ("+Y", [0.0, 1.0, 0.0]),
    ];

    /// As the library takes them.
    pub fn values(self) -> (forge_mesh::align::Turn, forge_mesh::align::Place) {
        use forge_mesh::align::{Place, Turn};
        let turn = match self.way {
            1 => Turn::PrincipalAxes,
            2 => Turn::None,
            _ => Turn::FaceTo(Self::DIRECTIONS[usize::from(self.direction.min(5))].1),
        };
        let place = match self.place {
            1 => Place::CentreAtOrigin,
            2 => Place::OnThePlate,
            _ => Place::None,
        };
        (turn, place)
    }
}

/// Select by Condition's trait (Blender's Select All by Trait).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Condition {
    /// Sharp edges, by the angle their faces meet at.
    #[default]
    Sharp,
    /// Edges shorter or longer than a length.
    EdgeLength,
    /// Open border edges.
    Borders,
    /// Faces that cross another.
    SelfIntersecting,
}

fn default_path_reach() -> f64 {
    5.
}

/// Canvas density brush. Size is the full footprint in millimetres.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BrushSettings {
    /// Diameter, mm.
    pub diameter: f64,
    /// Influence in percent.
    pub strength: f64,
}
impl Default for BrushSettings {
    fn default() -> Self {
        Self {
            diameter: 10.,
            strength: 50.,
        }
    }
}

/// Whole-object feature preview controls.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FeatureSettings {
    /// Detect interior folds at this angle or above. Zero disables it.
    pub angle: f64,
    /// Include transitions between vertex groups.
    pub keep_groups: bool,
    /// Minimum angle for group transitions.
    pub smooth_groups: f64,
}
impl Default for FeatureSettings {
    fn default() -> Self {
        Self {
            angle: 30.,
            keep_groups: false,
            smooth_groups: 0.,
        }
    }
}

/// Select by Condition's values.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SelectByConditionSettings {
    /// Which trait to select by.
    pub condition: Condition,
    /// Sharp Edges: the angle in degrees.
    pub angle: f64,
    /// Edge Length: longer than, else shorter than.
    pub longer: bool,
    /// Edge Length: the length in mm.
    pub length: f64,
}

impl Default for SelectByConditionSettings {
    fn default() -> Self {
        Self {
            condition: Condition::Sharp,
            angle: 30.0,
            longer: false,
            length: 1.0,
        }
    }
}

/// Decimate's values (`forge_remesh::decimate`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DecimateSettings {
    /// The target as a count of triangles, else as a percentage.
    pub by_count: bool,
    /// The target as a percentage of the triangles in scope.
    pub percent: f64,
    /// The target as a count of triangles.
    pub count: usize,
    /// Edges sharper than this, degrees, are held.
    pub feature_angle: f64,
    /// Open edges are held.
    pub keep_boundary: bool,
}

impl Default for DecimateSettings {
    fn default() -> Self {
        Self {
            by_count: false,
            percent: 50.0,
            count: 10_000,
            feature_angle: 30.0,
            keep_boundary: true,
        }
    }
}

/// Project's values (`forge_geom::project`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct ProjectSettings {
    /// Along the point's normal, else the nearest surface point.
    pub along_normal: bool,
    /// Points further than this stay put, mm; 0 for no limit.
    pub max_distance: f64,
    /// Left this far off the surface, mm.
    pub offset: f64,
}

impl ProjectSettings {
    /// As the library takes them.
    pub fn values(self) -> forge_geom::project::Values {
        use forge_geom::project::{Mode, Values};
        Values {
            mode: if self.along_normal {
                Mode::AlongNormal
            } else {
                Mode::Nearest
            },
            max_distance: self.max_distance,
            offset: self.offset,
        }
    }
}

/// Smooth's and Denoise's values, MeshLab's to start (`forge_remesh::smooth`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SmoothSettings {
    /// 0 Laplacian, 1 Taubin, 2 HC.
    pub method: u8,
    /// Laplacian: cotangent weights.
    pub cotangent: bool,
    /// Laplacian's steps.
    pub laplacian_steps: usize,
    /// Taubin's λ, μ and steps.
    pub lambda: f64,
    /// See `lambda`.
    pub mu: f64,
    /// See `lambda`.
    pub taubin_steps: usize,
    /// HC's β and steps.
    pub beta: f64,
    /// See `beta`.
    pub hc_steps: usize,
    /// Open-boundary points stay put (Smooth and Denoise).
    pub keep_boundary: bool,
    /// Denoise's Feature Angle, degrees.
    pub feature_angle: f64,
    /// Denoise's rounds.
    pub rounds: usize,
    /// Denoise's normal steps a round.
    pub normal_steps: usize,
    /// Denoise's fitting steps a round.
    pub fit_steps: usize,
}

impl Default for SmoothSettings {
    fn default() -> Self {
        let d = forge_remesh::smooth::DenoiseValues::default();
        Self {
            method: 1,
            cotangent: true,
            laplacian_steps: 3,
            lambda: 0.5,
            mu: -0.53,
            taubin_steps: 10,
            beta: 0.5,
            hc_steps: 1,
            keep_boundary: true,
            feature_angle: d.feature_angle,
            rounds: d.rounds,
            normal_steps: d.normal_steps,
            fit_steps: d.fit_steps,
        }
    }
}

impl SmoothSettings {
    /// Smooth's values as the library takes them.
    pub fn smooth(self) -> forge_remesh::smooth::SmoothValues {
        use forge_remesh::smooth::{Method, SmoothValues};
        let (method, steps) = match self.method {
            0 => (
                Method::Laplacian {
                    cotangent: self.cotangent,
                },
                self.laplacian_steps,
            ),
            2 => (Method::Hc { beta: self.beta }, self.hc_steps),
            _ => (
                Method::Taubin {
                    lambda: self.lambda,
                    mu: self.mu,
                },
                self.taubin_steps,
            ),
        };
        SmoothValues {
            method,
            steps,
            keep_boundary: self.keep_boundary,
        }
    }

    /// Denoise's values as the library takes them.
    pub fn denoise(self) -> forge_remesh::smooth::DenoiseValues {
        forge_remesh::smooth::DenoiseValues {
            feature_angle: self.feature_angle,
            rounds: self.rounds,
            normal_steps: self.normal_steps,
            fit_steps: self.fit_steps,
            keep_boundary: self.keep_boundary,
        }
    }
}

/// Unsharp Mask's values (Modify; `forge_modify::unsharp_mask`): the implicit
/// smoothing step size and the enhancement amount. `amount > 0` sharpens;
/// `amount = 0` is a no-op; `amount = −1` returns the smoothed surface.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct UnsharpSettings {
    /// Smoothing step size `t` (larger smooths more).
    pub smoothing: f64,
    /// Enhancement amount `λ`.
    pub amount: f64,
}

impl Default for UnsharpSettings {
    fn default() -> Self {
        Self {
            smoothing: 0.5,
            amount: 1.0,
        }
    }
}

/// Deform's values (Modify; `forge_modify::arap` / `laplacian_edit`): the
/// solver, how hard constraints pull, ARAP's local/global rounds, and the
/// Move/Rotate/Scale applied to the handle group to reach its targets.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DeformSettings {
    /// 0 ARAP, 1 Laplacian Edit.
    pub method: u8,
    /// Constraint pull weight (larger holds handles and anchors tighter).
    pub weight: f64,
    /// ARAP local/global rounds.
    pub iterations: usize,
    /// Handle translation, mm.
    pub translate: [f64; 3],
    /// Handle rotation, degrees.
    pub rotate: [f64; 3],
    /// Handle scale.
    pub scale: [f64; 3],
}

impl Default for DeformSettings {
    fn default() -> Self {
        Self {
            method: 0,
            weight: 1000.0,
            iterations: 3,
            translate: [0.0; 3],
            rotate: [0.0; 3],
            scale: [1.0; 3],
        }
    }
}

/// Merge Detail's values (Modify; `forge_modify::poisson_merge` /
/// `transfer_detail`): the solver and how firmly the boundary/anchors are held.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MergeSettings {
    /// 0 Poisson Merge, 1 Detail Transfer.
    pub method: u8,
    /// Boundary/anchor hold weight (large pins the seam tightly).
    pub weight: f64,
}

impl Default for MergeSettings {
    fn default() -> Self {
        Self {
            method: 0,
            weight: 100000.0,
        }
    }
}

/// Export Canvas Image's choices (notes §4.17).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImageValues {
    /// 0 Canvas size, 1 2×, 2 4×, 3 Custom.
    pub size: u8,
    /// Custom width and height, px.
    pub width: u32,
    /// See `width`.
    pub height: u32,
    /// 0 As on canvas, 1 White, 2 Transparent (PNG only).
    pub background: u8,
    /// The selection, hover and fault lines drawn (off by default).
    pub overlays: bool,
    /// JPG quality, 1 to 100.
    pub quality: u8,
}

impl Default for ImageValues {
    fn default() -> Self {
        Self {
            size: 0,
            width: 1920,
            height: 1080,
            background: 0,
            overlays: false,
            quality: forge_render::export::DEFAULT_QUALITY,
        }
    }
}

impl ImageValues {
    /// The size as the export takes it.
    pub fn size(self) -> forge_render::export::Size {
        use forge_render::export::Size;
        match self.size {
            1 => Size::Double,
            2 => Size::Quadruple,
            3 => Size::Custom(self.width, self.height),
            _ => Size::Canvas,
        }
    }

    /// The background as the export takes it; Transparent only for PNG.
    pub fn background(self, jpg: bool) -> forge_render::export::Background {
        use forge_render::export::Background;
        match self.background {
            1 => Background::White,
            2 if !jpg => Background::Transparent,
            _ => Background::AsCanvas,
        }
    }
}

fn default_drain_diameter() -> f64 {
    3.0
}

fn default_minimum_drain() -> f64 {
    2.5
}

fn default_hollow_grid() -> f64 {
    0.2
}

fn default_planar() -> f64 {
    forge_repair::planar::DEFAULT_DISTANCE
}

/// The Inspect tool's values, typed in Operation Inputs.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct InspectValues {
    /// Small Components: a shell under this percentage of the total area.
    pub small_percent: f64,
    /// Needle Triangles: longest edge over shortest above this.
    pub needle_ratio: f64,
    /// Non-Flat Faces: bent more than this, in degrees.
    pub non_flat_degrees: f64,
    /// The printer's Minimum Wall, in mm (Edit → Preferences → Printer):
    /// Thin Faces marks walls thinner than this, and Hollow warns of a
    /// wall below it. **0 is not set**, and Thin Faces is off: there is no
    /// default, as only the user knows the printer (Overwatch, Thursday
    /// 12 November 2026). A new name, so the old saved default (1 mm,
    /// `min_thickness`) is not carried over.
    pub minimum_wall: f64,
    /// Surface Check's Lock Distance, mm: surfaces closer than this are
    /// looked at. Starts at 0.001, raised to look further (Overwatch,
    /// Thursday 12 November 2026).
    pub lock_distance: f64,
}

impl Default for InspectValues {
    fn default() -> Self {
        let v = forge_repair::inspect::Values::default();
        Self {
            small_percent: v.small_percent,
            needle_ratio: v.needle_ratio,
            non_flat_degrees: v.non_flat_degrees,
            minimum_wall: 0.0,
            lock_distance: 0.001,
        }
    }
}

impl InspectValues {
    /// The Minimum Wall, if set.
    pub fn wall(self) -> Option<f64> {
        (self.minimum_wall > 0.0).then_some(self.minimum_wall)
    }

    /// As the checks take them.
    pub fn values(self) -> forge_repair::inspect::Values {
        forge_repair::inspect::Values {
            small_percent: self.small_percent,
            needle_ratio: self.needle_ratio,
            non_flat_degrees: self.non_flat_degrees,
            min_thickness: self.minimum_wall,
        }
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            panel_side: PanelSide::default(),
            autosave_minutes: DEFAULT_AUTOSAVE_MINUTES,
            panel_tab: 0,
            panel_open: false,
            panel_layouts: BTreeMap::new(),
            units: Units::default(),
            show_axes: true,
            show_objects: true,
            display: DisplayMode::default(),
            shading: Shading::default(),
            xray: false,
            file_units: FileUnits::default(),
            show_fault_dots: true,
            show_statistics: true,
            inspect: InspectValues::default(),
            weld_distance: default_weld(),
            degenerate_distance: default_degenerate(),
            zip_distance: default_zip(),
            max_hole_size: default_max_hole(),
            fill_faired: true,
            fold_distance: default_fold(),
            needle_distance: default_needle(),
            planar_flatten: false,
            planar_distance: default_planar(),
            select: SelectValues::default(),
            show_weights: false,
            zero_weights: ZeroWeights::None,
            pivot_point: crate::pivot::PivotPoint::MedianPoint,
            group_weight: 1.0,
            hollow_wall: None,
            voxel_size: None,
            hollow_grid: default_hollow_grid(),
            drain_diameter: default_drain_diameter(),
            minimum_drain: default_minimum_drain(),
            drain_propose: true,
            drain_direction: 0,
            image: ImageValues::default(),
            smooth: SmoothSettings::default(),
            unsharp: UnsharpSettings::default(),
            deform: DeformSettings::default(),
            merge: MergeSettings::default(),
            project: ProjectSettings::default(),
            decimate: DecimateSettings::default(),
            align: AlignSettings::default(),
            select_by_condition: SelectByConditionSettings::default(),
            path_reach: default_path_reach(),
            direction_preview: false,
            show_poles: false,
            brush: BrushSettings::default(),
            features: FeatureSettings::default(),
            thicken_meld: default_meld(),
            thicken_ungrouped: ThickenRow::default(),
            shell_thickness: None,
            shell_meld: default_meld(),
            shell_in: false,
            remesh_ungrouped: crate::remesh::RemeshRow::default(),
            remesh_feature_angle: 0.0,
            remesh_min_crease: 0.0,
            remesh_shortest: 0.0,
            remesh_longest: 0.0,
            remesh_measured: crate::remesh::Measured::Worst,
            remesh_output: crate::remesh::Output::Tris,
            remesh_weighting: 0.0,
            remesh_variant: 0,
            keys: Keymap::default(),
        }
    }
}

impl Settings {
    /// Loads settings from `config_dir`, or defaults if absent or invalid.
    pub fn load(config_dir: &Path) -> Self {
        std::fs::read_to_string(config_dir.join(FILE))
            .ok()
            .and_then(|text| toml::from_str(&text).ok())
            .unwrap_or_default()
    }

    /// Saves settings to `config_dir`. Failures are logged, not fatal.
    pub fn save(&self, config_dir: &Path) {
        let result = toml::to_string(self)
            .map_err(|e| e.to_string())
            .and_then(|text| {
                std::fs::write(config_dir.join(FILE), text).map_err(|e| e.to_string())
            });
        if let Err(e) = result {
            log::warn!("could not save settings: {e}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_and_defaults() {
        let dir = std::env::temp_dir().join(format!("meshforge-settings-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert_eq!(Settings::load(&dir), Settings::default());
        let s = Settings {
            panel_side: PanelSide::Left,
            autosave_minutes: 2,
            panel_tab: 2,
            panel_open: true,
            panel_layouts: BTreeMap::from([(
                "Select".to_owned(),
                PanelLayout::from_defaults(&[("Select", &["Undo", "Redo"])]),
            )]),
            units: Units::In,
            show_axes: false,
            show_objects: false,
            display: DisplayMode::Wireframe,
            shading: Shading::Matcap,
            xray: true,
            file_units: FileUnits::Custom(Units::In),
            show_fault_dots: false,
            show_statistics: false,
            inspect: InspectValues {
                small_percent: 2.5,
                needle_ratio: 30.0,
                non_flat_degrees: 0.5,
                minimum_wall: 0.8,
                lock_distance: 0.02,
            },
            weld_distance: 0.01,
            degenerate_distance: 0.0005,
            zip_distance: 0.02,
            max_hole_size: 0.25,
            fill_faired: false,
            fold_distance: 0.02,
            needle_distance: 0.005,
            planar_flatten: true,
            planar_distance: 0.02,
            select: SelectValues {
                box_mode: SelectMode::Intersect,
                lasso_mode: SelectMode::Difference,
                circle_mode: SelectMode::Subtract,
                outline_mode: SelectMode::Extend,
                circle_diameter: 80.0,
            },
            show_weights: true,
            zero_weights: ZeroWeights::Active,
            pivot_point: crate::pivot::PivotPoint::ActiveElement,
            group_weight: 0.5,
            hollow_wall: Some(1.5),
            voxel_size: Some(0.75),
            hollow_grid: 0.25,
            drain_diameter: 4.0,
            minimum_drain: 2.0,
            drain_propose: false,
            drain_direction: 3,
            image: ImageValues::default(),
            smooth: SmoothSettings::default(),
            unsharp: UnsharpSettings::default(),
            deform: DeformSettings::default(),
            merge: MergeSettings::default(),
            project: ProjectSettings::default(),
            decimate: DecimateSettings::default(),
            align: AlignSettings::default(),
            select_by_condition: SelectByConditionSettings::default(),
            path_reach: 8.,
            direction_preview: true,
            show_poles: true,
            brush: BrushSettings {
                diameter: 4.,
                strength: 80.,
            },
            features: FeatureSettings {
                angle: 41.,
                keep_groups: true,
                smooth_groups: 17.,
            },
            thicken_meld: 3.0,
            thicken_ungrouped: ThickenRow {
                role: 1,
                thickness: Some(0.9),
                exactly: true,
                justify: 2,
                meld: Some(1.0),
            },
            shell_thickness: Some(2.5),
            shell_meld: 1.5,
            shell_in: true,
            remesh_ungrouped: crate::remesh::RemeshRow {
                setting: crate::remesh::Setting::Count,
                length: 0.3,
                tolerance: 0.02,
                count: 40_000,
            },
            remesh_feature_angle: 30.0,
            remesh_min_crease: 0.4,
            remesh_shortest: 0.05,
            remesh_longest: 2.0,
            remesh_measured: crate::remesh::Measured::Average,
            remesh_output: crate::remesh::Output::Mixed,
            remesh_weighting: 25.0,
            remesh_variant: 3,
            keys: {
                let mut m = Keymap::default();
                m.set(crate::keys::PANEL, Some(crate::keys::TapKey::RightAlt));
                m
            },
        };
        s.save(&dir);
        assert_eq!(Settings::load(&dir), s);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn missing_keys_take_their_defaults() {
        let s: Settings = toml::from_str("panel_side = \"left\"\n").unwrap();
        assert_eq!(
            s,
            Settings {
                panel_side: PanelSide::Left,
                ..Settings::default()
            }
        );
    }

    #[test]
    fn minimum_wall_has_no_default() {
        // The old saved default is dropped: Thin Faces stays off until the
        // user types the printer's Minimum Wall.
        let s: Settings = toml::from_str("[inspect]\nmin_thickness = 1.0\n").unwrap();
        assert_eq!(s.inspect.wall(), None);
        assert_eq!(s.inspect.values().min_thickness, 0.0);
        let s: Settings = toml::from_str("[inspect]\nminimum_wall = 0.4\n").unwrap();
        assert_eq!(s.inspect.wall(), Some(0.4));
    }

    #[test]
    fn an_unreadable_file_gives_defaults() {
        let dir =
            std::env::temp_dir().join(format!("meshforge-settings-bad-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join(FILE), "panel_side = [not toml").unwrap();
        assert_eq!(Settings::load(&dir), Settings::default());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
