//! MeshForge — commands and where they appear | v1.0.0 | Thursday 31 December 2026
//!
//! Every tool is named once here, in the catalog of the Operations Bar's
//! tabs. The tabs divide the work by procedure: **Inspect & Repair** and
//! **Generate** (Overwatch, Tuesday 10 November 2026: Inspect and Clean &
//! Repair joined, Inspect its top line, the quality maps beside it). Each tab's panel holds the tab's
//! own groups, then, pinned at its foot above Operation Inputs, the
//! [`SELECT`] group, one arrangement shared by every tab (the same day:
//! each panel opens on its own work). The tab's groups keep their
//! default order (the user may rearrange them; see `panel_layout.rs`). Where
//! a tool appears is only a matter of these lists.
//!
//! Panel layouts are numbered: layout 0 is the Select group, layout `t + 1`
//! is tab `t`'s own groups.
//!
//! A tool that works is backed by a [`Command`] ([`command`]); every other
//! tool is shown greyed, with the hover text "not available yet", until its
//! milestone builds it. The tools and their tabs follow the production notes
//! (§4.19).

use std::sync::LazyLock;

use crate::panel_layout::DefaultGroup;
use crate::select::SelectTool;

/// One tool button: short label (shown when it has no icon) and full name.
pub struct ToolSlot {
    /// Up to three characters.
    pub short: &'static str,
    /// The tool's name, as in the production notes.
    pub name: &'static str,
}

/// Shorthand constructor for the static tool tables.
const fn tool(short: &'static str, name: &'static str) -> ToolSlot {
    ToolSlot { short, name }
}

/// A titled group of tool buttons.
pub struct ToolGroup {
    /// Group title.
    pub title: &'static str,
    /// Tools, in default order.
    pub tools: &'static [ToolSlot],
}

/// One Operations Bar tab and its panel's default groups.
pub struct Tab {
    /// Tab label.
    pub name: &'static str,
    /// Default groups, in order, after the Select group.
    pub groups: &'static [ToolGroup],
}

/// The Select group, at the top of every tab's panel.
pub const SELECT: ToolGroup = ToolGroup {
    title: "Select",
    // The order of `UI_STANDARD.md` §3.2 (SD-MF-013), Outline kept after
    // Select Circle.
    tools: &[
        tool("Tw", "Tweak"),
        tool("SV", "Select Vertices"),
        tool("SE", "Select Edges"),
        tool("SF", "Select Faces"),
        tool("SBx", "Select Box"),
        tool("SLa", "Select Lasso"),
        tool("SCi", "Select Circle"),
        tool("Out", "Outline"),
        tool("All", "Select All"),
        tool("Non", "Select None"),
        tool("Inv", "Invert"),
        tool("SC", "Select Connected"),
        tool("Gr", "Grow"),
        tool("Sk", "Shrink"),
        tool("LS", "Loop Select"),
        tool("RS", "Ring Select"),
        tool("SbC", "Select by Condition"),
        tool("Hi", "Hide"),
        tool("Sh", "Show"),
        tool("VG", "Vertex Groups"),
        tool("Un", "Undo"),
        tool("Re", "Redo"),
    ],
};

/// Name of the Select group's layout in the settings.
pub const SELECT_LAYOUT: &str = "Select";

/// The Vertex Groups tab's name: its panel is the vertex group window
/// (`vgroups.rs`), not tool groups (SD-MF-014).
pub const VERTEX_GROUPS: &str = "Vertex Groups";

/// The Operations Bar's tabs, in the order of the work.
pub const TABS: &[Tab] = &[
    Tab {
        name: "Inspect & Repair",
        groups: &[
            ToolGroup {
                title: "Inspect",
                // The maps are quality checks too (Overwatch, Tuesday 10
                // November 2026): they look and change nothing.
                tools: &[
                    tool("In", "Inspect"),
                    tool("SuC", "Surface Check"),
                    tool("Cv", "Curvature Map"),
                    tool("TQ", "Triangle Quality"),
                ],
            },
            ToolGroup {
                title: "Repair",
                tools: &[
                    tool("Fu", "Fuse"),
                    tool("EF", "Erase and Fill"),
                    tool("Br", "Bridge"),
                    tool("Mi", "Mirror"),
                    tool("MF", "Merge Flat"),
                    tool("MPF", "Make Planar Faces"),
                    tool("SNP", "Split Non-Planar Faces"),
                ],
            },
            ToolGroup {
                title: "Clean",
                tools: &[
                    tool("Del", "Delete"),
                    tool("PC", "Plane Cut"),
                    tool("SS", "Separate Shells"),
                    tool("SpS", "Separate Selection"),
                    tool("RSC", "Remove Small Components"),
                ],
            },
            ToolGroup {
                title: "Edit",
                tools: &[
                    tool("Mg", "Merge"),
                    tool("MkF", "Make Face"),
                    tool("Di", "Dissolve"),
                    tool("DE", "Divide Edges"),
                ],
            },
            ToolGroup {
                title: "Object",
                tools: &[
                    tool("Tr", "Transform"),
                    tool("Al", "Align"),
                    tool("Cb", "Combine"),
                    tool("Du", "Duplicate"),
                    tool("SO", "Set Origin"),
                    tool("Cu", "3D Cursor"),
                ],
            },
            ToolGroup {
                title: "Smooth",
                tools: &[tool("Sm", "Smooth"), tool("Dn", "Denoise")],
            },
            ToolGroup {
                title: "Measure",
                tools: &[
                    tool("Me", "Measure"),
                    tool("Se", "Section"),
                    tool("Th", "Thickness"),
                    tool("Cp", "Compare"),
                ],
            },
        ],
    },
    Tab {
        name: "Generate",
        groups: &[
            ToolGroup {
                title: "Points",
                tools: &[
                    tool("EN", "Estimate Normals"),
                    tool("RO", "Remove Outliers"),
                    tool("SP", "Simplify Points"),
                ],
            },
            // Remesh and what serves it (Overwatch, Thursday 12 November
            // 2026): it takes in Triangle Remesh, Decimate and Quad
            // Remesh; Brush was Density Paint, Paths Flow and Loop Guide.
            ToolGroup {
                title: "Create",
                tools: &[
                    tool("Rm", "Remesh"),
                    tool("QR", "Quad Remesh"),
                    tool("Dc", "Decimate"),
                    tool("Br", "Brush"),
                    tool("Pa", "Paths"),
                    tool("MP", "Move Poles"),
                    tool("Fe", "Features"),
                    tool("Sd", "Subdivide"),
                    tool("T2Q", "Triangles to Quads"),
                    tool("IT", "Improve Triangles"),
                    tool("Pj", "Project"),
                ],
            },
            ToolGroup {
                title: "Rebuild",
                tools: &[
                    tool("Vx", "Voxel"),
                    tool("AW", "Alpha Wrap"),
                    tool("SPo", "Screened Poisson"),
                    tool("Ho", "Hollow"),
                    tool("TS", "Thicken Shell"),
                    tool("TW", "Thicken Walls"),
                ],
            },
            ToolGroup {
                title: "Surface",
                tools: &[
                    tool("DQ", "Draw Quads"),
                    tool("GS", "Grid Strokes"),
                    tool("Co", "Contours"),
                    tool("SfS", "Strip from Stroke"),
                    tool("PF", "Patch Fill"),
                    tool("IL", "Insert Loop"),
                    tool("RoS", "Relax on Surface"),
                    tool("RE", "Rotate Edge"),
                    tool("SL", "Slide Loop"),
                    tool("PM", "Pole Move"),
                ],
            },
        ],
    },
    // The modify engine's tools (forge-modify): reshape a surface while
    // keeping its detail. Unsharp Mask is the first; ARAP, Laplacian Edit and
    // Poisson Merge follow as their interaction models are built.
    Tab {
        name: "Modify",
        groups: &[
            ToolGroup {
                title: "Deform",
                tools: &[tool("UM", "Unsharp Mask"), tool("Df", "Deform")],
            },
            // Gradient-domain blends: graft one part's shape/detail onto
            // another along a held boundary.
            ToolGroup {
                title: "Blend",
                tools: &[tool("MD", "Merge Detail")],
            },
        ],
    },
    // The vertex group window (SD-MF-014): no tool groups.
    Tab {
        name: VERTEX_GROUPS,
        groups: &[],
    },
];

/// What a working button does.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// Left drag orbits.
    Orbit,
    /// Left drag pans.
    Pan,
    /// Left drag zooms.
    Zoom,
    /// Runs the Inspector's checks and shows their values.
    Inspect,
    /// Opens or closes Surface Check's values.
    SurfaceCheck,
    /// Opens or closes the Curvature map (M08): mean or Gaussian.
    CurvatureMap,
    /// Opens or closes the triangle-quality map (M08).
    TriangleQuality,
    /// Opens or closes Remesh's table.
    Remesh,
    /// Opens or closes Fuse's step box.
    Fuse,
    /// Opens or closes the step box on Remove Small Components.
    RemoveSmall,
    /// Open the planar repair controls.
    MakePlanar,
    /// Split bent faces without changing the saved planar mode.
    SplitNonPlanar,
    /// Open the fold and needle repair controls.
    ImproveTriangles,
    /// Select mode: what the select tools pick. Turns Tweak on when no
    /// select tool is.
    SelectKind(forge_mesh::selection::Kind),
    /// Turns a select tool on or off.
    Select(SelectTool),
    /// Selects everything.
    SelectAll,
    /// Deselects everything.
    SelectNone,
    /// Inverts the selection.
    Invert,
    /// Grows the selection by one ring (`forge_mesh::select_ops`).
    Grow,
    /// Shrinks the selection by one ring (`forge_mesh::select_ops`).
    Shrink,
    /// Selects everything joined to the selection (`forge_mesh::select_ops`).
    SelectConnected,
    /// Opens Select by Condition's Operation Inputs.
    SelectByCondition,
    /// Opens the Vertex Groups tab.
    Groups,
    /// Thin an unmeshed scan by cell size.
    SimplifyPoints,
    /// Filter isolated point samples by radius.
    RemoveOutliers,
    /// Fit and consistently orient point-cloud normals.
    EstimateNormals,
    /// Reconstruct an oriented scan.
    ScreenedPoisson,
    /// Opens the Voxel rebuild controls.
    Voxel,
    /// Wrap the active mesh from outside.
    AlphaWrap,
    /// Opens or closes Hollow's values in Operation Inputs.
    Hollow,
    /// Opens or closes Thicken Walls' table in Operation Inputs.
    ThickenWalls,
    /// Opens or closes Thicken Shell's table in Operation Inputs.
    ThickenShell,
    /// Opens or closes the Thickness map's values (SD-MF-008).
    Thickness,
    /// Opens or closes Measure (M08): point-to-point distance.
    Measure,
    /// Opens or closes Section (M08): the cross-section at a plane.
    Section,
    /// Opens or closes Compare (M08): deviation from a reference object.
    Compare,
    /// Opens or closes Smooth's values (M12).
    Smooth,
    /// Opens or closes Unsharp Mask's values (Modify; forge-modify).
    UnsharpMask,
    /// Opens or closes Deform's values (Modify; forge-modify ARAP / Laplacian
    /// surface editing).
    Deform,
    /// Opens or closes Merge Detail's values (Modify; forge-modify Poisson
    /// merge / detail transfer).
    MergeDetail,
    /// Opens or closes Transform's values (M02).
    Transform,
    /// Opens or closes Project's values (M16; SD-MF-008).
    Project,
    /// Opens or closes Decimate's values (M12).
    Decimate,
    /// Draw and edit surface flow guides.
    Paths,
    /// Relocate and pin a predicted singularity.
    MovePoles,
    /// Paint local density on the active surface.
    Brush,
    /// Toggle feature detection and manual edge marking.
    Features,
    /// Opens or closes Subdivide's values (M12).
    Subdivide,
    /// Opens or closes Triangles to Quads' values (M12).
    TrisToQuads,
    /// Opens or closes Quad Remesh's values (M15).
    QuadRemesh,
    /// Opens or closes Plane Cut's values (M07).
    PlaneCut,
    /// Opens or closes Mirror's values (M07).
    Mirror,
    /// Opens or closes Erase and Fill's values (M07).
    EraseFill,
    /// Opens or closes Merge Flat's values (M07).
    MergeFlat,
    /// Join faces across selected interior edges (M11).
    Dissolve,
    /// Merge selected vertices at their centre.
    Merge,
    /// Create one polygon from selected boundary vertices or edges.
    MakeFace,
    /// Delete selected elements without filling the opening.
    Delete,
    /// Advance the shared diagonal of two triangles or quads (M11).
    RotateEdge,
    /// Slide a quad loop along its adjacent edges.
    SlideLoop,
    /// Reposition one existing pole in a quad mesh.
    PoleMove,
    /// Divide selected edges into equal segments (M11).
    DivideEdges,
    InsertLoop,
    RelaxOnSurface,
    /// Retopology strip drawn across the active surface.
    StripFromStroke,
    DrawQuads,
    GridStrokes,
    Contours,
    PatchFill,
    /// Opens or closes Bridge (M07).
    Bridge,
    /// Opens or closes Align's values (M02).
    Align,
    /// Opens or closes Denoise's values (M12).
    Denoise,
    /// Opens or closes Set Origin's choices in Operation Inputs.
    SetOrigin,
    /// Opens or closes the 3D cursor's fields and snaps in Operation
    /// Inputs.
    Cursor,
    /// Separate Shells: each piece of the active object its own object.
    SeparateShells,
    /// Separate Selection: the selected faces their own object.
    SeparateSelection,
    /// Combine: the objects picked in the Objects box into the active one.
    Combine,
    /// Copy the active mesh into an independent object.
    Duplicate,
    /// Hide selected geometry.
    Hide,
    /// Reveal hidden faces of the active object.
    Show,
    /// Takes back the last edit.
    Undo,
    /// Applies again the last edit taken back.
    Redo,
}

/// The command behind a tool, if the tool works yet. Orbit, Pan and Zoom sit
/// on the Operations Bar strip, not in a panel; Inspect is in the Inspect
/// tab.
pub fn command(name: &str) -> Option<Command> {
    match name {
        "Orbit" => Some(Command::Orbit),
        "Pan" => Some(Command::Pan),
        "Zoom" => Some(Command::Zoom),
        "Inspect" => Some(Command::Inspect),
        "Surface Check" => Some(Command::SurfaceCheck),
        "Curvature Map" => Some(Command::CurvatureMap),
        "Triangle Quality" => Some(Command::TriangleQuality),
        "Remesh" => Some(Command::Remesh),
        "Fuse" => Some(Command::Fuse),
        "Make Planar Faces" => Some(Command::MakePlanar),
        "Split Non-Planar Faces" => Some(Command::SplitNonPlanar),
        "Improve Triangles" => Some(Command::ImproveTriangles),
        "Remove Small Components" => Some(Command::RemoveSmall),
        "Select Vertices" => Some(Command::SelectKind(forge_mesh::selection::Kind::Vertices)),
        "Select Edges" => Some(Command::SelectKind(forge_mesh::selection::Kind::Edges)),
        "Select Faces" => Some(Command::SelectKind(forge_mesh::selection::Kind::Faces)),
        "Tweak" => Some(Command::Select(SelectTool::Tweak)),
        "Select Box" => Some(Command::Select(SelectTool::Box)),
        "Select Lasso" => Some(Command::Select(SelectTool::Lasso)),
        "Select Circle" => Some(Command::Select(SelectTool::Circle)),
        "Outline" => Some(Command::Select(SelectTool::Outline)),
        "Loop Select" => Some(Command::Select(SelectTool::Loop)),
        "Ring Select" => Some(Command::Select(SelectTool::Ring)),
        "Select All" => Some(Command::SelectAll),
        "Select None" => Some(Command::SelectNone),
        "Invert" => Some(Command::Invert),
        "Grow" => Some(Command::Grow),
        "Shrink" => Some(Command::Shrink),
        "Select Connected" => Some(Command::SelectConnected),
        "Select by Condition" => Some(Command::SelectByCondition),
        "Vertex Groups" | "Groups" => Some(Command::Groups),
        "Screened Poisson" => Some(Command::ScreenedPoisson),
        "Estimate Normals" => Some(Command::EstimateNormals),
        "Remove Outliers" => Some(Command::RemoveOutliers),
        "Simplify Points" => Some(Command::SimplifyPoints),
        "Alpha Wrap" => Some(Command::AlphaWrap),
        "Voxel" => Some(Command::Voxel),
        "Hollow" => Some(Command::Hollow),
        "Thicken Walls" => Some(Command::ThickenWalls),
        "Thicken Shell" => Some(Command::ThickenShell),
        "Thickness" => Some(Command::Thickness),
        "Measure" => Some(Command::Measure),
        "Section" => Some(Command::Section),
        "Compare" => Some(Command::Compare),
        "Smooth" => Some(Command::Smooth),
        "Unsharp Mask" => Some(Command::UnsharpMask),
        "Deform" => Some(Command::Deform),
        "Merge Detail" => Some(Command::MergeDetail),
        "Transform" => Some(Command::Transform),
        "Project" => Some(Command::Project),
        "Decimate" => Some(Command::Decimate),
        "Paths" => Some(Command::Paths),
        "Move Poles" => Some(Command::MovePoles),
        "Brush" => Some(Command::Brush),
        "Features" => Some(Command::Features),
        "Subdivide" => Some(Command::Subdivide),
        "Triangles to Quads" => Some(Command::TrisToQuads),
        "Quad Remesh" => Some(Command::QuadRemesh),
        "Plane Cut" => Some(Command::PlaneCut),
        "Mirror" => Some(Command::Mirror),
        "Erase and Fill" => Some(Command::EraseFill),
        "Pole Move" => Some(Command::PoleMove),
        "Draw Quads" => Some(Command::DrawQuads),
        "Contours" => Some(Command::Contours),
        "Grid Strokes" => Some(Command::GridStrokes),
        "Strip from Stroke" => Some(Command::StripFromStroke),
        "Patch Fill" => Some(Command::PatchFill),
        "Relax on Surface" => Some(Command::RelaxOnSurface),
        "Insert Loop" => Some(Command::InsertLoop),
        "Divide Edges" => Some(Command::DivideEdges),
        "Slide Loop" => Some(Command::SlideLoop),
        "Rotate Edge" => Some(Command::RotateEdge),
        "Delete" => Some(Command::Delete),
        "Make Face" => Some(Command::MakeFace),
        "Merge" => Some(Command::Merge),
        "Dissolve" => Some(Command::Dissolve),
        "Merge Flat" => Some(Command::MergeFlat),
        "Bridge" => Some(Command::Bridge),
        "Align" => Some(Command::Align),
        "Denoise" => Some(Command::Denoise),
        "Set Origin" => Some(Command::SetOrigin),
        "3D Cursor" => Some(Command::Cursor),
        "Separate Shells" => Some(Command::SeparateShells),
        "Separate Selection" => Some(Command::SeparateSelection),
        "Hide" => Some(Command::Hide),
        "Show" => Some(Command::Show),
        "Duplicate" => Some(Command::Duplicate),
        "Combine" => Some(Command::Combine),
        "Undo" => Some(Command::Undo),
        "Redo" => Some(Command::Redo),
        _ => None,
    }
}

/// Every group in the catalog: the Select group, then each tab's.
fn all_groups() -> impl Iterator<Item = &'static ToolGroup> {
    std::iter::once(&SELECT).chain(TABS.iter().flat_map(|t| t.groups))
}

/// The catalog entry for a tool name, in any group.
pub fn find_slot(name: &str) -> Option<&'static ToolSlot> {
    all_groups().flat_map(|g| g.tools).find(|s| s.name == name)
}

/// The number of panel layouts: the Select group's, then one per tab.
pub fn layout_count() -> usize {
    TABS.len() + 1
}

/// Layout `layout`'s name in the settings.
pub fn layout_name(layout: usize) -> &'static str {
    match layout {
        0 => SELECT_LAYOUT,
        n => TABS.get(n - 1).map_or("", |t| t.name),
    }
}

/// A layout's groups as titles and tool names.
type LayoutNames = Vec<(&'static str, Vec<&'static str>)>;

/// Each layout's groups as titles and tool names, built once.
static DEFAULT_NAMES: LazyLock<Vec<LayoutNames>> = LazyLock::new(|| {
    let names = |g: &ToolGroup| (g.title, g.tools.iter().map(|s| s.name).collect());
    std::iter::once(vec![names(&SELECT)])
        .chain(TABS.iter().map(|t| t.groups.iter().map(names).collect()))
        .collect()
});

/// Layout `layout`'s default groups, in the form `PanelLayout` takes.
pub fn defaults(layout: usize) -> Vec<DefaultGroup<'static>> {
    DEFAULT_NAMES.get(layout).map_or_else(Vec::new, |groups| {
        groups
            .iter()
            .map(|(title, names)| (*title, names.as_slice()))
            .collect()
    })
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_select_group_in_the_standards_order() {
        let names: Vec<_> = SELECT.tools.iter().map(|t| t.name).collect();
        assert_eq!(
            names,
            [
                "Tweak",
                "Select Vertices",
                "Select Edges",
                "Select Faces",
                "Select Box",
                "Select Lasso",
                "Select Circle",
                "Outline",
                "Select All",
                "Select None",
                "Invert",
                "Select Connected",
                "Grow",
                "Shrink",
                "Loop Select",
                "Ring Select",
                "Select by Condition",
                "Hide",
                "Show",
                "Vertex Groups",
                "Undo",
                "Redo"
            ]
        );
        assert_eq!(command("Vertex Groups"), Some(Command::Groups));
        assert_eq!(
            command("Groups"),
            Some(Command::Groups),
            "the old name, from saved layouts"
        );
    }

    use super::*;
    use crate::icons;

    #[test]
    fn the_tabs_in_the_order_of_the_work() {
        let names: Vec<_> = TABS.iter().map(|t| t.name).collect();
        assert_eq!(
            names,
            ["Inspect & Repair", "Generate", "Modify", "Vertex Groups"]
        );
        let groups = |t: usize| -> Vec<_> { TABS[t].groups.iter().map(|g| g.title).collect() };
        assert_eq!(
            groups(0),
            [
                "Inspect", "Repair", "Clean", "Edit", "Object", "Smooth", "Measure"
            ]
        );
        assert_eq!(groups(1), ["Points", "Create", "Rebuild", "Surface"]);
        assert_eq!(groups(2), ["Deform", "Blend"]);
        assert_eq!(command("Unsharp Mask"), Some(Command::UnsharpMask));
        assert_eq!(command("Deform"), Some(Command::Deform));
        assert_eq!(command("Merge Detail"), Some(Command::MergeDetail));
    }

    #[test]
    fn every_tool_appears_once_with_a_short_label() {
        let mut seen = Vec::new();
        for slot in all_groups().flat_map(|g| g.tools) {
            assert!(!seen.contains(&slot.name), "{} twice", slot.name);
            assert!(slot.short.chars().count() <= 3, "{}", slot.name);
            seen.push(slot.name);
        }
    }

    #[test]
    fn camera_tools_work_from_the_strip() {
        for name in ["Orbit", "Pan", "Zoom"] {
            assert!(command(name).is_some());
            assert!(find_slot(name).is_none(), "{name} is on the strip");
            assert!(icons::NAMES.contains(&name));
        }
        assert!(command("No Such Tool").is_none());
    }

    #[test]
    fn panel_icons_name_catalog_tools() {
        // The strip's and the top bar's icons, not panel tools.
        const STRIP: &[&str] = &[
            "Statistics",
            "Display Wireframe",
            "Display Solid",
            "Display Solid + Edges",
            "Shade Flat",
            "Shade Smooth",
            "Shade Matcap",
            "X-Ray",
            "View Pie",
            "Perspective",
            "Parallel",
            "Orbit",
            "Pan",
            "Zoom",
            "Zoom Extents",
            // The Pivot Point choices, on the top bar and its pie.
            "Bounding Box Center",
            "3D Cursor",
            "Individual Origins",
            "Median Point",
            "Active Element",
        ];
        for name in icons::NAMES {
            if !STRIP.contains(name) {
                assert!(find_slot(name).is_some(), "{name}");
            }
        }
    }

    #[test]
    fn layouts_are_select_then_the_tabs() {
        assert_eq!(layout_count(), 5);
        assert_eq!(layout_name(0), "Select");
        assert_eq!(layout_name(1), "Inspect & Repair");
        assert_eq!(layout_name(3), "Modify");
        let select = defaults(0);
        assert_eq!(select.len(), 1);
        assert_eq!(select[0].0, "Select");
        assert_eq!(select[0].1.last(), Some(&"Redo"));
        assert_eq!(
            defaults(1)[0].1,
            [
                "Inspect",
                "Surface Check",
                "Curvature Map",
                "Triangle Quality"
            ]
        );
        assert!(defaults(layout_count()).is_empty());
    }
}
