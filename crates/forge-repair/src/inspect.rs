//! MeshForge — the Inspector's checks | v1.0.0 | Thursday 31 December 2026
//!
//! Finds faults in a raw-layer mesh and groups them for the fault dots and
//! the fault key (production notes §2 item 22, §4.20). It only finds: each
//! fix is a separate tool (§2 item 14).
//!
//! **Points at the same place are one point here** (Overwatch, Monday 2
//! November 2026), as MeshLab and Blender take them on import, so an STL
//! whose triangles keep their own points is checked as the surface it
//! shows ([`RawMesh::coincident_groups`]). The mesh is not changed.
//!
//! **The checks** ([`Kind`]):
//!
//! | Check | Found |
//! |---|---|
//! | Open Edges | an edge one face uses |
//! | Over-Shared Edges | an edge more than two faces use |
//! | Non-Manifold Points | a point whose faces fall into more than one fan joined by shared edges (a bowtie) |
//! | Small Components | a shell with less than [`Values::small_percent`] of the total area |
//! | Flipped Normals | an edge two faces use in the same direction: their windings disagree; or a closed piece facing inward as a whole |
//! | Duplicate Faces | faces with the same points |
//! | Zero-Area Faces | a face of less than [`ZERO_AREA`] mm² |
//! | Zero-Length Edges | an edge shorter than [`ZERO_LENGTH`] mm |
//! | Needle Triangles | a triangle whose longest edge is more than [`Values::needle_ratio`] times its shortest |
//! | Folded Faces | two faces on an edge whose normals are more than [`FOLD_DEGREES`] apart |
//! | Non-Flat Faces | a face of four or more corners bent more than [`Values::non_flat_degrees`] |
//! | Self-Intersections | faces that cross other faces (neighbours too, beyond what they share) |
//! | Thin Faces | a face whose wall behind it is thinner than [`Values::min_thickness`] mm |
//! | Undrained Cavities | a closed shell inside another: a cavity with no opening to the outside (SD-MF-005) |
//! | Doubled Surface | faces where the surface wraps the same space twice: found by Surface Check (`crate::surface`), not by these checks |
//!
//! **Self-Intersections** test the display triangles of faces whose boxes
//! meet, found through a BVH ([`TriangleBvh::overlapping`]). Neighbours
//! are tested too, as MeshLab does: sharing a point, they cross if they meet
//! elsewhere; sharing an edge, if folded flat onto each other. The test is exact (`forge_geom::predicates`):
//! two triangles cross when an edge of one meets the other, closed, decided
//! by orientation signs alone; triangles in one plane are tested in 2D.
//!
//! **Pieces inside out:** a closed piece (no open, over-shared or flipped
//! edge) is tested by rays out from its largest faces along their normals
//! (`crate::orient::facing_inward`, as Orient decides): crossing the mesh
//! an odd number of times means the face points inward. A piece facing
//! inward by area is one Flipped Normals fault, every edge of it counted.
//!
//! **Thin Faces**, as Blender's 3D-Print Toolbox: a ray goes inward from each
//! face's centre, against its normal; a hit nearer than the thickness marks
//! the face. Where normals are flipped, inward is wrong there.
//!
//! **Undrained Cavities** (SD-MF-005; Overwatch, Monday 23 November 2026:
//! letter A): a closed piece, facing the right way, lies inside another
//! when a ray from it crosses the other pieces an odd number of times; it
//! is then a cavity no resin can drain from. A drain hole joins the cavity
//! to the outer skin, one piece, and it passes. A part inside a cavity
//! crosses two walls, an even count, and is not one.
//!
//! **Shells** are counted, not reported as faults: faces joined through
//! shared edges, as MeshLab counts connected components.
//!
//! **One fault is a connected group** (Overwatch): elements of one kind
//! that share a point form one fault, with one dot. The element count is
//! kept too, to compare with MeshLab.
//!
//! **How:** edges are found by sorting the faces' sides by their two
//! points, not by a map per edge (§2 item 9); corners around each point,
//! and faces into shells, are joined with union-find; geometry in `f64`.
//!
//! Known limit: memory runs to about 80 bytes per corner while checking.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_geom::predicates::crossing_pairs;
pub use forge_geom::predicates::triangles_cross;
use forge_mesh::raw::RawMesh;

use forge_mesh::promotion::{Sets, Welded};
pub use forge_mesh::promotion::{ZERO_AREA, ZERO_LENGTH};
/// Faces on one edge whose normals are further apart than this, in
/// degrees, are Folded Faces.
pub const FOLD_DEGREES: f64 = 170.0;
/// The ray Undrained Cavities counts crossings along: along no axis or
/// diagonal, so the edges of square-built parts are seldom grazed.
const CAVITY_RAY: DVec3 = DVec3::new(0.267_261, 0.534_522, 0.801_784);
/// Most outline segments kept for one fault's overlay.
pub const MAX_SEGMENTS: usize = 2000;

/// A kind of fault.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Kind {
    /// An edge one face uses.
    OpenEdges,
    /// An edge more than two faces use.
    OverSharedEdges,
    /// A point where separate fans of faces meet.
    NonManifoldPoints,
    /// A shell with a small share of the area.
    SmallComponents,
    /// Neighbouring faces wound against each other.
    FlippedNormals,
    /// Faces with the same points.
    DuplicateFaces,
    /// Faces with almost no area.
    ZeroAreaFaces,
    /// Edges with almost no length.
    ZeroLengthEdges,
    /// Long thin triangles.
    NeedleTriangles,
    /// Neighbouring faces folded back onto each other.
    FoldedFaces,
    /// Faces of four or more corners that are not flat.
    NonFlatFaces,
    /// Faces crossing other faces.
    SelfIntersections,
    /// Faces on a wall thinner than the thickness.
    ThinFaces,
    /// Faces where the surface doubles back over itself. Not found by the
    /// checks: Surface Check reports them (`crate::surface`).
    DoubledSurface,
    /// Faces Hollow left solid: the part is thinner there than twice the
    /// wall. Not found by the checks: Hollow reports them (`face_faults`).
    NotHollowed,
    /// A closed piece inside another: a cavity with no opening to the
    /// outside, so resin cannot drain (SD-MF-005).
    UndrainedCavities,
    /// Faces on a wall thicker than the part's profile allows. Not found by
    /// the checks: the Thickness tool reports them (SD-MF-009).
    ThickWalls,
}

impl Kind {
    /// Every kind, in the fault key's order: the order of the fixes, so
    /// each fix clears faults further on (Overwatch, Monday 2 November
    /// 2026; Degenerate after Weld, the same day; Folded Faces back with
    /// Improve Triangles, the same day; Improve Triangles before Resolve
    /// Self-Intersections, Tuesday 3 November 2026). Kinds one fix deals
    /// with sit together ([`Kind::stage`]).
    pub const ALL: [Kind; 17] = [
        Kind::DuplicateFaces,
        Kind::ZeroLengthEdges,
        Kind::ZeroAreaFaces,
        Kind::SmallComponents,
        Kind::OverSharedEdges,
        Kind::NonManifoldPoints,
        Kind::OpenEdges,
        Kind::FlippedNormals,
        Kind::FoldedFaces,
        Kind::NeedleTriangles,
        Kind::NonFlatFaces,
        Kind::SelfIntersections,
        Kind::DoubledSurface,
        Kind::ThinFaces,
        Kind::NotHollowed,
        Kind::UndrainedCavities,
        Kind::ThickWalls,
    ];

    /// Which fix deals with the kind, counted in the order of the fixes:
    /// 0 Weld, 1 Degenerate, 2 Remove Small Components, 3 Split, 4 Zip and
    /// Fill, 5 Orient, 6 Improve Triangles and Make Planar Faces, 7 Resolve
    /// Self-Intersections, 8 by hand (Doubled Surface), 9 Thicken Walls,
    /// 10 Hollow's own report.
    pub fn stage(self) -> u8 {
        match self {
            Kind::DuplicateFaces | Kind::ZeroLengthEdges => 0,
            Kind::ZeroAreaFaces => 1,
            Kind::SmallComponents => 2,
            Kind::OverSharedEdges | Kind::NonManifoldPoints => 3,
            Kind::OpenEdges => 4,
            Kind::FlippedNormals => 5,
            Kind::FoldedFaces | Kind::NeedleTriangles | Kind::NonFlatFaces => 6,
            Kind::SelfIntersections => 7,
            Kind::DoubledSurface => 8,
            Kind::ThinFaces => 9,
            Kind::NotHollowed | Kind::UndrainedCavities | Kind::ThickWalls => 10,
        }
    }

    /// The fix for the kind, as named.
    pub fn fix(self) -> &'static str {
        if self == Kind::UndrainedCavities {
            return "Hollow: Add Drain Holes";
        }
        if self == Kind::ThickWalls {
            return "Hollow: Makes Walls Thinner";
        }
        match self.stage() {
            0 => "Fuse · Weld",
            1 => "Fuse · Degenerate",
            2 => "Remove Small Components",
            3 => "Fuse · Split",
            4 => "Fuse · Zip, Fill",
            5 => "Fuse · Orient",
            6 => "Improve Triangles, Make Planar Faces",
            7 => "Fuse · Resolve Self-Intersections",
            8 => "Manual Repair",
            9 => "Thicken Walls",
            _ => "Hollow: A Thinner Wall Hollows More",
        }
    }

    /// The name shown.
    pub fn name(self) -> &'static str {
        match self {
            Kind::OpenEdges => "Open Edges",
            Kind::OverSharedEdges => "Over-Shared Edges",
            Kind::NonManifoldPoints => "Non-Manifold Points",
            Kind::SmallComponents => "Small Components",
            Kind::FlippedNormals => "Flipped Normals",
            Kind::DuplicateFaces => "Duplicate Faces",
            Kind::ZeroAreaFaces => "Zero-Area Faces",
            Kind::ZeroLengthEdges => "Zero-Length Edges",
            Kind::NeedleTriangles => "Needle Triangles",
            Kind::FoldedFaces => "Folded Faces",
            Kind::NonFlatFaces => "Non-Flat Faces",
            Kind::SelfIntersections => "Self-Intersections",
            Kind::ThinFaces => "Thin Faces",
            Kind::NotHollowed => "Not Hollowed",
            Kind::DoubledSurface => "Doubled Surface",
            Kind::UndrainedCavities => "Undrained Cavities",
            Kind::ThickWalls => "Thick Walls",
        }
    }

    /// The letter on its dots.
    pub fn letter(self) -> &'static str {
        match self {
            Kind::OpenEdges => "O",
            Kind::OverSharedEdges => "X",
            Kind::NonManifoldPoints => "P",
            Kind::SmallComponents => "S",
            Kind::FlippedNormals => "F",
            Kind::DuplicateFaces => "D",
            Kind::ZeroAreaFaces => "Z",
            Kind::ZeroLengthEdges => "L",
            Kind::NeedleTriangles => "I",
            Kind::FoldedFaces => "V",
            Kind::NonFlatFaces => "N",
            Kind::SelfIntersections => "C",
            Kind::ThinFaces => "T",
            Kind::NotHollowed => "H",
            Kind::DoubledSurface => "U",
            Kind::UndrainedCavities => "A",
            Kind::ThickWalls => "W",
        }
    }

    /// What its elements are called, plural.
    pub fn elements(self) -> &'static str {
        match self {
            Kind::OpenEdges
            | Kind::OverSharedEdges
            | Kind::FlippedNormals
            | Kind::ZeroLengthEdges => "edges",
            Kind::NonManifoldPoints => "points",
            _ => "faces",
        }
    }
}

/// The values the checks use, typed in Operation Inputs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Values {
    /// Small Components: a shell under this percentage of the total area.
    pub small_percent: f64,
    /// Needle Triangles: longest edge over shortest above this.
    pub needle_ratio: f64,
    /// Non-Flat Faces: bent more than this, in degrees.
    pub non_flat_degrees: f64,
    /// Thin Faces: a wall thinner than this, in mm.
    pub min_thickness: f64,
}

impl Default for Values {
    fn default() -> Self {
        Self {
            small_percent: 1.0,
            // 50 (Overwatch, Tuesday 3 November 2026): at 20 a scan's
            // ordinary long strips swamp the needles (raven 207,061 at 20,
            // 6,573 at 50); the Needle Distance decides what is fixed.
            needle_ratio: 50.0,
            non_flat_degrees: 1.0,
            min_thickness: 1.0,
        }
    }
}

/// One fault: a connected group of elements of one kind.
#[derive(Debug, Clone, PartialEq)]
pub struct Fault {
    /// Its kind.
    pub kind: Kind,
    /// How many elements it holds.
    pub elements: u32,
    /// Where its dot's line starts: the middle of its points, mm.
    pub anchor: DVec3,
    /// The way the surface faces there, summed (for edges and points, from
    /// the faces round their points), for where the dot sits.
    pub outward: DVec3,
    /// The box round its points, mm.
    pub bounds: (DVec3, DVec3),
    /// Its outline for the overlay: segments, at most [`MAX_SEGMENTS`].
    pub segments: Vec<[DVec3; 2]>,
}

impl Fault {
    /// The fault's size: the diagonal of its box, mm.
    pub fn size(&self) -> f64 {
        (self.bounds.1 - self.bounds.0).length()
    }

    /// Whether this fault and `other` are one fault seen in two checks: the
    /// same kind, their boxes meeting (allowing for 1 % of their size).
    pub fn same_as(&self, kind: Kind, bounds: (DVec3, DVec3)) -> bool {
        let slack = DVec3::splat(0.01 * (self.size() + (bounds.1 - bounds.0).length()) + 1e-6);
        self.kind == kind
            && self.bounds.0.cmple(bounds.1 + slack).all()
            && self.bounds.1.cmpge(bounds.0 - slack).all()
    }
}

/// What a check found.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Report {
    /// Every fault, grouped, in the order of [`Kind::ALL`].
    pub faults: Vec<Fault>,
    /// Shells: faces joined through shared edges.
    pub shells: usize,
    /// Points that sit exactly where another point sits: what Weld joins at
    /// the least.
    pub joinable: usize,
}

impl Report {
    /// Faults and elements of `kind`.
    pub fn count(&self, kind: Kind) -> (usize, u64) {
        self.faults
            .iter()
            .filter(|f| f.kind == kind)
            .fold((0, 0), |(n, e), f| (n + 1, e + u64::from(f.elements)))
    }
}

/// Checks `mesh` with `values`.
pub fn inspect(mesh: &RawMesh, values: &Values) -> Report {
    inspect_with_cavities(mesh, values, |_, _, _| {})
}

/// As [`inspect`], passing every enclosed shell to the visitor before
/// its face indices are discarded. Indices belong to the supplied packed
/// mesh. The overlay remains capped at [`MAX_SEGMENTS`].
pub fn inspect_with_cavities(
    mesh: &RawMesh,
    values: &Values,
    mut visit: impl FnMut(&RawMesh, &Fault, &[u32]),
) -> Report {
    // Faces removed by edits are left out: check the packed mesh.
    let packed;
    let mesh = if mesh.live_face_count() == mesh.face_count() {
        mesh
    } else {
        packed = mesh.compacted();
        &packed
    };
    let w = Welded::new(mesh);
    let faces = mesh.face_count();
    if faces == 0 {
        return Report::default();
    }
    let area: Vec<DVec3> = (0..faces).map(|f| w.area_vector(f)).collect();

    // Each place's outward direction: its faces' area vectors summed, for
    // where the dots of edge and point faults sit.
    let mut place_normal = vec![DVec3::ZERO; w.places];
    for (f, a) in area.iter().enumerate() {
        for g in w.face_places(f) {
            place_normal[g as usize] += *a;
        }
    }

    // Every side of every face, by its two places (lower first), with the
    // corner it starts at. Sides joining one place to itself are
    // Zero-Length Edges at once.
    let mut sides: Vec<(u64, u32)> = Vec::with_capacity(mesh.corner_count());
    let mut zero_edges: Vec<[u32; 2]> = Vec::new();
    for c in 0..mesh.corner_count() as u32 {
        let (a, b) = (w.corner_place(c), w.corner_place(w.next(c)));
        if a == b {
            zero_edges.push([a, b]);
        } else {
            sides.push(((u64::from(a.min(b)) << 32) | u64::from(a.max(b)), c));
        }
    }
    sides.sort_unstable();

    let mut corners = Sets::new(mesh.corner_count());
    let mut shells = Sets::new(faces);
    let mut open = Vec::new();
    let mut over = Vec::new();
    let mut flipped = Vec::new();
    let mut folded = Vec::new();
    let fold_cos = FOLD_DEGREES.to_radians().cos();
    // Faces on an open, over-shared or flipped edge: their pieces are not
    // tested for facing inward.
    let mut unsettled = vec![false; faces];
    let mut i = 0;
    while i < sides.len() {
        let key = sides[i].0;
        let mut j = i + 1;
        while j < sides.len() && sides[j].0 == key {
            j += 1;
        }
        let ends = [(key >> 32) as u32, key as u32];
        if (w.pos(ends[0]) - w.pos(ends[1])).length() < ZERO_LENGTH {
            zero_edges.push(ends);
        }
        let run = &sides[i..j];
        match run.len() {
            1 => {
                open.push(ends);
                unsettled[w.corner_face[run[0].1 as usize] as usize] = true;
            }
            n => {
                if n > 2 {
                    over.push(ends);
                    for &(_, c) in run {
                        unsettled[w.corner_face[c as usize] as usize] = true;
                    }
                }
                // Corners at the same place round this edge are one fan.
                let (c0, f0) = (run[0].1, w.corner_face[run[0].1 as usize]);
                for &(_, c) in &run[1..] {
                    shells.join(f0, w.corner_face[c as usize]);
                    w.join_fans(&mut corners, c0, c);
                }
                if n == 2 {
                    let (c1, c2) = (run[0].1, run[1].1);
                    let same_way = w.corner_place(c1) == w.corner_place(c2);
                    let (f1, f2) = (w.corner_face[c1 as usize], w.corner_face[c2 as usize]);
                    let (n1, n2) = (
                        area[f1 as usize].normalize_or_zero(),
                        area[f2 as usize].normalize_or_zero(),
                    );
                    if same_way {
                        flipped.push(ends);
                        unsettled[f1 as usize] = true;
                        unsettled[f2 as usize] = true;
                    } else if n1.dot(n2) < fold_cos {
                        folded.extend([f1, f2]);
                    }
                }
            }
        }
        i = j;
    }
    drop(sides);

    // Non-Manifold Points: a place whose corners fall into more than one
    // fan.
    let mut fans: Vec<(u32, u32)> = (0..mesh.corner_count() as u32)
        .map(|c| (w.corner_place(c), corners.find(c)))
        .collect();
    fans.sort_unstable();
    fans.dedup();
    let mut bowties = Vec::new();
    for pair in fans.windows(2) {
        if pair[0].0 == pair[1].0 && bowties.last() != Some(&pair[0].0) {
            bowties.push(pair[0].0);
        }
    }
    drop(fans);

    // Shells, and Small Components.
    let shell_of: Vec<u32> = (0..faces as u32).map(|f| shells.find(f)).collect();
    let mut shell_area = vec![0.0f64; faces];
    let mut total = 0.0;
    for f in 0..faces {
        let a = area[f].length() * 0.5;
        shell_area[shell_of[f] as usize] += a;
        total += a;
    }
    let mut roots: Vec<u32> = shell_of.clone();
    roots.sort_unstable();
    roots.dedup();
    let shell_count = roots.len();
    let limit = total * values.small_percent / 100.0;
    let small: Vec<bool> = (0..faces)
        .map(|f| shell_count > 1 && shell_area[shell_of[f] as usize] < limit)
        .collect();

    // Face checks.
    let mut zero_area = Vec::new();
    let mut needles = Vec::new();
    let mut non_flat = Vec::new();
    let bend_cos = values.non_flat_degrees.to_radians().cos();
    for (f, a) in area.iter().enumerate() {
        let corners: Vec<DVec3> = w.face_places(f).map(|g| w.pos(g)).collect();
        if a.length() * 0.5 < ZERO_AREA {
            zero_area.push(f as u32);
            continue;
        }
        if corners.len() == 3 {
            let len = |i: usize| (corners[(i + 1) % 3] - corners[i]).length();
            let (l0, l1, l2) = (len(0), len(1), len(2));
            let (lo, hi) = (l0.min(l1).min(l2), l0.max(l1).max(l2));
            if lo > 0.0 && hi / lo > values.needle_ratio {
                needles.push(f as u32);
            }
        } else {
            let n = a.normalize();
            let bent = (1..corners.len() - 1).any(|i| {
                let t = (corners[i] - corners[0]).cross(corners[i + 1] - corners[0]);
                t.length() > 0.0 && t.normalize().dot(n) < bend_cos
            });
            if bent {
                non_flat.push(f as u32);
            }
        }
    }

    // Duplicate Faces: the same places, in any order.
    let duplicates = w.duplicates(0..faces);

    // Group each kind's elements into faults, in the key's order.
    let mut faults = Vec::new();
    let g = Grouper {
        w: &w,
        area: &area,
        place_normal: &place_normal,
    };
    g.edges(Kind::OpenEdges, &open, &mut faults);
    g.edges(Kind::OverSharedEdges, &over, &mut faults);
    g.points(Kind::NonManifoldPoints, &bowties, &mut faults);
    // Each small shell is one fault.
    let mut small_faces: Vec<(u32, u32)> = (0..faces as u32)
        .filter(|&f| small[f as usize])
        .map(|f| (shell_of[f as usize], f))
        .collect();
    small_faces.sort_unstable();
    for run in small_faces.chunk_by(|a, b| a.0 == b.0) {
        let list: Vec<u32> = run.iter().map(|x| x.1).collect();
        faults.push(g.face_fault(Kind::SmallComponents, &list));
    }
    g.edges(Kind::FlippedNormals, &flipped, &mut faults);
    g.faces(Kind::DuplicateFaces, &duplicates, &mut faults);
    g.faces(Kind::ZeroAreaFaces, &zero_area, &mut faults);
    g.edges(Kind::ZeroLengthEdges, &zero_edges, &mut faults);
    g.faces(Kind::NeedleTriangles, &needles, &mut faults);
    folded.sort_unstable();
    folded.dedup();
    g.faces(Kind::FoldedFaces, &folded, &mut faults);
    g.faces(Kind::NonFlatFaces, &non_flat, &mut faults);

    // The crossing and thickness checks, through a BVH over the display
    // triangles of the welded mesh.
    let (place_points, tris, tri_face) = welded_triangles(&w);
    let bvh = TriangleBvh::build(&place_points, &tris);
    let crossing = self_intersections(&place_points, &tris, &tri_face, &bvh);
    let thin = thin_faces(&w, &area, &place_points, &tris, &tri_face, &bvh, values);
    // Closed pieces facing inward as a whole.
    let mut by_shell: Vec<(u32, u32)> = (0..faces as u32)
        .map(|f| (shell_of[f as usize], f))
        .collect();
    by_shell.sort_unstable_by(|a, b| {
        a.0.cmp(&b.0).then(
            area[b.1 as usize]
                .length_squared()
                .total_cmp(&area[a.1 as usize].length_squared()),
        )
    });
    let (lo, hi) = (0..w.places as u32).map(|g| w.pos(g)).fold(
        (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)),
        |(l, h), p| (l.min(p), h.max(p)),
    );
    let size = (hi - lo).length();
    for run in by_shell.chunk_by(|a, b| a.0 == b.0) {
        if run.iter().any(|x| unsettled[x.1 as usize]) {
            continue;
        }
        let samples = run.iter().take(crate::orient::RAY_FACES).map(|x| {
            let f = x.1 as usize;
            let p: Vec<DVec3> = w.face_places(f).map(|g| w.pos(g)).collect();
            (x.1, p.iter().sum::<DVec3>() / p.len() as f64, area[f])
        });
        if crate::orient::facing_inward(&place_points, &tris, &tri_face, &bvh, samples, size) {
            let list: Vec<u32> = run.iter().map(|x| x.1).collect();
            let mut piece = g.face_fault(Kind::FlippedNormals, &list);
            // Its edges, each shared by two faces; it faces the other way.
            piece.elements = (list
                .iter()
                .map(|&f| mesh.face(f as usize).len())
                .sum::<usize>()
                / 2) as u32;
            piece.outward = -piece.outward;
            faults.push(piece);
        } else if let Some(&(_, f)) = run.first()
            && shell_count > 1
        {
            // Inside another piece: an odd count of crossings with the
            // other pieces along a ray from its largest face.
            let fp: Vec<DVec3> = w.face_places(f as usize).map(|g| w.pos(g)).collect();
            let from = fp.iter().sum::<DVec3>() / fp.len() as f64;
            let shell = shell_of[f as usize];
            let crossings = bvh
                .ray_hits(&place_points, &tris, from, CAVITY_RAY)
                .into_iter()
                .filter(|&(_, t)| shell_of[tri_face[t as usize] as usize] != shell)
                .count();
            if crossings % 2 == 1 {
                let list: Vec<u32> = run.iter().map(|x| x.1).collect();
                let fault = g.face_fault(Kind::UndrainedCavities, &list);
                visit(mesh, &fault, &list);
                faults.push(fault);
            }
        }
    }
    drop(bvh);
    g.faces(Kind::SelfIntersections, &crossing, &mut faults);
    g.faces(Kind::ThinFaces, &thin, &mut faults);
    // Back to the key's order.
    faults.sort_by_key(|f| Kind::ALL.iter().position(|k| *k == f.kind));
    Report {
        faults,
        shells: shell_count,
        joinable: mesh.vertex_count() - w.places,
    }
}

/// The faults of `kind` that the live faces `faces` of `mesh` (raw
/// numbering) make: one per group of faces touching at a point, as the
/// checks group them. For reports the checks do not make, such as Hollow's
/// Not Hollowed faces.
pub fn face_faults(mesh: &RawMesh, kind: Kind, faces: &[u32]) -> Vec<Fault> {
    // The faces' numbers in the packed mesh the grouping reads.
    let mut packed_of = vec![u32::MAX; mesh.face_count()];
    for (n, f) in (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f))
        .enumerate()
    {
        packed_of[f] = n as u32;
    }
    let packed;
    let m = if mesh.live_face_count() == mesh.face_count() {
        mesh
    } else {
        packed = mesh.compacted();
        &packed
    };
    let w = Welded::new(m);
    let area: Vec<DVec3> = (0..m.face_count()).map(|f| w.area_vector(f)).collect();
    let mut place_normal = vec![DVec3::ZERO; w.places];
    for (f, a) in area.iter().enumerate() {
        for g in w.face_places(f) {
            place_normal[g as usize] += *a;
        }
    }
    let list: Vec<u32> = faces
        .iter()
        .filter_map(|&f| packed_of.get(f as usize).copied())
        .filter(|&f| f != u32::MAX)
        .collect();
    let g = Grouper {
        w: &w,
        area: &area,
        place_normal: &place_normal,
    };
    let mut out = Vec::new();
    g.faces(kind, &list, &mut out);
    out
}

/// Every place's position as `f32` (exact: each is a point of the mesh),
/// the display triangles over places (three each), and each triangle's
/// face.
fn welded_triangles(w: &Welded<'_>) -> (Vec<[f32; 3]>, Vec<u32>, Vec<u32>) {
    let points: Vec<[f32; 3]> =
        w.at.iter()
            .map(|&i| w.mesh.positions()[i as usize])
            .collect();
    let mut tris = Vec::with_capacity(w.mesh.triangle_count() * 3);
    let mut tri_face = Vec::with_capacity(w.mesh.triangle_count());
    for f in (0..w.mesh.face_count()).filter(|&f| w.mesh.is_live(f)) {
        let c: Vec<u32> = w.face_places(f).collect();
        for i in 1..c.len() - 1 {
            tris.extend([c[0], c[i], c[i + 1]]);
            tri_face.push(f as u32);
        }
    }
    (points, tris, tri_face)
}

/// Faces with a display triangle crossing another that shares no place
/// with it, sorted.
/// The faces that cross another (Select by Condition's self-intersecting
/// faces), by original index, through the same welded-triangle pass the
/// Inspector's Self-Intersections check uses. Runs only the crossing pass,
/// not the whole Inspector.
pub fn self_intersecting_faces(mesh: &RawMesh) -> Vec<u32> {
    let w = Welded::new(mesh);
    let (place_points, tris, tri_face) = welded_triangles(&w);
    let bvh = TriangleBvh::build(&place_points, &tris);
    self_intersections(&place_points, &tris, &tri_face, &bvh)
}

fn self_intersections(
    points: &[[f32; 3]],
    tris: &[u32],
    tri_face: &[u32],
    bvh: &TriangleBvh,
) -> Vec<u32> {
    let mut faces = Vec::new();
    crossing_pairs(points, tris, bvh, |t, u| {
        faces.push(tri_face[t as usize]);
        faces.push(tri_face[u as usize]);
    });
    faces.sort_unstable();
    faces.dedup();
    faces
}

/// Faces whose wall is thinner than [`Values::min_thickness`]: a ray from
/// each face's centre, inward, meets the surface again within it. Sorted.
fn thin_faces(
    w: &Welded<'_>,
    area: &[DVec3],
    points: &[[f32; 3]],
    tris: &[u32],
    tri_face: &[u32],
    bvh: &TriangleBvh,
    values: &Values,
) -> Vec<u32> {
    let mut thin = Vec::new();
    if values.min_thickness <= 0.0 {
        return thin;
    }
    for (f, a) in area.iter().enumerate() {
        let Some(n) = a.try_normalize() else { continue };
        let corners: Vec<DVec3> = w.face_places(f).map(|g| w.pos(g)).collect();
        let centre = corners.iter().sum::<DVec3>() / corners.len() as f64;
        // Start just inside the face, so it does not hit itself.
        let start = centre - n * ZERO_LENGTH;
        if let Some(hit) = bvh.ray_cast(points, tris, start, -n)
            && tri_face[hit.triangle as usize] != f as u32
            && hit.t + ZERO_LENGTH < values.min_thickness
        {
            thin.push(f as u32);
        }
    }
    thin
}

/// Groups elements that share a place into faults.
struct Grouper<'a, 'm> {
    w: &'a Welded<'m>,
    area: &'a [DVec3],
    /// Each place's faces' area vectors, summed.
    place_normal: &'a [DVec3],
}

impl Grouper<'_, '_> {
    /// Splits elements, each with the places it touches, into connected
    /// groups: element indices per group, in first-seen order.
    fn groups(&self, count: usize, touches: impl Fn(usize) -> Vec<u32>) -> Vec<Vec<u32>> {
        let mut sets = Sets::new(count);
        let mut owner = vec![u32::MAX; self.w.places];
        for e in 0..count {
            for p in touches(e) {
                let o = &mut owner[p as usize];
                if *o == u32::MAX {
                    *o = e as u32;
                } else {
                    let first = *o;
                    sets.join(first, e as u32);
                }
            }
        }
        let mut keyed: Vec<(u32, u32)> = (0..count as u32).map(|e| (sets.find(e), e)).collect();
        keyed.sort_unstable();
        keyed
            .chunk_by(|a, b| a.0 == b.0)
            .map(|run| run.iter().map(|x| x.1).collect())
            .collect()
    }

    /// Faults from edges given by their two places.
    fn edges(&self, kind: Kind, edges: &[[u32; 2]], out: &mut Vec<Fault>) {
        for group in self.groups(edges.len(), |e| edges[e].to_vec()) {
            let segments: Vec<[DVec3; 2]> = group
                .iter()
                .map(|&e| edges[e as usize].map(|g| self.w.pos(g)))
                .collect();
            let outward = group
                .iter()
                .flat_map(|&e| edges[e as usize])
                .map(|g| self.place_normal[g as usize].normalize_or_zero())
                .sum();
            out.push(fault(kind, group.len(), outward, segments));
        }
    }

    /// Faults from points given by their places.
    fn points(&self, kind: Kind, points: &[u32], out: &mut Vec<Fault>) {
        for group in self.groups(points.len(), |e| vec![points[e]]) {
            let segments = group
                .iter()
                .map(|&e| {
                    let p = self.w.pos(points[e as usize]);
                    [p, p]
                })
                .collect();
            let outward = group
                .iter()
                .map(|&e| self.place_normal[points[e as usize] as usize].normalize_or_zero())
                .sum();
            out.push(fault(kind, group.len(), outward, segments));
        }
    }

    /// Faults from faces.
    fn faces(&self, kind: Kind, faces: &[u32], out: &mut Vec<Fault>) {
        let touches = |e: usize| self.w.face_places(faces[e] as usize).collect();
        for group in self.groups(faces.len(), touches) {
            let list: Vec<u32> = group.iter().map(|&e| faces[e as usize]).collect();
            out.push(self.face_fault(kind, &list));
        }
    }

    /// One fault holding `faces`.
    fn face_fault(&self, kind: Kind, faces: &[u32]) -> Fault {
        let mut segments = Vec::new();
        let mut outward = DVec3::ZERO;
        for &f in faces {
            let p: Vec<DVec3> = self
                .w
                .face_places(f as usize)
                .map(|g| self.w.pos(g))
                .collect();
            segments.extend((0..p.len()).map(|i| [p[i], p[(i + 1) % p.len()]]));
            outward += self.area[f as usize];
        }
        fault(kind, faces.len(), outward, segments)
    }
}

/// A fault from its outline `segments` (whose ends give its points).
fn fault(kind: Kind, elements: usize, outward: DVec3, mut segments: Vec<[DVec3; 2]>) -> Fault {
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = DVec3::splat(f64::NEG_INFINITY);
    let mut sum = DVec3::ZERO;
    for s in &segments {
        for p in s {
            lo = lo.min(*p);
            hi = hi.max(*p);
            sum += *p;
        }
    }
    let anchor = sum / (segments.len() * 2).max(1) as f64;
    segments.truncate(MAX_SEGMENTS);
    Fault {
        kind,
        elements: elements as u32,
        anchor,
        outward,
        bounds: (lo, hi),
        segments,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A closed box of 12 triangles, each with its own points, as an STL
    /// stores it.
    fn stl_box(at: [f32; 3], size: f32) -> Vec<[[f32; 3]; 3]> {
        let c = |i: usize| {
            [
                at[0] + size * (i & 1) as f32,
                at[1] + size * ((i >> 1) & 1) as f32,
                at[2] + size * ((i >> 2) & 1) as f32,
            ]
        };
        // Outward-wound quads of the cube, split in two.
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        quads
            .iter()
            .flat_map(|q| [[c(q[0]), c(q[1]), c(q[2])], [c(q[0]), c(q[2]), c(q[3])]])
            .collect()
    }

    fn mesh(tris: &[[[f32; 3]; 3]]) -> RawMesh {
        let mut m = RawMesh::new("t");
        for t in tris {
            let a = m.add_vertex(t[0]);
            let b = m.add_vertex(t[1]);
            let c = m.add_vertex(t[2]);
            m.add_face(&[a, b, c]);
        }
        m
    }

    fn kinds(r: &Report) -> Vec<(Kind, usize, u64)> {
        Kind::ALL
            .iter()
            .map(|&k| (k, r.count(k).0, r.count(k).1))
            .filter(|c| c.1 > 0)
            .collect()
    }

    #[test]
    fn the_key_runs_in_the_order_of_the_fixes() {
        let stages: Vec<u8> = Kind::ALL.iter().map(|k| k.stage()).collect();
        assert!(stages.windows(2).all(|w| w[0] <= w[1]));
        assert_eq!(Kind::ALL[0].fix(), "Fuse · Weld");
        assert_eq!(Kind::OpenEdges.fix(), "Fuse · Zip, Fill");
        assert_eq!(Kind::ZeroAreaFaces.fix(), "Fuse · Degenerate");
        assert_eq!(
            Kind::FoldedFaces.fix(),
            "Improve Triangles, Make Planar Faces"
        );
        assert!(Kind::FoldedFaces.stage() < Kind::SelfIntersections.stage());
    }

    #[test]
    fn a_closed_box_is_clean() {
        let r = inspect(&mesh(&stl_box([0.0; 3], 10.0)), &Values::default());
        assert_eq!(kinds(&r), []);
        assert_eq!(r.shells, 1);
    }

    #[test]
    fn a_missing_triangle_is_one_hole() {
        let mut t = stl_box([0.0; 3], 10.0);
        t.remove(0);
        let r = inspect(&mesh(&t), &Values::default());
        assert_eq!(kinds(&r), [(Kind::OpenEdges, 1, 3)]);
    }

    #[test]
    fn flipped_and_duplicate_faces_are_found() {
        let mut t = stl_box([0.0; 3], 10.0);
        t[0].swap(1, 2);
        let r = inspect(&mesh(&t), &Values::default());
        assert_eq!(r.count(Kind::FlippedNormals).1, 3);
        let mut t = stl_box([0.0; 3], 10.0);
        t.push(t[0]);
        let r = inspect(&mesh(&t), &Values::default());
        assert_eq!(r.count(Kind::DuplicateFaces), (1, 2));
        assert_eq!(r.count(Kind::OverSharedEdges).1, 3);
    }

    #[test]
    fn small_shells_and_bowties() {
        let mut t = stl_box([0.0; 3], 10.0);
        t.extend(stl_box([20.0, 0.0, 0.0], 1.0));
        let r = inspect(&mesh(&t), &Values::default());
        assert_eq!(r.shells, 2);
        assert_eq!(r.count(Kind::SmallComponents), (1, 12));
        // Two boxes touching at one corner: a bowtie point.
        let mut t = stl_box([0.0; 3], 10.0);
        t.extend(stl_box([10.0, 10.0, 10.0], 10.0));
        let r = inspect(&mesh(&t), &Values::default());
        assert_eq!(r.count(Kind::NonManifoldPoints), (1, 1));
        assert_eq!(r.shells, 2);
    }

    #[test]
    fn needles_and_zero_area() {
        let mut t = stl_box([0.0; 3], 10.0);
        t.push([[0.0, 0.0, 20.0], [50.0, 0.0, 20.0], [50.0, 1.0, 20.0]]);
        t.push([[0.0, 0.0, 30.0], [1.0, 0.0, 30.0], [2.0, 0.0, 30.0]]);
        let r = inspect(&mesh(&t), &Values::default());
        assert_eq!(r.count(Kind::NeedleTriangles), (1, 1));
        assert_eq!(r.count(Kind::ZeroAreaFaces), (1, 1));
    }

    #[test]
    fn crossing_boxes_and_thin_walls() {
        // Two boxes pushed into each other cross; set side by side they
        // touch only through shared places of their own, and do not.
        let mut t = stl_box([0.0; 3], 10.0);
        t.extend(stl_box([5.0, 5.0, 5.0], 10.0));
        let r = inspect(&mesh(&t), &Values::default());
        assert!(r.count(Kind::SelfIntersections).1 > 0);
        let r = inspect(&mesh(&stl_box([0.0; 3], 10.0)), &Values::default());
        assert_eq!(r.count(Kind::SelfIntersections).0, 0);
        // A plate 0.5 mm thick: thin at 1 mm, not at 0.4 mm.
        let plate: Vec<[[f32; 3]; 3]> = stl_box([0.0; 3], 10.0)
            .into_iter()
            .map(|tri| tri.map(|p| [p[0], p[1], p[2] * 0.05]))
            .collect();
        let r = inspect(&mesh(&plate), &Values::default());
        assert!(r.count(Kind::ThinFaces).1 >= 4, "top and bottom");
        let loose = Values {
            min_thickness: 0.4,
            ..Values::default()
        };
        assert_eq!(inspect(&mesh(&plate), &loose).count(Kind::ThinFaces).0, 0);
    }

    #[test]
    fn the_crossing_test_is_exact_at_the_edges() {
        let v = |x: f64, y: f64, z: f64| DVec3::new(x, y, z);
        let flat = [v(0.0, 0.0, 0.0), v(4.0, 0.0, 0.0), v(0.0, 4.0, 0.0)];
        // Through the middle, standing up.
        assert!(triangles_cross(
            flat,
            [v(1.0, 1.0, -1.0), v(1.0, 1.0, 1.0), v(2.0, 1.0, 1.0)]
        ));
        // Touching the plane at one corner, inside: they meet.
        assert!(triangles_cross(
            flat,
            [v(1.0, 1.0, 0.0), v(1.0, 1.0, 1.0), v(2.0, 1.0, 1.0)]
        ));
        // Above it entirely.
        assert!(!triangles_cross(
            flat,
            [v(1.0, 1.0, 1e-12), v(1.0, 1.0, 1.0), v(2.0, 1.0, 1.0)]
        ));
        // In the same plane, overlapping; and beside it.
        assert!(triangles_cross(
            flat,
            [v(1.0, 1.0, 0.0), v(5.0, 1.0, 0.0), v(1.0, 5.0, 0.0)]
        ));
        assert!(!triangles_cross(
            flat,
            [v(5.0, 5.0, 0.0), v(9.0, 5.0, 0.0), v(5.0, 9.0, 0.0)]
        ));
    }

    #[test]
    fn a_bent_quad_is_not_flat() {
        let mut m = RawMesh::new("q");
        for p in [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 2.0],
            [0.0, 10.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2, 3]);
        let r = inspect(&m, &Values::default());
        assert_eq!(r.count(Kind::NonFlatFaces), (1, 1));
        assert_eq!(r.count(Kind::OpenEdges), (1, 4));
        let flat = forge_mesh::test_meshes::quad_box(20.0);
        assert_eq!(
            inspect(&flat, &Values::default())
                .count(Kind::NonFlatFaces)
                .0,
            0
        );
    }

    /// A closed box of quads from `lo` to `hi`, facing out (or in).
    fn add_box(m: &mut RawMesh, lo: f32, hi: f32, inward: bool) {
        let base = m.vertex_count() as u32;
        for i in 0..8u32 {
            let b = |k: u32| if i & (1 << k) != 0 { hi } else { lo };
            m.add_vertex([b(0), b(1), b(2)]);
        }
        for f in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            let mut f = f.map(|k| base + k).to_vec();
            if inward {
                f.reverse();
            }
            m.add_face(&f);
        }
    }

    #[test]
    fn a_cavity_with_no_way_out_is_undrained() {
        let values = Values::default();
        let mut solid = RawMesh::new("solid");
        add_box(&mut solid, 0.0, 20.0, false);
        assert_eq!(inspect(&solid, &values).count(Kind::UndrainedCavities).0, 0);
        let mut hollow = solid.clone();
        add_box(&mut hollow, 2.0, 18.0, true);
        let r = inspect(&hollow, &values);
        assert_eq!(r.count(Kind::UndrainedCavities).0, 1);
        assert_eq!(r.count(Kind::FlippedNormals).0, 0);
        // A part loose in the cavity crosses two walls: not a cavity.
        let mut nested = hollow.clone();
        add_box(&mut nested, 8.0, 12.0, false);
        assert_eq!(
            inspect(&nested, &values).count(Kind::UndrainedCavities).0,
            1
        );
    }
}
