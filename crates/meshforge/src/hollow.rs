//! MeshForge — the Hollow tool | v1.0.0 | Thursday 31 December 2026
//!
//! Hollow in Generate → Mesh (`forge_rebuild::hollow`), a slow tool: its
//! values wait in Operation Inputs for **Preview** (production notes §2
//! item 23). Preview runs on a worker and shows the hollowed part, applied
//! as one undo step; **Apply** keeps it, **Cancel** (or closing the tool)
//! takes it back. Values: Wall Thickness and Grid Size, typed and saved;
//! the vertex groups picked in the vertex group list are preserved. Wall
//! Thickness starts at the printer's Minimum Wall (Edit → Preferences), or
//! 2 mm if that is more (Meshmixer's Hollow default), and a wall thinner
//! than the Minimum Wall is warned about. The faces left solid come back
//! as Not Hollowed (H) dots.
//!
//! **Drain holes** (SD-MF-005, 0.0.66): placed by clicking on the surface
//! (Place Holes; a right-click near one takes it away) and, when Propose is
//! on, two on each cavity for the print direction
//! (`forge_rebuild::drain::propose`). Preview hollows, then cuts each hole
//! out with Resolve Self-Intersections (an inside-out cylinder: only the
//! outer skin of the solid is kept), all as one undo step
//! ([`hollow_with_holes`]). A hole under the Minimum Drain Hole, or that
//! reaches no cavity, is left out and said.
//!
//! Before it runs, the Inspector's last report must show no holes or
//! over-shared edges (Fill, Split first), no crossings (Resolve first) and
//! no piece inside out (Orient first).

use std::sync::mpsc::Receiver;
use std::time::Instant;

use forge_geom::DVec3;
use forge_mesh::history::{Edit, History};
use forge_mesh::raw::RawMesh;
use forge_rebuild::drain::{self, Hole};
use forge_rebuild::hollow::Hollowed;
use forge_repair::inspect::Kind;

/// Meshmixer's Hollow default wall, mm (Autodesk's help for its Hollow
/// tool).
pub const DEFAULT_WALL: f64 = 2.0;

/// Hollow's state.
#[derive(Default)]
pub struct HollowTool {
    /// The tool is open: its values show in Operation Inputs.
    pub open: bool,
    /// A Preview is applied and not yet kept or taken back.
    pub previewing: bool,
    /// A Preview running on a worker, and when it began.
    pub running: Option<(Receiver<Result<Drained, &'static str>>, Instant)>,
    /// The drain holes placed by clicking.
    pub holes: Vec<Hole>,
    /// The holes the last Preview proposed.
    pub proposed: Vec<Hole>,
    /// Clicks on the surface place drain holes.
    pub placing: bool,
}

/// The print directions Propose offers: the way down as the part prints.
pub const DIRECTIONS: [(&str, [f64; 3]); 6] = [
    ("−Z", [0.0, 0.0, -1.0]),
    ("+Z", [0.0, 0.0, 1.0]),
    ("−X", [-1.0, 0.0, 0.0]),
    ("+X", [1.0, 0.0, 0.0]),
    ("−Y", [0.0, -1.0, 0.0]),
    ("+Y", [0.0, 1.0, 0.0]),
];

/// What a Preview made: the hollowing with its holes cut, one edit.
#[derive(Debug, Default)]
pub struct Drained {
    /// Hollow's result, its edit now taking in the holes.
    pub hollowed: Hollowed,
    /// The holes proposed, to add to the list.
    pub proposed: Vec<Hole>,
    /// Holes cut.
    pub cut: usize,
    /// Holes left out, and why.
    pub refused: Vec<&'static str>,
}

/// Drain hole values for a Preview.
#[derive(Debug, Clone)]
pub struct DrainValues {
    /// Holes placed by clicking.
    pub holes: Vec<Hole>,
    /// Their diameter, mm.
    pub diameter: f64,
    /// The Minimum Drain Hole, mm.
    pub minimum: f64,
    /// Propose two on each cavity for this way down, if on.
    pub propose: Option<[f64; 3]>,
    /// Resolve's tidy: Weld and Degenerate distances, mm.
    pub weld: f64,
    /// See `weld`.
    pub degenerate: f64,
}

/// Hollows `mesh`, then cuts the drain holes, as one edit.
pub fn hollow_with_holes(
    mesh: &RawMesh,
    values: &forge_rebuild::hollow::Values,
    drains: &DrainValues,
) -> Result<Drained, &'static str> {
    let mut hollowed = forge_rebuild::hollow::hollow(mesh, values)?;
    let mut out = Drained::default();
    let inner_from = mesh.face_count();
    let mut work = mesh.clone();
    History::default().apply(&mut work, hollowed.edit.clone());
    if let Some(down) = drains.propose {
        out.proposed = drain::propose(&work, inner_from, DVec3::from(down));
    }
    let holes: Vec<Hole> = drains.holes.iter().chain(&out.proposed).copied().collect();
    if holes.is_empty() || hollowed.cavities == 0 {
        out.hollowed = hollowed;
        return Ok(out);
    }
    let surface = drain::Surface::new(&work);
    let mut add = Edit::default();
    let mut boxes = Vec::new();
    for hole in &holes {
        match drain::cylinder(
            &work,
            &surface,
            inner_from,
            hole,
            drains.diameter,
            drains.minimum,
        ) {
            Ok(c) => {
                let base = (work.vertex_count() + add.added_points.len()) as u32;
                let (points, faces) = drain::cylinder_mesh(&c, base);
                add.added_points.extend(points);
                add.added_faces.extend(faces);
                let pad = DVec3::splat(c.radius * 1.5);
                boxes.push((c.start.min(c.end) - pad, c.start.max(c.end) + pad));
                out.cut += 1;
            }
            Err(why) => out.refused.push(why),
        }
    }
    if out.cut == 0 {
        out.hollowed = hollowed;
        return Ok(out);
    }
    let mut history = History::default();
    history.apply(&mut work, add);
    let resolved =
        forge_repair::resolve::resolve(&work, Some(&boxes), drains.weld, drains.degenerate)?;
    history.apply(&mut work, resolved.edit);
    hollowed.edit = edit_between(mesh, &work);
    out.hollowed = hollowed;
    Ok(out)
}

/// The one edit taking `from` to `to`, where `to` was made from `from` by
/// edits that only moved points, added points and faces at the end, and
/// removed faces.
fn edit_between(from: &RawMesh, to: &RawMesh) -> Edit {
    let (nv, nf) = (from.vertex_count(), from.face_count());
    let moved = (0..nv)
        .filter_map(|v| {
            let (a, b) = (from.positions()[v], to.positions()[v]);
            (a != b).then_some((v as u32, a, b))
        })
        .collect();
    let removed = (0..nf)
        .filter(|&f| from.is_live(f) && !to.is_live(f))
        .map(|f| f as u32)
        .collect();
    Edit {
        moved,
        removed,
        added_points: to.positions()[nv..].to_vec(),
        added_faces: (nf..to.face_count())
            .filter(|&f| to.is_live(f))
            .map(|f| to.face(f).to_vec())
            .collect(),
        ..Edit::default()
    }
}

/// The fix to run first, by what the Inspector's report still shows: the
/// count of each kind, `None` while no report is in.
pub fn first_fix(count: impl Fn(Kind) -> Option<usize>) -> Option<&'static str> {
    let any = |kinds: &[Kind]| kinds.iter().any(|&k| count(k).unwrap_or(0) > 0);
    if [Kind::OpenEdges].iter().any(|&k| count(k).is_none()) {
        return Some("Checks Still Running");
    }
    if any(&[Kind::OverSharedEdges, Kind::NonManifoldPoints]) {
        return Some("Split First (Fuse)");
    }
    if any(&[Kind::OpenEdges]) {
        return Some("Close Holes First (Fill)");
    }
    if any(&[Kind::FlippedNormals]) {
        return Some("Orient First (Fuse)");
    }
    if any(&[Kind::SelfIntersections]) {
        return Some("Resolve Self-Intersections First (Fuse)");
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_fix_follows_the_order_of_the_fixes() {
        assert_eq!(first_fix(|_| None), Some("Checks Still Running"));
        assert_eq!(first_fix(|_| Some(0)), None);
        let only = |kind: Kind| move |k: Kind| Some(usize::from(k == kind));
        assert_eq!(
            first_fix(only(Kind::OpenEdges)),
            Some("Close Holes First (Fill)")
        );
        assert_eq!(
            first_fix(only(Kind::SelfIntersections)),
            Some("Resolve Self-Intersections First (Fuse)")
        );
        assert_eq!(
            first_fix(only(Kind::ThinFaces)),
            None,
            "thin walls are what Hollow is for"
        );
    }

    /// A closed box of quads, `s` mm, from the origin, facing out.
    fn cube(s: f32) -> RawMesh {
        let mut m = RawMesh::new("cube");
        for i in 0..8u32 {
            let b = |k: u32| if i & (1 << k) != 0 { s } else { 0.0 };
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
            m.add_face(&f);
        }
        m
    }

    #[test]
    fn a_drain_hole_opens_the_cavity_in_one_step() {
        let m = cube(20.0);
        let values = forge_rebuild::hollow::Values {
            wall: 2.0,
            grid: 1.0,
            preserved: Vec::new(),
        };
        let drains = DrainValues {
            holes: vec![Hole {
                at: [10.3, 9.7, 0.0],
                inward: [0.0, 0.0, 1.0],
            }],
            diameter: 3.0,
            minimum: 2.5,
            propose: None,
            weld: 0.0001,
            degenerate: 0.00001,
        };
        let done = hollow_with_holes(&m, &values, &drains).unwrap();
        assert_eq!((done.cut, done.refused.len()), (1, 0));
        let mut after = m.clone();
        let mut history = History::default();
        history.apply(&mut after, done.hollowed.edit);
        // The drainage check passes once the hole is cut (SD-MF-005).
        let values_i = forge_repair::inspect::Values::default();
        let undrained = |m: &RawMesh| {
            forge_repair::inspect::inspect(m, &values_i)
                .count(Kind::UndrainedCavities)
                .0
        };
        assert_eq!(undrained(&after), 0);
        let mut sealed = m.clone();
        History::default().apply(
            &mut sealed,
            forge_rebuild::hollow::hollow(&m, &values).unwrap().edit,
        );
        assert_eq!(undrained(&sealed), 1, "hollowed, no hole");
        let s = forge_analyse::statistics::statistics(&after);
        // Cavity and outside joined: one closed shell, its volume the wall's.
        assert_eq!(s.shells, 1, "one shell");
        let v = s.volume.expect("closed");
        assert!(v > 2000.0 && v < 8000.0 - 1.0, "{v}");
        // One undo step takes it all back.
        assert!(history.undo(&mut after));
        assert_eq!(forge_analyse::statistics::statistics(&after).faces, 6);
        // Under the minimum, left out and said.
        let small = DrainValues {
            diameter: 2.0,
            ..drains
        };
        let done = hollow_with_holes(&m, &values, &small).unwrap();
        assert_eq!((done.cut, done.refused), (0, vec![drain::TOO_SMALL]));
    }
}
