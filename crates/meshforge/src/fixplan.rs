//! MeshForge — the Fix Plan | v1.0.0 | Thursday 31 December 2026
//!
//! What the Inspector's report means, in the statistics overlay
//! (production notes §7 item 10; Overwatch, Tuesday 10 November 2026):
//!
//! * **A diagnosis per kind** ([`diagnosis`]), shown under a kind when it is
//!   chosen: the shape of the trouble and its fix, not just the count. Read
//!   from the report alone: a share of the faces, or a fault's size against
//!   the mesh's. The thresholds are Claude's, to be measured on the test
//!   models: an open border over [`SHEET_SHARE`] of the mesh's size is an
//!   open sheet; crossings in over [`EVERYWHERE_SHARE`] of the faces are
//!   everywhere; duplicate faces over [`BACK_TO_BACK_SHARE`] are pieces back
//!   to back.
//! * **Run Fixes With Minimum Degradation** (Overwatch's words): every fix
//!   held within a distance, in the order of the fixes ([`CHAIN`]), each one
//!   undo step, run on a worker ([`run_chain`]): Weld, Degenerate, Zip, Fill
//!   (holes up to Max Hole Size only), Orient, Improve Triangles, Make Planar
//!   Faces (Split: no point moves). It stops before anything that needs a
//!   decision (Remove Small Components and Split delete; larger holes,
//!   crossings and thin walls are choices), which stay listed. [`estimate`]
//!   counts the faults it should clear, for its line. With more than one
//!   object each fix acts on the active object alone (§2 item 26,
//!   `forge_mesh::scope`), lifted back before the next is worked out.

use crate::fuse::Step;
use forge_mesh::history::{Edit, History};
use forge_mesh::raw::RawMesh;
use forge_mesh::scope::scoped_edit;
use forge_repair::inspect::{Fault, Kind, Report};

/// An open border longer than this share of the mesh's size (its box's
/// diagonal) is an open sheet, not a hole.
pub const SHEET_SHARE: f64 = 0.25;
/// Crossings in more than this share of the faces: crossing everywhere.
pub const EVERYWHERE_SHARE: f64 = 0.05;
/// Duplicate faces making more than this share of the faces: pieces lying
/// back to back.
pub const BACK_TO_BACK_SHARE: f64 = 0.01;

/// The fixes the chain runs, in order.
pub const CHAIN: [Step; 7] = [
    Step::Weld,
    Step::Degenerate,
    Step::Zip,
    Step::Fill,
    Step::Orient,
    Step::Improve,
    Step::Planar,
];

/// What the chain needs: each fix's values.
#[derive(Debug, Clone, Copy)]
pub struct ChainValues {
    /// Weld Distance, mm.
    pub weld: f64,
    /// Degenerate Distance, mm.
    pub degenerate: f64,
    /// Zip Distance, mm.
    pub zip: f64,
    /// Max Hole Size, mm.
    pub max_hole: f64,
    /// Fill: Faired rather than Flat.
    pub faired: bool,
    /// Improve Triangles' limits.
    pub improve: forge_repair::improve::Limits,
    /// The Inspector's values, for finding the holes Fill may close.
    pub inspect: forge_repair::inspect::Values,
}

/// What the faults of `kind` in `report` mean; `faces` the mesh's faces,
/// `size` its box's diagonal, `max_hole` the Max Hole Size, `small` the
/// Small Components percentage.
pub fn diagnosis(
    kind: Kind,
    report: &Report,
    faces: usize,
    size: f64,
    max_hole: f64,
    small: f64,
) -> Option<String> {
    let of: Vec<&Fault> = report.faults.iter().filter(|f| f.kind == kind).collect();
    if of.is_empty() {
        return None;
    }
    let (n, elements) = report.count(kind);
    let share = |e: u64| e as f64 / faces.max(1) as f64;
    let minimum = "Run Fixes With Minimum Degradation Clears These";
    Some(match kind {
        Kind::DuplicateFaces if share(elements) > BACK_TO_BACK_SHARE => {
            "Pieces Lie Back To Back: A Leftover Boolean Cutter? Delete It In Your Design App"
                .to_owned()
        }
        Kind::DuplicateFaces | Kind::ZeroLengthEdges => format!("{n} Spots Weld Joins · {minimum}"),
        Kind::ZeroAreaFaces => format!("{elements} Slivers · {minimum}"),
        Kind::SmallComponents => {
            format!("{n} Loose Pieces Under {small} %: Remove Small Components")
        }
        Kind::OverSharedEdges | Kind::NonManifoldPoints => {
            format!("Faces Meet Badly At {n} Places: Split")
        }
        Kind::OpenEdges => {
            let largest = of.iter().map(|f| f.size()).fold(0.0, f64::max);
            let small_holes = of.iter().filter(|f| f.size() <= max_hole).count();
            if largest > SHEET_SHARE * size {
                "An Open Sheet: Thicken Shell".to_owned()
            } else if small_holes == n {
                format!("{n} Small Holes · {minimum}")
            } else {
                format!(
                    "{n} Holes, {} Over {max_hole} mm: Fill Them One By One",
                    n - small_holes
                )
            }
        }
        Kind::FlippedNormals => format!("{n} Inside Out · {minimum}"),
        Kind::FoldedFaces | Kind::NeedleTriangles => {
            format!("{elements} Folded Or Needle Faces · {minimum}")
        }
        Kind::NonFlatFaces => format!("{elements} Bent Faces · {minimum}"),
        Kind::SelfIntersections if share(elements) > EVERYWHERE_SHARE => {
            "Crossing Everywhere: Rebuild With Voxel".to_owned()
        }
        Kind::SelfIntersections => format!("{n} Crossings: Resolve"),
        Kind::ThinFaces => "Walls Thinner Than The Printer's Minimum: Thicken Walls".to_owned(),
        Kind::NotHollowed => "Too Thin To Hollow: A Thinner Wall Hollows More".to_owned(),
        Kind::DoubledSurface => format!("Surface Doubled At {n} Places: Repair By Hand"),
        Kind::ThickWalls => "Walls Thicker Than The Profile Allows: Hollow".to_owned(),
        Kind::UndrainedCavities => {
            format!("{n} Cavities With No Way Out For Resin: Hollow's Drain Holes")
        }
    })
}

/// The faults the chain should clear: every fault of the kinds it fixes,
/// holes only up to `max_hole`.
pub fn estimate(report: &Report, max_hole: f64) -> usize {
    report
        .faults
        .iter()
        .filter(|f| match f.kind {
            Kind::DuplicateFaces
            | Kind::ZeroLengthEdges
            | Kind::ZeroAreaFaces
            | Kind::FlippedNormals
            | Kind::FoldedFaces
            | Kind::NeedleTriangles
            | Kind::NonFlatFaces => true,
            Kind::OpenEdges => f.size() <= max_hole,
            _ => false,
        })
        .count()
}

/// Recompute the eligible holes on this object for both manual chains and replay.
pub(crate) fn fill_up_to(
    m: &RawMesh,
    inspect: &forge_repair::inspect::Values,
    max_hole: f64,
    faired: bool,
) -> Edit {
    let holes: Vec<_> = forge_repair::inspect::inspect(m, inspect)
        .faults
        .into_iter()
        .filter(|f| f.kind == Kind::OpenEdges && f.size() <= max_hole)
        .map(|f| f.bounds)
        .collect();
    if holes.is_empty() {
        Edit::default()
    } else {
        forge_repair::fill::fill(m, Some(&holes), faired).edit
    }
}

/// Runs the chain on a copy of `mesh`: each fix's edit, by name, in order,
/// each worked out on the mesh the ones before left. Fixes that change
/// nothing are left out. With more than one object, each fix acts on the
/// active object alone, its edit lifted back onto the whole mesh.
pub fn run_chain(mesh: &RawMesh, v: &ChainValues) -> Vec<(Step, Edit)> {
    let mut work = mesh.clone();
    let mut out = Vec::new();
    let mut step = |name: Step, run: &dyn Fn(&RawMesh) -> Edit, work: &mut RawMesh| {
        let edit = scoped_edit(work, run);
        if !edit.is_empty() {
            History::default().apply(work, edit.clone());
            out.push((name, edit));
        }
    };
    step(
        CHAIN[0],
        &|m| forge_repair::weld::weld(m, v.weld, None),
        &mut work,
    );
    step(
        CHAIN[1],
        &|m| forge_repair::degenerate::degenerate(m, v.degenerate, None).0,
        &mut work,
    );
    step(
        CHAIN[2],
        &|m| forge_repair::zip::zip(m, v.zip, None).edit,
        &mut work,
    );
    // Only holes up to Max Hole Size: their boxes, from a fresh check.
    step(
        CHAIN[3],
        &|m| fill_up_to(m, &v.inspect, v.max_hole, v.faired),
        &mut work,
    );
    step(
        CHAIN[4],
        &|m| forge_repair::orient::orient(m, None).edit,
        &mut work,
    );
    step(
        CHAIN[5],
        &|m| forge_repair::improve::improve(m, v.improve, None).edit,
        &mut work,
    );
    step(
        CHAIN[6],
        &|m| {
            forge_repair::planar::make_planar(
                m,
                forge_repair::planar::Mode::Split,
                0.0,
                v.inspect.non_flat_degrees,
                None,
            )
            .edit
        },
        &mut work,
    );
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_repair::inspect::{Values, inspect};

    fn values() -> ChainValues {
        let d = crate::settings::Settings::default();
        ChainValues {
            weld: d.weld_distance,
            degenerate: d.degenerate_distance,
            zip: d.zip_distance,
            max_hole: 100.0,
            faired: false,
            improve: forge_repair::improve::Limits {
                fold: d.fold_distance,
                needle: d.needle_distance,
                ratio: d.inspect.needle_ratio,
            },
            inspect: d.inspect.values(),
        }
    }

    #[test]
    fn each_kind_has_its_diagnosis() {
        // A box with its top open: one hole, 10 mm across.
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        m.set_removed(1, true);
        let r = inspect(&m, &Values::default());
        let size = 300.0f64.sqrt();
        let d = |max_hole| diagnosis(Kind::OpenEdges, &r, 5, size, max_hole, 1.0).unwrap();
        // The hole (14 mm across) is over a quarter of the box's size: a sheet.
        assert_eq!(d(0.1), "An Open Sheet: Thicken Shell");
        assert!(
            diagnosis(Kind::ThinFaces, &r, 5, size, 0.1, 1.0).is_none(),
            "none found"
        );
        // On a large mesh the same hole is a hole.
        let big = diagnosis(Kind::OpenEdges, &r, 5, 1000.0, 0.1, 1.0).unwrap();
        assert!(big.starts_with("1 Holes, 1 Over 0.1 mm"), "{big}");
        let fits = diagnosis(Kind::OpenEdges, &r, 5, 1000.0, 20.0, 1.0).unwrap();
        assert!(fits.contains("Minimum Degradation"), "{fits}");
    }

    #[test]
    fn the_chain_clears_what_it_may_and_leaves_the_rest() {
        // A crack (T-vertices, a narrow gap) and a box inside out: both
        // bounded fixes.
        for mut m in [
            forge_mesh::test_meshes::cracked_box(20.0, 0.005),
            forge_mesh::test_meshes::flipped_boxes(20.0),
            forge_mesh::test_meshes::bent_box(20.0, 1.0),
        ] {
            let before = inspect(&m, &Values::default());
            let expected = estimate(&before, 100.0);
            assert!(expected > 0);
            let steps = run_chain(&m, &values());
            assert!(!steps.is_empty());
            let mut h = History::default();
            for (_, e) in steps {
                h.apply(&mut m, e);
            }
            let after = inspect(&m, &Values::default());
            assert_eq!(
                estimate(&after, 6.0),
                0,
                "{:?}",
                after.faults.iter().map(|f| f.kind).collect::<Vec<_>>()
            );
        }
        // A hole over the Max Hole Size is left for a decision.
        let mut open = forge_mesh::test_meshes::quad_box(10.0);
        open.set_removed(1, true);
        let mut small = values();
        small.max_hole = 6.0;
        let steps = run_chain(&open, &small);
        assert!(steps.iter().all(|(n, _)| *n != Step::Fill));
    }

    #[test]
    fn with_two_objects_the_chain_fixes_the_active_one_alone() {
        // Two boxes, the second inside out as a whole: made its own object.
        let mut m = forge_mesh::test_meshes::flipped_boxes(20.0);
        m.insert_object(1, "Second".into());
        for f in 6..12 {
            m.set_object_of(f, 1);
        }
        let second: Vec<Vec<u32>> = (6..12).map(|f| m.face(f).to_vec()).collect();
        // The first box active: the second is left as it was.
        let mut a = m.clone();
        for (_, e) in run_chain(&a.clone(), &values()) {
            History::default().apply(&mut a, e);
        }
        for (i, f) in (6..12).enumerate() {
            assert!(a.is_live(f), "the second box's face {f} is kept");
            assert_eq!(a.face(f), &second[i][..], "face {f} is not turned");
        }
        assert!(
            (0..a.face_count())
                .all(|f| !a.is_live(f) || a.object_of(f) != 1 || (6..12).contains(&f)),
            "nothing is added to the second box"
        );
        // The second box active: it is turned round.
        m.set_active_object(1);
        let steps = run_chain(&m, &values());
        assert!(
            steps.iter().any(|(n, _)| *n == Step::Orient),
            "the second box is oriented"
        );
    }
}
