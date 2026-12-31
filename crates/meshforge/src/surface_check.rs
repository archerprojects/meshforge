//! MeshForge — Surface Check | v1.0.0 | Thursday 31 December 2026
//!
//! **Surface Check** (Overwatch, Thursday 12 November 2026), a tool in the
//! Inspect group: is the surface one skin, joined, never doubling back on
//! itself? On the selection or the whole mesh, on a worker. It reports, in
//! the fault map beside Inspect's:
//!
//! * the seams: Open Edges, Over-Shared Edges and Flipped Normals;
//! * pinch points: Non-Manifold Points;
//! * pass-through: Self-Intersections;
//! * Doubled Surface: the surface wrapping the same space twice, within
//!   the Lock Distance (`forge_repair::surface`).
//!
//! The first three are Inspect's own checks, kept where they touch the
//! scope. Detail is never a fault: grooves, cuts and thin walls pass. The
//! result names the distance it used, so a pass is never read without it.
//! It changes nothing in the mesh.

use std::collections::HashSet;
use std::sync::mpsc::{Receiver, channel};
use std::time::Instant;

use forge_mesh::raw::RawMesh;
use forge_repair::inspect::{Fault, Kind, Values, face_faults, inspect};
use forge_repair::surface::doubled;

/// Inspect's kinds Surface Check reports.
pub const KINDS: [Kind; 5] = [
    Kind::OpenEdges,
    Kind::OverSharedEdges,
    Kind::FlippedNormals,
    Kind::NonManifoldPoints,
    Kind::SelfIntersections,
];

/// What a check found.
pub struct Done {
    /// The faults, Inspect's kinds and Doubled Surface.
    pub faults: Vec<Fault>,
    /// The distance it used, mm.
    pub distance: f64,
}

/// Surface Check's state.
#[derive(Default)]
pub struct SurfaceTool {
    /// Its values show in Operation Inputs.
    pub open: bool,
    /// Checks the selection rather than the whole mesh.
    pub selection: bool,
    /// A check under way, and when it started.
    pub running: Option<(Receiver<Done>, Instant)>,
}

/// The faces a check of the selection covers: those selected, and those
/// touching a selected point or edge; `None` if nothing is selected.
pub fn scope_faces(mesh: &RawMesh) -> Option<Vec<bool>> {
    let edges = mesh.selected_edges();
    let scope: Vec<bool> = (0..mesh.face_count())
        .map(|f| {
            mesh.is_live(f)
                && (mesh.is_selected(f) || {
                    let c = mesh.face(f);
                    c.iter().any(|&v| mesh.is_point_selected(v as usize))
                        || (0..c.len()).any(|i| {
                            edges.contains(&forge_mesh::raw::edge_key(c[i], c[(i + 1) % c.len()]))
                        })
                })
        })
        .collect();
    scope.iter().any(|s| *s).then_some(scope)
}

/// Checks `mesh` on a worker: the result arrives on the returned channel.
pub fn start(
    mesh: &RawMesh,
    scope: Option<Vec<bool>>,
    distance: f64,
    values: Values,
) -> Receiver<Done> {
    let (send, receive) = channel();
    let mesh = mesh.clone();
    std::thread::spawn(move || {
        let faults = check(&mesh, scope.as_deref(), distance, &values);
        let _ = send.send(Done { faults, distance });
    });
    receive
}

/// The check itself.
fn check(mesh: &RawMesh, scope: Option<&[bool]>, distance: f64, values: &Values) -> Vec<Fault> {
    // Thin Faces is not part of it.
    let values = Values {
        min_thickness: 0.0,
        ..*values
    };
    let report = inspect(mesh, &values);
    // Where the scope's points are, as stored.
    let places: Option<HashSet<[u32; 3]>> = scope.map(|s| {
        let p = mesh.positions();
        (0..mesh.face_count())
            .filter(|&f| s.get(f).copied().unwrap_or(false))
            .flat_map(|f| {
                mesh.face(f)
                    .iter()
                    .map(|&v| p[v as usize].map(f32::to_bits))
            })
            .collect()
    });
    let touches = |f: &Fault| {
        places.as_ref().is_none_or(|places| {
            f.segments
                .iter()
                .flatten()
                .chain(std::iter::once(&f.anchor))
                .any(|q| places.contains(&q.to_array().map(|x| (x as f32).to_bits())))
        })
    };
    let mut faults: Vec<Fault> = report
        .faults
        .into_iter()
        .filter(|f| KINDS.contains(&f.kind) && touches(f))
        .collect();
    let faces = doubled(mesh, scope, distance);
    faults.extend(face_faults(mesh, Kind::DoubledSurface, &faces));
    faults
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two triangles apart: each has three open edges.
    fn two() -> RawMesh {
        let mut m = RawMesh::new("two");
        for x in [0.0f32, 10.0] {
            let a = m.add_vertex([x, 0.0, 0.0]);
            let b = m.add_vertex([x + 1.0, 0.0, 0.0]);
            let c = m.add_vertex([x, 1.0, 0.0]);
            m.add_face(&[a, b, c]);
        }
        m
    }

    #[test]
    fn the_scope_is_the_selection_and_what_touches_it() {
        let mut m = two();
        assert_eq!(scope_faces(&m), None);
        m.set_point_selected(4, true);
        assert_eq!(scope_faces(&m), Some(vec![false, true]));
    }

    #[test]
    fn faults_outside_the_scope_are_left_out() {
        let m = two();
        let values = Values::default();
        let open = |faults: &[Fault]| faults.iter().filter(|f| f.kind == Kind::OpenEdges).count();
        assert_eq!(open(&check(&m, None, 0.001, &values)), 2);
        assert_eq!(open(&check(&m, Some(&[false, true]), 0.001, &values)), 1);
    }
}
