//! MeshForge — Merge Flat, a repair tool | v1.0.0 | Thursday 31 December 2026
//!
//! Joins faces that meet within an angle into one n-gon each (production notes
//! §4.7, M07), like Blender's Limited Dissolve: the edge between two faces
//! whose dihedral angle is within the tolerance is dissolved, and a run of
//! such faces becomes a single face. Cuts the face count on flat-faceted parts
//! while keeping the shape.
//!
//! Only manifold edges (shared by exactly two faces) are crossed; coincident
//! points count as one place ([`RawMesh::coincident_groups`]) and faces are
//! grouped with union-find, as Remove Small Components groups its pieces. Only
//! a group whose boundary is a single simple loop is merged; a group with
//! holes, or a closed one, is left as it is. Every boundary point is kept, so
//! no crack opens against a neighbour.
//!
//! Whole active object, or — when a face set is given — only those faces: a run
//! of faces merges only where every face in it is in the set, so faces outside
//! the set are never joined and stay whole (selection-limited merging, §4.7).
//!
//! The result is an [`Edit`] for the undo history. Points left unused inside a
//! merged face are dropped when the mesh is packed for saving.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Union-find with path halving.
struct Sets(Vec<u32>);

impl Sets {
    fn find(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            let up = self.0[self.0[i as usize] as usize];
            self.0[i as usize] = up;
            i = up;
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b) as usize] = a.min(b);
        }
    }
}

/// The edit that merges `mesh`'s faces meeting within `angle_deg` into one
/// n-gon each. With `only`, merging is limited to that set of faces: a run
/// merges only where every face in it is in the set, leaving the rest whole.
pub fn merge_flat(mesh: &RawMesh, angle_deg: f64, only: Option<&HashSet<u32>>) -> Edit {
    let (place, places) = mesh.coincident_groups();
    let at = |v: u32| {
        let q = mesh.positions()[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let faces: Vec<usize> = (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f))
        .collect();
    if faces.len() < 2 {
        return Edit::default();
    }
    // A vertex at each place, for the merged faces' corners.
    let mut rep = vec![0u32; places];
    for v in 0..mesh.vertex_count() as u32 {
        rep[place[v as usize] as usize] = v;
    }
    // Each face's unit normal (zero for a degenerate face).
    let normal: Vec<DVec3> = faces
        .iter()
        .map(|&f| {
            let c: Vec<DVec3> = mesh.face(f).iter().map(|&v| at(v)).collect();
            (1..c.len() - 1)
                .map(|i| (c[i] - c[0]).cross(c[i + 1] - c[0]))
                .sum::<DVec3>()
                .normalize_or_zero()
        })
        .collect();
    // Each undirected place-edge and the local faces on it.
    let key = |a: u32, b: u32| (u64::from(a.min(b)) << 32) | u64::from(a.max(b));
    let mut edge_faces: HashMap<u64, Vec<u32>> = HashMap::new();
    for (n, &f) in faces.iter().enumerate() {
        let c = mesh.face(f);
        for k in 0..c.len() {
            let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
            if a != b {
                edge_faces.entry(key(a, b)).or_default().push(n as u32);
            }
        }
    }
    // Join across a manifold edge whose faces agree within the angle.
    let cos_lim = angle_deg.to_radians().cos();
    let mut sets = Sets((0..faces.len() as u32).collect());
    for fs in edge_faces.values() {
        if fs.len() == 2 {
            // Selection-limited: cross an edge only between two faces in the set,
            // so a face outside it is never joined and is left whole.
            if only.is_some_and(|set| {
                !set.contains(&(faces[fs[0] as usize] as u32))
                    || !set.contains(&(faces[fs[1] as usize] as u32))
            }) {
                continue;
            }
            let (nf, ng) = (normal[fs[0] as usize], normal[fs[1] as usize]);
            if nf != DVec3::ZERO && ng != DVec3::ZERO && nf.dot(ng) >= cos_lim {
                sets.join(fs[0], fs[1]);
            }
        }
    }
    let root: Vec<u32> = (0..faces.len() as u32).map(|n| sets.find(n)).collect();
    // The faces of each group.
    let mut group_faces: HashMap<u32, Vec<u32>> = HashMap::new();
    for (n, &r) in root.iter().enumerate() {
        group_faces.entry(r).or_default().push(n as u32);
    }
    let mut roots: Vec<u32> = group_faces
        .keys()
        .copied()
        .filter(|r| group_faces[r].len() >= 2)
        .collect();
    roots.sort_unstable();

    let mut edit = Edit::default();
    for r in roots {
        let gfaces = &group_faces[&r];
        // The group's boundary: directed place-edges not interior to it.
        let mut bedges: Vec<(u32, u32)> = Vec::new();
        for &n in gfaces {
            let c = mesh.face(faces[n as usize]);
            for k in 0..c.len() {
                let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
                if a == b {
                    continue;
                }
                let fs = &edge_faces[&key(a, b)];
                let interior = fs.len() == 2 && {
                    let other = if fs[0] == n { fs[1] } else { fs[0] };
                    root[other as usize] == r
                };
                if !interior {
                    bedges.push((a, b));
                }
            }
        }
        let Some(loop_places) = boundary_loop(&bedges) else {
            continue;
        };
        let ngon: Vec<u32> = loop_places.iter().map(|&pl| rep[pl as usize]).collect();
        for &n in gfaces {
            edit.removed.push(faces[n as usize] as u32);
        }
        edit.added_faces.push(ngon);
    }
    edit
}

// Consume every directed edge exactly once. A pinch, hole or closed
// component cannot be represented by one polygon.
fn boundary_loop(edges: &[(u32, u32)]) -> Option<Vec<u32>> {
    if edges.len() < 3 {
        return None;
    }
    let mut next = HashMap::with_capacity(edges.len());
    for &(a, b) in edges {
        if next.insert(a, b).is_some() {
            return None;
        }
    }
    let start = edges[0].0;
    let mut cur = start;
    let mut ring = Vec::with_capacity(edges.len());
    loop {
        ring.push(cur);
        cur = next.remove(&cur)?;
        if cur == start {
            return next.is_empty().then_some(ring);
        }
    }
}

mod dissolve;
pub use dissolve::dissolve;

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;
    use std::collections::{HashMap, HashSet};

    fn cube() -> RawMesh {
        let mut m = RawMesh::new("cube");
        for q in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ] {
            m.add_vertex(q);
        }
        // Each side is two coplanar triangles sharing a diagonal.
        for t in [
            [0u32, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [1, 2, 6],
            [1, 6, 5],
            [0, 4, 7],
            [0, 7, 3],
        ] {
            m.add_face(&t);
        }
        m
    }

    /// Edges of the kept-plus-added faces used other than twice (0 = closed).
    fn open_edges(mesh: &RawMesh, edit: &Edit) -> usize {
        let gone: HashSet<u32> = edit.removed.iter().copied().collect();
        let mut faces: Vec<Vec<u32>> = (0..mesh.face_count())
            .filter(|&f| mesh.is_live(f) && !gone.contains(&(f as u32)))
            .map(|f| mesh.face(f).to_vec())
            .collect();
        faces.extend(edit.added_faces.iter().cloned());
        let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
        for f in &faces {
            for i in 0..f.len() {
                let (a, b) = (f[i], f[(i + 1) % f.len()]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        uses.values().filter(|&&u| u != 2).count()
    }

    #[test]
    fn a_triangulated_box_merges_to_six_quads() {
        let mut m = cube();
        let edit = merge_flat(&m, 1.0, None);
        assert_eq!(edit.removed.len(), 12, "all twelve triangles merged");
        assert_eq!(edit.added_faces.len(), 6, "into six faces");
        assert!(edit.added_faces.iter().all(|f| f.len() == 4), "each a quad");
        assert_eq!(open_edges(&m, &edit), 0, "still closed");
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert_eq!(m.live_face_count(), 6);
    }

    /// Two triangles sharing an edge, bent to a right angle.
    fn tent() -> RawMesh {
        let mut m = RawMesh::new("tent");
        for q in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ] {
            m.add_vertex(q);
        }
        m.add_face(&[0, 1, 2]); // normal +z
        m.add_face(&[1, 0, 3]); // normal +y
        m
    }

    #[test]
    fn a_crease_below_the_angle_is_kept() {
        let edit = merge_flat(&tent(), 1.0, None);
        assert!(
            edit.is_empty(),
            "a 90 degree crease is not merged at 1 degree"
        );
    }

    #[test]
    fn a_wide_angle_merges_the_crease() {
        let edit = merge_flat(&tent(), 100.0, None);
        assert_eq!(edit.removed.len(), 2);
        assert_eq!(edit.added_faces.len(), 1);
        assert_eq!(edit.added_faces[0].len(), 4, "a bent quad");
    }

    #[test]
    fn a_selection_only_merge_leaves_other_faces_whole() {
        // Faces 0 and 1 are the two coplanar triangles of the z=0 side.
        let mut m = cube();
        let only: HashSet<u32> = [0u32, 1].into_iter().collect();
        let edit = merge_flat(&m, 1.0, Some(&only));
        assert!(!edit.removed.is_empty(), "the selected pair merges");
        assert!(
            edit.removed.iter().all(|f| only.contains(f)),
            "only selected faces are removed, the rest left whole"
        );
        assert_eq!(edit.added_faces.len(), 1, "into one face");
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert_eq!(
            m.live_face_count(),
            11,
            "the other ten triangles plus the one merged quad"
        );
    }
}
