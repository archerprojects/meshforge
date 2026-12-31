//! MeshForge — triangles to quads | v1.0.0 | Thursday 31 December 2026
//!
//! Pairs adjacent triangles into quads (M12's Triangles to Quads). Free of
//! UI: a mesh and its values in, one [`Edit`] out — the paired triangles
//! removed, a quad added for each pair; triangles left over stay as they are,
//! and quads or n-gons already in the mesh are never touched.
//!
//! Two triangles sharing an edge may merge into the quad got by dropping that
//! edge. A pair is allowed only when the two face normals lie within the
//! angle tolerance, so a quad never folds across a crease. Of the allowed
//! pairs the most rectangular win: each is scored by how far its four corners
//! stray from 90°, with the fold angle added, and they are taken best-first,
//! each triangle used once (a greedy matching, as Blender's Tris to Quads).

use std::collections::HashMap;

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// How to pair.
#[derive(Debug, Clone, Copy)]
pub struct Values {
    /// The most the two triangles' normals may differ, degrees.
    pub angle: f64,
}

/// What [`to_quads`] did.
#[derive(Debug, Default)]
pub struct ToQuads {
    /// The edit, one undo step.
    pub edit: Edit,
    /// Triangles in scope before.
    pub before: usize,
    /// Quads made.
    pub quads: usize,
    /// Triangles left unpaired.
    pub leftover: usize,
}

fn pos(mesh: &RawMesh, v: u32) -> DVec3 {
    DVec3::from(mesh.positions()[v as usize].map(f64::from))
}

fn edge(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

/// The corner of triangle `t` that is not `u` or `v`.
fn other(t: &[u32], u: u32, v: u32) -> u32 {
    t.iter().copied().find(|&c| c != u && c != v).unwrap()
}

/// Pairs the in-scope triangles of `mesh` into quads by `values`.
pub fn to_quads(mesh: &RawMesh, values: &Values) -> ToQuads {
    // Scope: the selection's faces (all their points chosen), else all.
    let scope_points = forge_mesh::selection::moving_points(mesh);
    let mut chosen = vec![scope_points.is_empty(); mesh.vertex_count()];
    for &p in &scope_points {
        chosen[p as usize] = true;
    }
    // In-scope triangle faces: live, three corners, every corner chosen.
    let tris: Vec<usize> = (0..mesh.face_count())
        .filter(|&f| {
            mesh.is_live(f) && {
                let c = mesh.face(f);
                c.len() == 3 && c.iter().all(|&v| chosen[v as usize])
            }
        })
        .collect();

    // Edges shared by two in-scope triangles.
    let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for &f in &tris {
        let c = mesh.face(f);
        for (a, b) in [(c[0], c[1]), (c[1], c[2]), (c[2], c[0])] {
            by_edge.entry(edge(a, b)).or_default().push(f);
        }
    }

    // One candidate pair per edge shared by exactly two triangles, within the
    // fold tolerance; scored (lower is better).
    let mut candidates: Vec<(f64, usize, usize, Vec<u32>)> = Vec::new();
    for (&(u, v), faces) in &by_edge {
        if faces.len() != 2 {
            continue;
        }
        let (f1, f2) = (faces[0], faces[1]);
        let (t1, t2) = (mesh.face(f1), mesh.face(f2));
        let (c1, c2) = (other(t1, u, v), other(t2, u, v));
        let n1 = tri_normal(mesh, t1);
        let n2 = tri_normal(mesh, t2);
        let (Some(n1), Some(n2)) = (n1.try_normalize(), n2.try_normalize()) else {
            continue;
        };
        let fold = n1.dot(n2).clamp(-1.0, 1.0).acos().to_degrees();
        if fold > values.angle {
            continue;
        }
        // Quad corners u, c1, v, c2, turned to agree with the first triangle.
        let mut quad = vec![u, c1, v, c2];
        let qn = newell(mesh, &quad);
        if qn.dot(n1) < 0.0 {
            quad = vec![u, c2, v, c1];
        }
        let score = corner_deviation(mesh, &quad) + fold;
        candidates.push((score, f1, f2, quad));
    }
    candidates.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());

    // Greedy: take the best pairs, each triangle once.
    let mut used = vec![false; mesh.face_count()];
    let mut edit = Edit::default();
    let mut quads = 0;
    for (_, f1, f2, quad) in candidates {
        if used[f1] || used[f2] {
            continue;
        }
        used[f1] = true;
        used[f2] = true;
        edit.removed.push(f1 as u32);
        edit.removed.push(f2 as u32);
        edit.added_faces.push(quad);
        quads += 1;
    }
    ToQuads {
        edit,
        before: tris.len(),
        quads,
        leftover: tris.len() - 2 * quads,
    }
}

/// A triangle's area-weighted normal (not unit).
fn tri_normal(mesh: &RawMesh, t: &[u32]) -> DVec3 {
    let (a, b, c) = (pos(mesh, t[0]), pos(mesh, t[1]), pos(mesh, t[2]));
    (b - a).cross(c - a)
}

/// The Newell normal of a polygon (not unit).
fn newell(mesh: &RawMesh, poly: &[u32]) -> DVec3 {
    let mut n = DVec3::ZERO;
    for i in 0..poly.len() {
        let a = pos(mesh, poly[i]);
        let b = pos(mesh, poly[(i + 1) % poly.len()]);
        n += (a - b).cross(a + b);
    }
    n
}

/// How far a quad's four corners stray from 90°, summed (degrees).
fn corner_deviation(mesh: &RawMesh, quad: &[u32]) -> f64 {
    let mut dev = 0.0;
    for i in 0..4 {
        let p = pos(mesh, quad[i]);
        let a = pos(mesh, quad[(i + 3) % 4]) - p;
        let b = pos(mesh, quad[(i + 1) % 4]) - p;
        if let (Some(a), Some(b)) = (a.try_normalize(), b.try_normalize()) {
            let ang = a.dot(b).clamp(-1.0, 1.0).acos().to_degrees();
            dev += (ang - 90.0).abs();
        }
    }
    dev
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_triangles_make_one_quad() {
        // A unit square split by its diagonal.
        let mut m = RawMesh::new("sq");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 2, 3]);
        let r = to_quads(&m, &Values { angle: 40.0 });
        assert_eq!(r.quads, 1);
        assert_eq!(r.leftover, 0);
        assert_eq!(r.edit.removed.len(), 2);
        assert_eq!(r.edit.added_faces.len(), 1);
        assert_eq!(r.edit.added_faces[0].len(), 4);
    }

    #[test]
    fn a_triangulated_cube_pairs_each_face() {
        // Eight corners, each of the six sides two coplanar triangles: six
        // quads, nothing left, the 90° cross-edge pairs refused by the fold.
        let mut m = RawMesh::new("cube");
        for i in 0..8u32 {
            let b = |k: u32| if i & (1 << k) != 0 { 1.0 } else { 0.0 };
            m.add_vertex([b(0), b(1), b(2)]);
        }
        for q in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            m.add_face(&[q[0], q[1], q[2]]);
            m.add_face(&[q[0], q[2], q[3]]);
        }
        let r = to_quads(&m, &Values { angle: 40.0 });
        assert_eq!(r.quads, 6, "one quad per side");
        assert_eq!(r.leftover, 0);
        assert_eq!(r.edit.removed.len(), 12);
        assert!(r.edit.added_faces.iter().all(|q| q.len() == 4));
    }

    #[test]
    fn a_sharp_fold_is_left_as_triangles() {
        // Two triangles meeting at 90°: outside the tolerance, no quad.
        let mut m = RawMesh::new("fold");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 3, 1]);
        let r = to_quads(&m, &Values { angle: 40.0 });
        assert_eq!(r.quads, 0);
        assert_eq!(r.leftover, 2);
    }
}
