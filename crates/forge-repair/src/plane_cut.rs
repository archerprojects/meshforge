//! MeshForge — Plane Cut, a repair tool | v1.0.0 | Thursday 31 December 2026
//!
//! Cuts the mesh by a plane (production notes §4.7, M07), keeping the side the
//! normal points to and capping the cut. A face the plane crosses is split at
//! the exact points where its edges meet the plane, the kept part wound as it
//! was; a crossing on an edge two faces share is one point, so the cut stays
//! joined. The cap is the existing hole fill ([`super::fill`]) over the cut,
//! composed into one edit (as the quad remesh composes its Tolerance pass).
//!
//! Selection scope (M07's "leaves other parts whole"): when `faces` names a set
//! of faces, only those are cut — every other face is left whole, never removed
//! and never clipped. With `None` the whole mesh is cut (the active object, once
//! the caller has scoped to it). The plane's on-screen placing is the tool's UI.
//!
//! The result is an [`Edit`] for the undo history.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_mesh::history::{Edit, History};
use forge_mesh::raw::RawMesh;

/// A point within this distance (mm) of the plane is taken as on it.
const ON: f64 = 1e-6;

/// Cuts `mesh` by the plane through `point` with `normal`, keeping the side
/// `normal` points to; the cut is capped when `cap`. When `only` is `Some`,
/// only those faces are cut and every other face is left whole; `None` cuts the
/// whole mesh. Returns the edit.
pub fn plane_cut(
    mesh: &RawMesh,
    point: DVec3,
    normal: DVec3,
    cap: bool,
    only: Option<&HashSet<u32>>,
) -> Edit {
    let Some(n) = normal.try_normalize() else {
        return Edit::default();
    };
    let p = mesh.positions();
    let at = |v: u32| {
        let q = p[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let dist = |v: u32| (at(v) - point).dot(n);
    let side = |v: u32| {
        let d = dist(v);
        if d > ON {
            1i8
        } else if d < -ON {
            -1
        } else {
            0
        }
    };
    let base = mesh.vertex_count() as u32;
    let mut added: Vec<DVec3> = Vec::new();
    let mut cut_id: HashMap<(u32, u32), u32> = HashMap::new();
    let mut removed: Vec<u32> = Vec::new();
    let mut faces: Vec<Vec<u32>> = Vec::new();
    // The cut outline's bounds, for the cap fill's region.
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = DVec3::splat(f64::NEG_INFINITY);
    let on_plane = |q: DVec3, lo: &mut DVec3, hi: &mut DVec3| {
        *lo = lo.min(q);
        *hi = hi.max(q);
    };
    for f in (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f) && only.is_none_or(|s| s.contains(&(f as u32))))
    {
        let c = mesh.face(f);
        let m = c.len();
        let s: Vec<i8> = c.iter().map(|&v| side(v)).collect();
        if s.iter().all(|&x| x >= 0) {
            continue; // wholly on the kept side (or on the plane): unchanged
        }
        removed.push(f as u32);
        if s.iter().all(|&x| x <= 0) {
            continue; // wholly dropped
        }
        // Crossed: keep the part on the normal's side.
        let mut out: Vec<u32> = Vec::new();
        for i in 0..m {
            let (a, b) = (c[i], c[(i + 1) % m]);
            let (sa, sb) = (s[i], s[(i + 1) % m]);
            if sa >= 0 {
                out.push(a);
                if sa == 0 {
                    on_plane(at(a), &mut lo, &mut hi);
                }
            }
            if (sa > 0 && sb < 0) || (sa < 0 && sb > 0) {
                let k = (a.min(b), a.max(b));
                let id = *cut_id.entry(k).or_insert_with(|| {
                    let (da, db) = (dist(a), dist(b));
                    let q = at(a) + (at(b) - at(a)) * (da / (da - db));
                    let id = base + added.len() as u32;
                    added.push(q);
                    id
                });
                out.push(id);
                on_plane(added[(id - base) as usize], &mut lo, &mut hi);
            }
        }
        out.dedup();
        while out.len() >= 2 && out[0] == *out.last().unwrap() {
            out.pop();
        }
        if out.len() >= 3 {
            faces.push(out);
        }
    }
    let mut edit = Edit {
        removed,
        added_points: added
            .iter()
            .map(|q| [q.x as f32, q.y as f32, q.z as f32])
            .collect(),
        added_faces: faces,
        ..Edit::default()
    };
    if !cap || added.is_empty() {
        return edit;
    }
    // Cap the cut: the existing hole fill, over the cut's bounds, composed in.
    let mut work = mesh.clone();
    History::default().apply(&mut work, edit.clone());
    let eps = DVec3::splat(1e-3);
    let filled = super::fill::fill(&work, Some(&[(lo - eps, hi + eps)]), false);
    edit.removed.extend(filled.edit.removed);
    edit.added_points.extend(filled.edit.added_points);
    edit.added_faces.extend(filled.edit.added_faces);
    edit.moved.extend(filled.edit.moved);
    edit
}

#[cfg(test)]
mod tests {
    use super::*;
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
    fn a_plane_cut_keeps_one_side_and_caps() {
        let m = cube();
        let edit = plane_cut(
            &m,
            DVec3::new(0.5, 0.5, 0.5),
            DVec3::new(1.0, 0.0, 0.0),
            true,
            None,
        );
        assert!(!edit.added_faces.is_empty());
        assert_eq!(open_edges(&m, &edit), 0, "capped, closed");
    }

    #[test]
    fn a_plane_that_misses_changes_nothing() {
        let m = cube();
        let edit = plane_cut(
            &m,
            DVec3::new(-10.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            true,
            None,
        );
        assert!(edit.is_empty());
    }

    #[test]
    fn a_selection_only_cut_leaves_other_faces_whole() {
        let m = cube();
        // Only the z=0 side (faces 0 and 1); the X plane at x=0.5 crosses both.
        let only: HashSet<u32> = [0u32, 1].into_iter().collect();
        let edit = plane_cut(
            &m,
            DVec3::new(0.5, 0.5, 0.5),
            DVec3::new(1.0, 0.0, 0.0),
            false,
            Some(&only),
        );
        assert!(!edit.removed.is_empty(), "the selected faces are cut");
        assert!(
            edit.removed.iter().all(|f| only.contains(f)),
            "no unselected face is touched"
        );
    }
}
