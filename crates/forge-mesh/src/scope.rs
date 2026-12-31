//! MeshForge — scope to the active object | v1.0.0 | Thursday 31 December 2026
//!
//! A geometry tool, a Fuse step or the Inspector dots act on the active
//! object alone (§2 item 26). The object is pulled out as a standalone
//! [`RawMesh`] with its **own** points — a point it shares with another
//! object (only along a Separate Selection cut) is copied — so an edit never
//! moves another object's surface: the shared seam simply opens. The op runs
//! on that sub-mesh, and its [`Edit`] is **lifted** back onto the full mesh,
//! staying one undo step.
//!
//! The sub-mesh carries the object's selection and its vertex groups —
//! weights and locks — so a scoped Remesh (Hold, Selected), Thicken, Smooth,
//! Decimate or Transform reads them as it would on the object standing alone.
//! A measurement taken on the sub-mesh (one value per face or per point) is
//! spread back to the full mesh's numbering by [`Scoped::full_face_array`]
//! and [`Scoped::full_point_array`]. The lift is cost-proportional to the op: a private
//! point moves in place, a face is removed by index, added points and faces
//! are renumbered. Only a point shared with another object and moved costs
//! more — it is split off and the active faces around it re-added.

use std::collections::{HashMap, HashSet};

use crate::history::Edit;
use crate::objects::faces_of;
use crate::raw::RawMesh;

/// The active object pulled out as a standalone mesh, with the maps back to
/// the full mesh for [`Scoped::lift`].
pub struct Scoped {
    /// The active object as its own single-object mesh.
    mesh: RawMesh,
    /// Each original sub point's index in the full mesh.
    point_full: Vec<u32>,
    /// Each sub face's index in the full mesh.
    face_full: Vec<u32>,
    /// Whether each original sub point's full point is used by a live face of
    /// another object (so moving it must split, not drag the other object).
    shared: Vec<bool>,
}

/// Pulls object `object`'s live faces out of `mesh` as a standalone mesh.
/// `None` when the object has no live face.
pub fn extract(mesh: &RawMesh, object: u32) -> Option<Scoped> {
    let faces = faces_of(mesh, object);
    if faces.is_empty() {
        return None;
    }
    // Full points used by a live face of any *other* object.
    let mut used_by_other = vec![false; mesh.vertex_count()];
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f) && mesh.object_of(f) != object) {
        for &c in mesh.face(f) {
            used_by_other[c as usize] = true;
        }
    }
    let mut sub = RawMesh::new(mesh.name.clone());
    for grp in mesh.vertex_groups() {
        let at = sub.vertex_groups().len();
        sub.insert_vertex_group(at, grp.name.clone());
        sub.set_vertex_group_locked(at, grp.locked);
    }
    let mut sub_of: HashMap<u32, u32> = HashMap::new();
    let mut point_full: Vec<u32> = Vec::new();
    let mut shared: Vec<bool> = Vec::new();
    let mut face_full: Vec<u32> = Vec::new();
    for &f in &faces {
        let corners = mesh.face(f as usize);
        let mut sc: Vec<u32> = Vec::with_capacity(corners.len());
        for &p in corners {
            let s = match sub_of.get(&p) {
                Some(&s) => s,
                None => {
                    let s =
                        sub.add_vertex_with_density(mesh.positions()[p as usize], mesh.density(p));
                    sub_of.insert(p, s);
                    point_full.push(p);
                    shared.push(used_by_other[p as usize]);
                    sub.set_point_selected(s as usize, mesh.is_point_selected(p as usize));
                    s
                }
            };
            sc.push(s);
        }
        if sub.add_face(&sc) {
            let sf = sub.face_count() - 1;
            sub.set_selected(sf, mesh.is_selected(f as usize));
            face_full.push(f);
        }
    }
    // Group weights, once every sub point is numbered.
    for (g, grp) in mesh.vertex_groups().iter().enumerate() {
        for (s, &p) in point_full.iter().enumerate() {
            if let Some(w) = grp.weight(p as usize) {
                sub.set_weight(g, s, Some(w));
            }
        }
    }
    // Selected edges wholly inside the object.
    for &[a, b] in mesh.selected_edges() {
        if let (Some(&sa), Some(&sb)) = (sub_of.get(&a), sub_of.get(&b)) {
            sub.set_edge_selected(sa, sb, true);
        }
    }
    Some(Scoped {
        mesh: sub,
        point_full,
        face_full,
        shared,
    })
}

impl Scoped {
    /// The active object as a standalone single-object mesh, for an op to run
    /// on.
    pub fn mesh(&self) -> &RawMesh {
        &self.mesh
    }

    /// A full-mesh per-face array (one value per face) cut down to the
    /// sub-mesh's faces, in its order — for an op that takes one, such as
    /// Remesh's row per face.
    pub fn sub_face_array<T: Copy>(&self, full: &[T]) -> Vec<T> {
        self.face_full.iter().map(|&f| full[f as usize]).collect()
    }

    /// A per-face array measured on [`Self::mesh`] spread to the full mesh's
    /// numbering, `len` faces long: each sub face's value at its full face,
    /// `fill` everywhere else (another object's faces, removed faces).
    pub fn full_face_array<T: Copy>(&self, sub: &[T], len: usize, fill: T) -> Vec<T> {
        let mut out = vec![fill; len];
        for (sf, &f) in self.face_full.iter().enumerate() {
            if let Some(&v) = sub.get(sf) {
                out[f as usize] = v;
            }
        }
        out
    }

    /// A per-point array measured on [`Self::mesh`] spread to the full mesh's
    /// numbering, `len` points long: each original sub point's value at its
    /// full point, `fill` everywhere else. A seam point shared with another
    /// object takes the active object's value.
    pub fn full_point_array<T: Copy>(&self, sub: &[T], len: usize, fill: T) -> Vec<T> {
        let mut out = vec![fill; len];
        for (sp, &p) in self.point_full.iter().enumerate() {
            if let Some(&v) = sub.get(sp) {
                out[p as usize] = v;
            }
        }
        out
    }

    /// Lifts `edit` — computed on [`Self::mesh`] — back onto `full`, the mesh
    /// this was extracted from, unchanged since. The result touches only the
    /// active object; another object's faces and points are never moved.
    pub fn lift(&self, full: &RawMesh, edit: &Edit) -> Edit {
        let k = self.point_full.len();
        let base_p = full.vertex_count() as u32;
        let mut out = Edit::default();

        // 1. The op's own added points keep their order: sub point k+j → the
        //    j-th added full point at base_p + j.
        out.added_points.extend(edit.added_points.iter().copied());

        // 2. Moves. A private point moves in place; a shared point splits to a
        //    new full point; a point the op added then moved takes its final
        //    position.
        let mut split: HashMap<u32, u32> = HashMap::new();
        for &(s, old, new) in &edit.moved {
            if (s as usize) < k {
                if self.shared[s as usize] {
                    let full_p = base_p + out.added_points.len() as u32;
                    split.insert(s, full_p);
                    out.added_points.push(new);
                } else {
                    out.moved.push((self.point_full[s as usize], old, new));
                }
            } else {
                let j = (s - k as u32) as usize;
                out.added_points[j] = new;
            }
        }

        let full_point = |s: u32| -> u32 {
            if (s as usize) < k {
                match split.get(&s) {
                    Some(&f) => f,
                    None => self.point_full[s as usize],
                }
            } else {
                base_p + (s - k as u32)
            }
        };

        // 3. Removed faces.
        let removed: HashSet<u32> = edit.removed.iter().copied().collect();
        for &rf in &edit.removed {
            if (rf as usize) < self.face_full.len() {
                out.removed.push(self.face_full[rf as usize]);
            }
        }

        // 4. Faces around a split point: remove the original, re-add it onto
        //    the split point, so the active object keeps its own copy.
        if !split.is_empty() {
            for f in 0..self.face_full.len() as u32 {
                if removed.contains(&f) {
                    continue;
                }
                let corners = self.mesh.face(f as usize);
                if corners.iter().any(|c| split.contains_key(c)) {
                    out.removed.push(self.face_full[f as usize]);
                    out.added_faces
                        .push(corners.iter().map(|&c| full_point(c)).collect());
                }
            }
        }

        // 5. The op's added faces.
        for face in &edit.added_faces {
            out.added_faces
                .push(face.iter().map(|&c| full_point(c)).collect());
        }

        // 6. Selection flips, on original elements.
        for &tf in &edit.toggled {
            if (tf as usize) < self.face_full.len() {
                out.toggled.push(self.face_full[tf as usize]);
            }
        }
        for &tp in &edit.toggled_points {
            out.toggled_points.push(full_point(tp));
        }
        for &[a, b] in &edit.toggled_edges {
            out.toggled_edges.push([full_point(a), full_point(b)]);
        }

        // 7. Weights carry the object's own groups (same order), so the group
        //    indices hold; only the point is remapped.
        for &(g, p, before, after) in &edit.reweighted {
            out.reweighted.push((g, full_point(p), before, after));
        }
        out.group_changes = edit.group_changes.clone();
        out.object_changes = edit.object_changes.clone();
        out
    }
}

/// Runs `run` on the active object alone and lifts its [`Edit`] back onto
/// `mesh`; or runs it on the whole `mesh` when there is nothing to scope (one
/// object, or the active object has no live face). Use this for an op that
/// returns an `Edit`; for one with another result, call [`extract`] and
/// [`Scoped::lift`] directly.
pub fn scoped_edit(mesh: &RawMesh, run: impl FnOnce(&RawMesh) -> Edit) -> Edit {
    match scope_target(mesh) {
        Some(object) => match extract(mesh, object) {
            Some(s) => {
                let e = run(s.mesh());
                s.lift(mesh, &e)
            }
            None => run(mesh),
        },
        None => run(mesh),
    }
}

/// The object to scope to — the active one — or `None` when there is nothing
/// to scope: a single object, or the active object empty of live faces.
pub fn scope_target(mesh: &RawMesh) -> Option<u32> {
    if mesh.object_count() <= 1 {
        return None;
    }
    let active = mesh.active_object();
    (faces_of(mesh, active).len() < mesh.live_face_count()).then_some(active)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::history::History;

    /// Two triangles sharing an edge (points 1–2), plus a detached triangle,
    /// split into two objects: object 0 keeps faces 0–1, object 1 takes the
    /// detached face 2. Points 1 and 2 belong to object 0 only.
    fn two_objects() -> RawMesh {
        let mut m = RawMesh::new("t");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [5.0, 0.0, 0.0],
            [6.0, 0.0, 0.0],
            [5.0, 1.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]); // object 0
        m.add_face(&[1, 3, 2]); // object 0
        m.add_face(&[4, 5, 6]); // object 1 (detached)
        m.insert_object(1, "B".into());
        m.set_object_of(2, 1);
        m
    }

    #[test]
    fn extract_takes_only_the_active_object() {
        let m = two_objects();
        let s = extract(&m, 0).unwrap();
        assert_eq!(s.mesh().live_face_count(), 2);
        assert_eq!(s.mesh().object_count(), 1);
        // Object 0 uses points 0,1,2,3 — four points, none shared with object 1.
        assert_eq!(s.point_full.len(), 4);
        assert!(s.shared.iter().all(|&x| !x), "disconnected: nothing shared");
    }

    #[test]
    fn lift_moves_a_private_point_in_place() {
        let m = two_objects();
        let s = extract(&m, 0).unwrap();
        // Move sub point for full point 0 (the first sub point).
        let sp = s.point_full.iter().position(|&p| p == 0).unwrap() as u32;
        let e = Edit {
            moved: vec![(sp, [0.0, 0.0, 0.0], [0.0, 0.0, 9.0])],
            ..Edit::default()
        };
        let lifted = s.lift(&m, &e);
        assert_eq!(lifted.moved, vec![(0u32, [0.0, 0.0, 0.0], [0.0, 0.0, 9.0])]);
        assert!(
            lifted.added_points.is_empty(),
            "no split for a private point"
        );
    }

    #[test]
    fn scoped_edit_leaves_the_other_object_untouched() {
        let mut m = two_objects();
        let before: Vec<[f32; 3]> = m.positions().to_vec();
        // A scoped op that moves object 0's first live point up by 1.
        let edit = scoped_edit(&m, |sub| {
            let p = sub.face(0)[0];
            let old = sub.positions()[p as usize];
            let new = [old[0], old[1], old[2] + 1.0];
            Edit {
                moved: vec![(p, old, new)],
                ..Edit::default()
            }
        });
        History::default().apply(&mut m, edit);
        // Object 1's points (4,5,6) are unchanged.
        for p in [4usize, 5, 6] {
            assert_eq!(m.positions()[p], before[p], "object 1 point {p} moved");
        }
    }

    #[test]
    fn a_shared_point_splits_and_spares_the_other_object() {
        // One strip of two triangles, cut into two objects along the shared
        // edge (points 1–2), which both objects then use.
        let mut m = RawMesh::new("seam");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]); // object 0
        m.add_face(&[1, 3, 2]); // object 1 below
        m.insert_object(1, "B".into());
        m.set_object_of(1, 1);
        // Object 0 shares points 1 and 2 with object 1.
        let s = extract(&m, 0).unwrap();
        let shared_subpoint = s.point_full.iter().position(|&p| p == 1).unwrap() as u32;
        assert!(s.shared[shared_subpoint as usize], "point 1 is shared");
        let old = m.positions()[1];
        let new = [old[0], old[1], old[2] + 2.0];
        let e = Edit {
            moved: vec![(shared_subpoint, old, new)],
            ..Edit::default()
        };
        let lifted = s.lift(&m, &e);
        assert!(
            lifted.moved.is_empty(),
            "a shared point does not move in place"
        );
        assert_eq!(lifted.added_points, vec![new], "it splits to a new point");
        // Object 0's face (face 0) is re-added onto the split point.
        assert_eq!(lifted.removed, vec![0u32]);
        assert_eq!(lifted.added_faces.len(), 1);
        let np = m.vertex_count() as u32;
        assert!(
            lifted.added_faces[0].contains(&np),
            "the re-added face uses the split point"
        );
        // Apply it: object 1's face still uses the original point 1, unmoved.
        let mut m2 = m.clone();
        History::default().apply(&mut m2, lifted);
        assert_eq!(m2.positions()[1], old, "object 1 keeps the seam point");
        assert_eq!(
            m2.positions()[np as usize],
            new,
            "object 0 has the moved copy"
        );
    }

    #[test]
    fn scoped_density_follows_the_source_point() {
        let mut m = two_objects();
        m.set_density(0, 0.875);
        let s = extract(&m, 0).unwrap();
        assert!(s.point_full.contains(&0));
        for (i, &v) in s.point_full.iter().enumerate() {
            assert_eq!(s.mesh().density(i as u32), m.density(v));
        }
    }

    #[test]
    fn a_locked_group_stays_locked_in_the_sub_mesh() {
        let mut m = two_objects();
        let g = m.insert_vertex_group(0, "hold".into());
        m.set_weight(g, 0, Some(1.0));
        m.set_vertex_group_locked(g, true);
        let s = extract(&m, 0).unwrap();
        let sub = &s.mesh().vertex_groups()[g];
        assert!(sub.locked, "the lock is carried");
        let sp = s.point_full.iter().position(|&p| p == 0).unwrap();
        assert_eq!(sub.weight(sp), Some(1.0));
    }

    #[test]
    fn measurements_spread_back_to_the_full_numbering() {
        let m = two_objects();
        let s = extract(&m, 0).unwrap();
        let faces = s.full_face_array(&[1.0, 2.0], m.face_count(), f64::NAN);
        assert_eq!(&faces[..2], &[1.0, 2.0]);
        assert!(faces[2].is_nan(), "object 1's face is left at the fill");
        let sub_points: Vec<f64> = (0..s.point_full.len()).map(|i| i as f64).collect();
        let points = s.full_point_array(&sub_points, m.vertex_count(), f64::NAN);
        for (sp, &p) in s.point_full.iter().enumerate() {
            assert_eq!(points[p as usize], sp as f64);
        }
        for p in [4usize, 5, 6] {
            assert!(
                points[p].is_nan(),
                "object 1's point {p} is left at the fill"
            );
        }
    }

    #[test]
    fn scope_target_skips_a_single_object() {
        let mut m = RawMesh::new("one");
        for p in [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        assert_eq!(scope_target(&m), None, "one object: nothing to scope");
    }

    #[test]
    fn lift_renumbers_added_points_and_faces() {
        let m = two_objects();
        let s = extract(&m, 0).unwrap();
        let np = m.vertex_count() as u32;
        // The op adds one point and one face using it with two existing points.
        let e = Edit {
            added_points: vec![[2.0, 2.0, 0.0]],
            added_faces: vec![vec![0, 1, 4]], // sub points 0,1 existing; 4 is the added one (k=4)
            ..Edit::default()
        };
        let lifted = s.lift(&m, &e);
        assert_eq!(lifted.added_points, vec![[2.0, 2.0, 0.0]]);
        // sub 0 → full point_full[0]; sub 1 → point_full[1]; sub 4 → np.
        let f = &lifted.added_faces[0];
        assert_eq!(f[0], s.point_full[0]);
        assert_eq!(f[1], s.point_full[1]);
        assert_eq!(f[2], np, "the added point got the next full index");
    }
}
