//! MeshForge — Delete and Erase and Fill | v1.0.0 | Thursday 31 December 2026
//!
//! Delete leaves the opening unfilled. Erase and Fill deletes a region
//! and fills the opening it leaves (production notes
//! §4.7, M07): the patch is blended to the surrounding surface (Faired) or
//! flat. The fill is the existing hole fill ([`super::fill`]), confined by the
//! erased area's bounds so only the new opening is closed, composed into one
//! edit (as [`super::plane_cut`]'s cap is).
//!
//! Acts on the faces it is given (the selection); whole active object.
//!
//! The result is an [`Edit`] for the undo history.

use forge_geom::DVec3;
use forge_mesh::history::{Edit, History};
use forge_mesh::raw::RawMesh;
use forge_mesh::selection::{Kind, face_edges};
use std::collections::HashSet;

/// Remove selected faces or the faces incident to selected edges or points.
/// RawMesh has no independent wire edges. As for Weld, unused point slots
/// remain for Undo and are dropped when packing the mesh.
pub fn delete_selected(mesh: &RawMesh, kind: Kind) -> Result<Edit, &'static str> {
    let object = mesh.active_object();
    if mesh.object_locked(object) || !mesh.object_visible(object) {
        return Err("Unlock And Show The Active Object First");
    }
    let mut edit = Edit::default();
    let mut points = HashSet::new();
    let mut edges = HashSet::new();
    let mut tags = HashSet::new();
    let live = || (0..mesh.face_count()).filter(|&f| mesh.is_live(f));
    for f in live().filter(|&f| mesh.object_of(f) == object) {
        let c = mesh.face(f);
        let hit = match kind {
            Kind::Faces => mesh.is_selected(f),
            Kind::Edges => face_edges(c).any(|[a, b]| mesh.is_edge_selected(a, b)),
            Kind::Vertices => c.iter().any(|&p| mesh.is_point_selected(p as usize)),
        };
        if !hit {
            continue;
        }
        edit.removed.push(f as u32);
        if mesh.is_selected(f) {
            edit.toggled.push(f as u32);
        }
        points.extend(
            c.iter()
                .copied()
                .filter(|&p| mesh.is_point_selected(p as usize)),
        );
        for [a, b] in face_edges(c) {
            if mesh.is_edge_selected(a, b) {
                edges.insert([a, b]);
            }
            if mesh.is_feature(a, b) {
                tags.insert([a, b]);
            }
        }
    }
    if edit.removed.is_empty() {
        return Err("Select Geometry On The Active Object");
    }

    // Preserve marks still supported by surviving faces, including the
    // other side of a Separate Selection seam. Both lists are in face order.
    let mut gone = edit.removed.iter().copied().peekable();
    for f in live() {
        if gone.next_if_eq(&(f as u32)).is_some() {
            continue;
        }
        if points.is_empty() && edges.is_empty() && tags.is_empty() {
            break;
        }
        let c = mesh.face(f);
        let selected_face = mesh.is_selected(f);
        for [a, b] in face_edges(c) {
            tags.remove(&[a, b]);
            let keep = match kind {
                Kind::Faces => selected_face,
                Kind::Edges => mesh.is_edge_selected(a, b),
                Kind::Vertices => true,
            };
            if keep {
                edges.remove(&[a, b]);
                points.remove(&a);
                points.remove(&b);
            }
        }
    }
    edit.toggled_points = points.into_iter().collect();
    edit.toggled_edges = edges.into_iter().collect();
    edit.toggled_features = tags.into_iter().collect();
    edit.toggled_points.sort_unstable();
    edit.toggled_edges.sort_unstable();
    edit.toggled_features.sort_unstable();
    Ok(edit)
}

/// Erases `faces` from `mesh` and fills the opening, blended to the surround
/// when `faired`, else flat. The fill is confined to the erased area's bounds.
/// Returns the edit.
pub fn erase_and_fill(mesh: &RawMesh, faces: &[u32], faired: bool) -> Edit {
    let erase: Vec<u32> = faces
        .iter()
        .copied()
        .filter(|&f| (f as usize) < mesh.face_count() && mesh.is_live(f as usize))
        .collect();
    if erase.is_empty() {
        return Edit::default();
    }
    // The erased faces' bounds, for the fill's region.
    let p = mesh.positions();
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = DVec3::splat(f64::NEG_INFINITY);
    for &f in &erase {
        for &v in mesh.face(f as usize) {
            let q = p[v as usize];
            let q = DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]));
            lo = lo.min(q);
            hi = hi.max(q);
        }
    }
    let mut edit = Edit {
        removed: erase,
        ..Edit::default()
    };
    // Fill the opening: the existing hole fill over the erased bounds, composed
    // in, as the Plane Cut cap is.
    let mut work = mesh.clone();
    History::default().apply(&mut work, edit.clone());
    let eps = DVec3::splat(1e-3);
    let filled = super::fill::fill(&work, Some(&[(lo - eps, hi + eps)]), faired);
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
        // Face 0 and 1 are the z=0 side (0,2,1) and (0,3,2).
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

    use forge_mesh::selection::{self, Found, Mode};

    fn select(m: &mut RawMesh, found: Found) {
        let edit = selection::change(m, &found, Mode::Set).into_edit();
        History::default().apply(m, edit);
    }

    #[test]
    fn delete_uses_only_the_primary_selection_and_undo_restores_all_marks() {
        for (found, removed, boundary) in [
            (Found::Faces(vec![0]), vec![0], 3),
            (Found::Edges(vec![[0, 2]]), vec![0, 1], 4),
            (Found::Points(vec![0]), vec![0, 1, 4, 5, 10, 11], 6),
        ] {
            let mut m = cube();
            let kind = found.kind();
            select(&mut m, found);
            m.insert_vertex_group(0, "group".into());
            m.set_weight(0, 2, Some(0.8));
            let before = m.clone();
            let edit = delete_selected(&m, kind).unwrap();
            assert_eq!(edit.removed, removed);
            assert!(edit.added_faces.is_empty());
            assert_eq!(open_edges(&m, &edit), boundary);
            let mut h = History::default();
            h.apply(&mut m, edit);
            assert_eq!(m.live_face_count(), 12 - removed.len());
            assert_eq!(m.vertex_groups(), before.vertex_groups());
            assert_eq!(m.selected_count(), 0);
            assert_eq!(m.selected_point_count(), 0);
            assert!(m.selected_edges().is_empty());
            let after = m.clone();
            assert!(h.undo(&mut m));
            assert_eq!(m, before);
            assert!(!h.can_undo());
            assert!(h.redo(&mut m));
            assert_eq!(m, after);
        }
    }

    #[test]
    fn delete_keeps_shared_tags_and_clears_only_vanished_edges() {
        let mut m = cube();
        select(&mut m, Found::Faces(vec![0, 1]));
        let mut h = History::default();
        h.apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 1], [0, 2]],
                ..Edit::default()
            },
        );
        let before = m.clone();
        let edit = delete_selected(&m, Kind::Faces).unwrap();
        assert_eq!(edit.toggled_features, [[0, 2]]);
        h.apply(&mut m, edit);
        assert!(m.is_feature(0, 1));
        assert!(!m.is_feature(0, 2));
        assert!(h.undo(&mut m));
        assert_eq!(m, before);
    }

    #[test]
    fn delete_preserves_other_objects_even_on_shared_edges() {
        for found in [
            Found::Faces(vec![0, 1]),
            Found::Edges(vec![[0, 2]]),
            Found::Points(vec![0]),
        ] {
            let mut m = cube();
            m.insert_object(1, "protected".into());
            m.set_object_of(1, 1);
            let kind = found.kind();
            select(&mut m, found);
            m.set_object_locked(1, true);
            m.set_object_visible(1, false);
            let edit = delete_selected(&m, kind).unwrap();
            assert!(edit.removed.contains(&0));
            assert!(!edit.removed.contains(&1));
            History::default().apply(&mut m, edit);
            assert!(m.is_live(1));
            assert!(m.is_point_selected(0));
            if kind != Kind::Vertices {
                assert!(m.is_edge_selected(0, 2));
            }
            if kind == Kind::Faces {
                assert!(m.is_selected(1));
            }
            assert!(delete_selected(&m, kind).is_err());
        }
    }

    #[test]
    fn delete_rejects_empty_locked_hidden_and_removed_targets() {
        let mut m = cube();
        assert!(delete_selected(&m, Kind::Faces).is_err());
        select(&mut m, Found::Faces(vec![0]));
        m.set_object_locked(0, true);
        assert!(delete_selected(&m, Kind::Faces).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(delete_selected(&m, Kind::Faces).is_err());
        m.set_object_visible(0, true);
        m.set_removed(0, true);
        assert!(delete_selected(&m, Kind::Faces).is_err());
    }

    #[test]
    fn delete_boundary_edge_and_pack_only_the_remaining_polygon() {
        let mut m = cube();
        for f in 2..12 {
            m.set_removed(f, true);
        }
        select(&mut m, Found::Edges(vec![[0, 1]]));
        let edit = delete_selected(&m, Kind::Edges).unwrap();
        assert_eq!(edit.removed, [0]);
        History::default().apply(&mut m, edit);
        let packed = m.compacted();
        assert_eq!(packed.face_count(), 1);
        assert_eq!(packed.vertex_count(), 3);
        assert_eq!(packed.positions()[1], m.positions()[3]);
    }

    #[test]
    fn erasing_a_side_and_filling_closes_it() {
        let m = cube();
        // Erase the z=0 side (faces 0 and 1), leaving a square hole.
        let edit = erase_and_fill(&m, &[0, 1], false);
        assert!(!edit.added_faces.is_empty());
        assert_eq!(open_edges(&m, &edit), 0, "the opening is filled, closed");
    }

    #[test]
    fn faired_also_closes() {
        let m = cube();
        let edit = erase_and_fill(&m, &[0, 1], true);
        assert!(!edit.added_faces.is_empty());
        assert_eq!(open_edges(&m, &edit), 0, "faired patch closes the opening");
    }

    #[test]
    fn an_empty_selection_does_nothing() {
        let m = cube();
        assert!(erase_and_fill(&m, &[], false).is_empty());
    }
}
