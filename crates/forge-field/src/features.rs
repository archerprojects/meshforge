//! MeshForge — feature edges | v1.0.0 | Thursday 31 December 2026
//!
//! Detect folds on polygon sides only. Compare exact stored places for STL
//! seams, but keep manual marks on the original indexed edges. No welding.

use forge_mesh::{
    history::Edit,
    raw::{RawMesh, edge_key},
    select_ops::{face_normal, fold_angle},
    selection::face_edges,
};
use std::collections::HashSet;

/// One visible edge. Manual tags take display priority over group and angle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// An explicit edge mark.
    Tag,
    /// The endpoints belong to different sets of vertex groups.
    Group,
    /// Two incident faces meet at the requested angle or above.
    Fold,
}

/// Changes only real, selected sides in the active object. A second Tag
/// or Untag on the same selection makes no undo step.
pub fn tag_selected(mesh: &RawMesh, mark: bool) -> Edit {
    let mut edit = Edit::default();
    let obj = mesh.active_object();
    if !mesh.object_visible(obj) || mesh.object_locked(obj) || mesh.selected_edges().is_empty() {
        return edit;
    }
    let mut changed = HashSet::new();
    for f in 0..mesh.face_count() {
        if !mesh.face_visible(f) || mesh.object_of(f) != obj {
            continue;
        }
        for [a, b] in face_edges(mesh.face(f)) {
            if a != b
                && mesh.is_edge_selected(a, b)
                && mesh.is_feature(a, b) != mark
                && mesh.positions()[a as usize] != mesh.positions()[b as usize]
            {
                changed.insert([a, b]);
            }
        }
    }
    edit.toggled_features = changed.into_iter().collect();
    edit.toggled_features.sort_unstable();
    edit
}

/// Active-object features. Zero disables automatic angle detection.
/// A group threshold of zero includes every group transition, following
/// Quad Remesh's half-weight membership and Smooth Groups convention.
pub fn detect(mesh: &RawMesh, angle: f64, groups: Option<f64>) -> Vec<([u32; 2], Source)> {
    let obj = mesh.active_object();
    if !mesh.object_visible(obj) {
        return Vec::new();
    }
    let (places, _) = mesh.coincident_groups();
    let mut sides = Vec::new();
    let mut normals = Vec::new();
    for f in 0..mesh.face_count() {
        if !mesh.face_visible(f) || mesh.object_of(f) != obj {
            continue;
        }
        let row = normals.len() as u32;
        normals.push(face_normal(mesh, f as u32));
        for [a, b] in face_edges(mesh.face(f)) {
            let key = edge_key(places[a as usize], places[b as usize]);
            if key[0] != key[1] {
                sides.push((key, [a, b], row));
            }
        }
    }
    drop(places);
    sides.sort_unstable();
    let mut out = Vec::new();
    for incident in sides.chunk_by(|x, y| x.0 == y.0) {
        if let Some(&(_, edge, _)) = incident
            .iter()
            .find(|&&(_, [a, b], _)| mesh.is_feature(a, b))
        {
            out.push((edge, Source::Tag));
            continue;
        }
        let fold = match incident {
            [(_, _, i), (_, _, j)] if i != j => {
                let (a, b) = (normals[*i as usize], normals[*j as usize]);
                if !(a.length_squared() > 0. && b.length_squared() > 0.) {
                    continue;
                }
                Some(fold_angle(a, b))
            }
            [_] => None,
            // No unique pair of incident faces on a non-manifold edge.
            _ => continue,
        };
        if groups.is_some_and(|gate| fold.is_none_or(|d| d >= gate))
            && let Some(&(_, edge, _)) = incident.iter().find(|&&(_, [a, b], _)| {
                mesh.vertex_groups().iter().any(|g| {
                    let member = |v: u32| g.weight(v as usize).is_some_and(|w| w >= 0.5);
                    member(a) != member(b)
                })
            })
        {
            out.push((edge, Source::Group));
        } else if angle > 0. && fold.is_some_and(|d| d >= angle) {
            out.push((incident[0].1, Source::Fold));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, test_meshes::quad_box};

    fn folded(split: bool) -> RawMesh {
        let mut m = RawMesh::new("fold");
        for p in [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [0., 0., 0.],
            [1., 0., 0.],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(if split { &[5, 4, 3] } else { &[1, 0, 3] });
        m
    }

    #[test]
    fn sharp_edges_agree_with_select_and_support_stl() {
        let m = quad_box(2.);
        let mut found: Vec<_> = detect(&m, 90., None).into_iter().map(|x| x.0).collect();
        found.sort_unstable();
        assert_eq!(found, forge_mesh::select_ops::sharp_edges(&m, 90.));
        assert_eq!(found.len(), 12);
        for split in [true, false] {
            let m = folded(split);
            assert_eq!(detect(&m, 90., None), [([0, 1], Source::Fold)]);
            assert!(detect(&m, 91., None).is_empty());
            assert!(detect(&m, 0., None).is_empty());
        }
    }

    #[test]
    fn tags_survive_selection_and_undo_independently() {
        let mut m = folded(false);
        let mut h = History::default();
        m.set_edge_selected(1, 0, true);
        let edit = tag_selected(&m, true);
        assert_eq!(edit.toggled_features, [[0, 1]]);
        assert!(edit.keeps_shape());
        h.apply(&mut m, edit);
        assert!(tag_selected(&m, true).is_empty());
        assert_eq!(detect(&m, 45., None), [([0, 1], Source::Tag)]);
        let rev = h.feature_revision();
        h.apply(
            &mut m,
            Edit {
                toggled_edges: vec![[0, 1]],
                ..Default::default()
            },
        );
        assert_eq!(rev, h.feature_revision());
        assert!(m.is_feature(1, 0));
        assert!(h.undo(&mut m));
        let clear = tag_selected(&m, false);
        h.apply(&mut m, clear);
        assert_eq!(detect(&m, 45., None), [([0, 1], Source::Fold)]);
        assert!(h.undo(&mut m));
        assert!(m.is_feature(1, 0));
        assert!(h.redo(&mut m));
        assert!(!m.is_feature(0, 1));
        assert!(m.is_edge_selected(1, 0));
    }

    #[test]
    fn compaction_remaps_marks_and_skips_removed_faces() {
        let mut m = folded(true);
        for [a, b] in [[0, 2], [3, 4]] {
            m.set_edge_selected(a, b, true);
        }
        let mut h = History::default();
        let edit = tag_selected(&m, true);
        h.apply(&mut m, edit);
        m.set_removed(0, true);
        let packed = m.compacted();
        assert_eq!(packed.vertex_count(), 3);
        assert_eq!(m.packed_points(), [5, 4, 3]);
        assert_eq!(detect(&packed, 0., None), [([1, 2], Source::Tag)]);
    }

    #[test]
    fn groups_use_weight_and_angle() {
        let mut m = folded(false);
        m.insert_vertex_group(0, "A".into());
        m.set_weight(0, 0, Some(0.49));
        assert!(detect(&m, 0., Some(0.)).is_empty());
        m.set_weight(0, 0, Some(0.5));
        assert_eq!(detect(&m, 0., Some(90.)).len(), 3);
        assert_eq!(detect(&m, 0., Some(91.)).len(), 2);
        assert!(detect(&m, 0., None).is_empty());
    }

    #[test]
    fn excludes_nonmanifold_and_degenerate_folds() {
        let mut m = folded(false);
        m.add_face(&[0, 1, 3]);
        assert!(detect(&m, 1., None).iter().all(|(e, _)| *e != [0, 1]));
        m.set_removed(2, true);
        m.set_position(3, [2., 0., 0.]);
        assert!(detect(&m, 1., None).is_empty());
    }

    #[test]
    fn respects_active_object_lock_visibility_and_live_edges() {
        let mut m = folded(false);
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        for [a, b] in [[0, 2], [0, 3], [2, 3]] {
            m.set_edge_selected(a, b, true);
        }
        assert_eq!(tag_selected(&m, true).toggled_features, [[0, 2]]);
        assert!(detect(&m, 10., None).is_empty());
        m.set_object_locked(0, true);
        assert!(tag_selected(&m, true).is_empty());
        m.set_active_object(1);
        assert_eq!(tag_selected(&m, true).toggled_features, [[0, 3]]);
        m.set_object_visible(1, false);
        assert!(tag_selected(&m, true).is_empty());
        m.set_object_visible(1, true);
        m.set_removed(1, true);
        assert!(tag_selected(&m, true).is_empty());
    }
}
