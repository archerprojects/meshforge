//! MeshForge — selected edge dissolve | v1.0.0 | Thursday 31 December 2026

use super::{Sets, boundary_loop};
use crate::edge_edit;
use crate::make_face::choose_fan;
use forge_mesh::{history::Edit, raw::RawMesh};
use std::collections::BTreeMap;

/// Build one reversible edit. Never silently dissolve an unselected chord
/// or replace a seam point with another point at the same position.
pub fn dissolve(mesh: &RawMesh) -> Result<Edit, &'static str> {
    let pairs = edge_edit::selected_pairs(mesh)?;
    let mut sets = Sets((0..mesh.face_count() as u32).collect());
    let mut touched = Vec::new();
    for pair in pairs {
        let [i, j] = pair.faces;
        sets.join(i, j);
        touched.extend([i, j]);
    }
    touched.sort_unstable();
    touched.dedup();
    let mut groups = BTreeMap::new();
    for &f in &touched {
        let edges = groups.entry(sets.find(f)).or_insert_with(Vec::new);
        let face = mesh.face(f as usize);
        for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
            if !mesh.is_edge_selected(a, b) {
                edges.push((a, b));
            }
        }
    }
    use forge_mesh::selection::{self, Kind};
    let mut edit = selection::none(mesh, Kind::Edges).into_edit();
    edit.removed = touched;
    for edges in groups.values() {
        let mut ring =
            boundary_loop(edges).ok_or("Selection Must Leave One Simple Boundary Per Polygon")?;
        choose_fan(mesh, &mut ring).ok_or("Cannot Form A Nonoverlapping Polygon")?;
        edit.added_faces.push(ring);
    }
    edge_edit::validated_mesh(mesh, &edit)?;
    Ok(edit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, topology::Topology};

    fn patch() -> RawMesh {
        let mut m = RawMesh::new("patch");
        for p in [
            [0., 0., 0.],
            [1., 0., 0.],
            [2., 1., 0.],
            [1., 2., 0.],
            [0., 1., 0.],
        ] {
            m.add_vertex_with_density(p, 1.25);
        }
        for i in 1..4 {
            m.add_face(&[0, i, i + 1]);
        }
        m.set_edge_selected(0, 2, true);
        m
    }

    #[test]
    fn dissolve_only_selected_diagonal_and_restore_attributes() {
        let mut m = patch();
        m.set_point_selected(0, true);
        m.set_point_selected(2, true);
        m.insert_vertex_group(0, "group".into());
        m.set_weight(0, 2, Some(0.75));
        let before = m.clone();
        let mut history = History::default();
        let edit = dissolve(&m).unwrap();
        assert_eq!(edit.removed, [0, 1]);
        history.apply(&mut m, edit);
        assert_eq!(m.face(3), [0, 1, 2, 3]);
        assert!(m.is_live(2));
        assert_eq!(m.selected_point_count(), 0);
        assert!(m.selected_edges().is_empty());
        assert_eq!(m.vertex_groups(), before.vertex_groups());
        assert_eq!(m.density(2), before.density(2));
        let after = m.clone();
        assert!(history.undo(&mut m));
        assert_eq!(m, before);
        assert!(history.redo(&mut m));
        assert_eq!(m, after);
    }

    #[test]
    fn dissolve_chain_into_ngon() {
        let mut m = patch();
        m.set_edge_selected(0, 3, true);
        assert_eq!(dissolve(&m).unwrap().added_faces, [vec![0, 1, 2, 3, 4]]);
    }

    #[test]
    fn reject_boundary_missing_locked_cross_object_and_feature_edges() {
        let mut m = patch();
        for b in [1, 4, 99] {
            m.set_edge_selected(0, b, true);
            assert!(dissolve(&m).is_err());
            m.set_edge_selected(0, b, false);
        }
        m.set_object_locked(0, true);
        assert!(dissolve(&m).is_err());
        m.set_object_locked(0, false);
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        assert!(dissolve(&m).is_err());
        m.set_object_of(1, 0);
        assert!(dissolve(&m).is_ok());
        History::default().apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 2]],
                ..Edit::default()
            },
        );
        assert!(dissolve(&m).is_err());
    }

    #[test]
    fn refuse_seam_and_bad_topology() {
        let mut m = patch();
        m.set_removed(0, true);
        let split = m.add_vertex_with_density(m.positions()[0], 2.);
        m.add_face(&[split, 1, 2]);
        assert!(Topology::promote(&m).is_ok());
        assert!(dissolve(&m).is_err());
        m.set_removed(0, false);
        assert!(dissolve(&m).is_err());
    }

    #[test]
    fn reject_crossing_boundary_and_unselected_chord() {
        let m = patch();
        assert!(choose_fan(&m, &mut [0, 2, 4, 1, 3]).is_none());
        let mut m = RawMesh::new("disk");
        for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0.25, 0.25, 0.]] {
            m.add_vertex(p);
        }
        for i in 0..3 {
            m.add_face(&[i, (i + 1) % 3, 3]);
        }
        m.set_edge_selected(0, 3, true);
        m.set_edge_selected(1, 3, true);
        assert!(dissolve(&m).is_err());
        m.set_edge_selected(2, 3, true);
        assert_eq!(dissolve(&m).unwrap().added_faces, [vec![0, 1, 2]]);
    }
}
