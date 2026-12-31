//! MeshForge — Rotate Edge | v1.0.0 | Thursday 31 December 2026
use crate::edge_edit::{self, Pair};
use forge_geom::{
    DVec2, DVec3,
    predicates::{Turn, orient2d},
};
use forge_mesh::{
    history::Edit,
    raw::{RawMesh, edge_key},
    selection::{self, Found, Mode},
};
use std::collections::HashSet;

/// Advance both ends one step along the wound perimeter of each pair.
/// The replacement stays selected so repeated clicks cycle the diagonals.
/// Reject the entire edit if two operations depend on the same face.
pub fn rotate_edge(mesh: &RawMesh) -> Result<Edit, &'static str> {
    let pairs = edge_edit::selected_pairs(mesh)?;
    let mut used = HashSet::new();
    let mut replacements = Vec::with_capacity(pairs.len());
    let mut edit = Edit::default();
    for Pair {
        faces,
        edge: [a, b],
    } in pairs
    {
        if !faces.iter().all(|&f| used.insert(f)) {
            return Err("Select Edges That Do Not Share A Face");
        }
        let [first, second] = faces.map(|f| mesh.face(f as usize));
        if ![first, second].iter().all(|f| matches!(f.len(), 3 | 4)) {
            return Err("Rotate Edge Requires Triangles Or Quads");
        }
        // Walk b..a on the first face, then a..b on the second, skipping
        // the shared side. Keep the two original polygon sizes.
        let mut ring = Vec::with_capacity(6);
        for (face, start) in [(first, b), (second, a)] {
            let index = face.iter().position(|&p| p == start).unwrap();
            ring.extend(
                face.iter()
                    .cycle()
                    .skip(index)
                    .take(face.len() - 1)
                    .copied(),
            );
        }
        if ring.iter().enumerate().any(|(i, p)| ring[..i].contains(p)) {
            return Err("Faces Must Share Only One Edge");
        }
        let cut = first.len() - 1;
        ring.rotate_left(1);
        let diagonal = edge_key(ring[0], ring[cut]);
        if mesh.is_feature(diagonal[0], diagonal[1]) {
            return Err("Replacement Edge Is Protected");
        }
        ring.push(ring[0]);
        let mut left = ring[..=cut].to_vec();
        let mut right = ring[cut..].to_vec();
        check_geometry(mesh, [first, second], [&mut left, &mut right])?;
        edit.removed.extend(faces);
        edit.added_faces.extend([left, right]);
        replacements.push(diagonal);
    }
    // Re-promotion also rejects an existing diagonal, including a coincident
    // edge with different raw point IDs or one created by another pair.
    let trial = edge_edit::validated_mesh(mesh, &edit)?;
    let flips = selection::change(&trial, &Found::Edges(replacements), Mode::Set);
    edit.toggled_edges = flips.edges;
    edit.toggled_points = flips.points;
    edit.toggled = flips.faces;
    Ok(edit)
}

// Both new fans must face the original patch and cover opposite sides of
// the new diagonal. Try the other quad fan for a collinear first corner.
fn check_geometry(
    mesh: &RawMesh,
    old: [&[u32]; 2],
    new: [&mut [u32]; 2],
) -> Result<(), &'static str> {
    let pos = |i: u32| DVec3::from_array(mesh.positions()[i as usize].map(f64::from));
    let area = |a, b, c| (pos(b) - pos(a)).cross(pos(c) - pos(a));
    let normals = old.map(|f| {
        f[1..]
            .windows(2)
            .map(|w| area(f[0], w[0], w[1]))
            .sum::<DVec3>()
            .normalize_or_zero()
    });
    if normals[0].dot(normals[1]) <= 0.0 {
        return Err("Cannot Rotate Across A Sharp Fold");
    }
    let normal = normals[0] + normals[1];
    let axis = normal.abs().max_position();
    let project = |i| {
        let v = pos(i);
        DVec2::new(v[(axis + 1) % 3], v[(axis + 2) % 3])
    };
    let forward = if normal[axis] > 0.0 {
        Turn::Left
    } else {
        Turn::Right
    };
    let sound = |a, b, c| {
        orient2d(project(a), project(b), project(c)) == forward && area(a, b, c).dot(normal) > 0.
    };
    for face in new {
        let end = face[face.len() - 1];
        if !face[1..face.len() - 1]
            .iter()
            .all(|&p| sound(end, face[0], p))
        {
            return Err("Rotation Would Cross The Boundary Or Collapse A Face");
        }
        let fan_ok = |f: &[u32]| f[1..].windows(2).all(|w| sound(f[0], w[0], w[1]));
        if !fan_ok(face) {
            face.rotate_left(1);
            if !fan_ok(face) {
                return Err("Rotation Would Invert A Face");
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, topology::Topology};

    fn patch(points: &[[f32; 3]], cut: u32) -> RawMesh {
        let mut m = RawMesh::new("pair");
        for &p in points {
            m.add_vertex_with_density(p, 1.25);
        }
        m.add_face(&(0..=cut).collect::<Vec<_>>());
        m.add_face(&(cut..points.len() as u32).chain([0]).collect::<Vec<_>>());
        m.set_edge_selected(0, cut, true);
        m
    }

    fn square() -> RawMesh {
        patch(&[[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]], 2)
    }

    #[test]
    fn triangle_flip_preserves_attributes_and_selection_history() {
        let mut m = square();
        m.set_point_selected(0, true);
        m.set_point_selected(2, true);
        m.insert_vertex_group(0, "paint".into());
        m.set_weight(0, 2, Some(0.375));
        let mut h = History::default();
        h.apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 1]],
                ..Edit::default()
            },
        );
        let before = m.clone();
        let edit = rotate_edge(&m).unwrap();
        h.apply(&mut m, edit);
        assert_eq!(m.positions(), before.positions());
        assert_eq!(m.vertex_groups(), before.vertex_groups());
        assert!(m.is_feature(0, 1));
        for i in 0..4 {
            assert_eq!(m.is_point_selected(i), i % 2 == 1);
            assert_eq!(m.density(i as u32), before.density(i as u32));
        }
        assert_eq!(m.selected_edges(), &HashSet::from([[1, 3]]));
        let after = m.clone();
        assert!(h.undo(&mut m));
        assert_eq!(m, before);
        assert!(h.redo(&mut m));
        assert_eq!(m, after);
    }

    #[test]
    fn quad_strip_cycles_three_diagonals_without_changing_boundary() {
        let mut m = patch(
            &[
                [1., 0., 0.],
                [2., 0., 0.],
                [2., 1., 0.],
                [1., 1., 0.],
                [0., 1., 0.],
                [0., 0., 0.],
            ],
            3,
        );
        let mut h = History::default();
        for diagonal in [[1, 4], [2, 5], [0, 3]] {
            let edit = rotate_edge(&m).unwrap();
            assert!(edit.added_faces.iter().all(|f| f.len() == 4));
            h.apply(&mut m, edit);
            assert_eq!(m.selected_edges(), &HashSet::from([diagonal]));
            let mut expected: HashSet<_> = (0..6).map(|i| edge_key(i, (i + 1) % 6)).collect();
            expected.insert(diagonal);
            assert_eq!(selection::live_edges(&m), expected);
        }
    }

    #[test]
    fn mixed_pair_keeps_triangle_and_quad_through_full_cycle() {
        let mut m = patch(
            &[
                [0., 0., 0.],
                [1., 0., 0.],
                [2., 1., 0.],
                [1., 2., 0.],
                [0., 1., 0.],
            ],
            2,
        );
        for i in 1..=5 {
            let edit = rotate_edge(&m).unwrap();
            let mut sizes: Vec<_> = edit.added_faces.iter().map(Vec::len).collect();
            sizes.sort_unstable();
            assert_eq!(sizes, [3, 4]);
            History::default().apply(&mut m, edit);
            assert!(m.is_edge_selected(i % 5, (i + 2) % 5));
        }
    }

    #[test]
    fn independent_pairs_rotate_together_and_conflicts_reject_the_batch() {
        let mut m = square();
        for p in [[2., 0., 0.], [3., 0., 0.], [3., 1., 0.], [2., 1., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[4, 5, 6]);
        m.add_face(&[4, 6, 7]);
        m.set_edge_selected(4, 6, true);
        let edit = rotate_edge(&m).unwrap();
        assert_eq!(edit.removed.len(), 4);
        m.set_edge_selected(4, 5, true);
        assert!(rotate_edge(&m).is_err());
        m.add_vertex([2.5, -1., 0.]);
        m.add_face(&[5, 4, 8]);
        assert!(Topology::promote(&m).is_ok());
        assert!(rotate_edge(&m).is_err());
    }

    #[test]
    fn refuse_existing_diagonal_fold_and_inverted_pair() {
        let mut m = square();
        // Close the patch as a topological tetrahedron. The proposed
        // diagonal already has two incident faces on the opposite side.
        m.add_face(&[1, 0, 3]);
        m.add_face(&[3, 2, 1]);
        assert!(Topology::promote(&m).is_ok());
        assert!(rotate_edge(&m).is_err());
        let mut m = square();
        m.set_position(3, [1., 0., 1.]);
        assert!(rotate_edge(&m).is_err());
        m.set_position(3, [0., 1., 0.]);
        m.set_position(2, [0.25, 0.25, 0.]);
        assert!(Topology::promote(&m).is_ok());
        assert!(rotate_edge(&m).is_err());
    }

    #[test]
    fn refuse_protected_or_split_edges() {
        let mut m = square();
        History::default().apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 2]],
                ..Edit::default()
            },
        );
        assert!(rotate_edge(&m).is_err());
        let mut m = square();
        m.set_removed(1, true);
        let split = m.add_vertex([0., 0., 0.]);
        m.add_face(&[split, 2, 3]);
        assert!(Topology::promote(&m).is_ok());
        assert!(rotate_edge(&m).is_err());
    }
}
