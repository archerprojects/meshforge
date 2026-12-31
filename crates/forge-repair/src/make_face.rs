//! MeshForge — Make Face from one selected rim | v1.0.0 | Thursday 31 December 2026

use crate::{edge_edit, inspect};
use forge_geom::{
    DVec2, DVec3,
    predicates::{Turn, orient2d},
};
use forge_mesh::{
    history::Edit,
    raw::RawMesh,
    selection::{self, Found, Kind, Mode},
    topology::Topology,
};

// RawMesh displays a fan from corner zero. Rotate the ring without reversing
// it until its projected triangles turn consistently and sweep less than
// one revolution. Crossing boundaries cannot pass this test.
pub(crate) fn choose_fan(mesh: &RawMesh, ring: &mut [u32]) -> Option<()> {
    let points: Vec<_> = ring
        .iter()
        .map(|&i| DVec3::from_array(mesh.positions()[i as usize].map(f64::from)))
        .collect();
    let n = points.len();
    let normal: DVec3 = points[1..]
        .windows(2)
        .map(|w| (w[0] - points[0]).cross(w[1] - points[0]))
        .sum();
    let axis = normal.abs().max_position();
    let flat: Vec<_> = points
        .iter()
        .map(|p| DVec2::new(p[(axis + 1) % 3], p[(axis + 2) % 3]))
        .collect();
    let forward = if normal[axis] > 0. {
        Turn::Left
    } else {
        Turn::Right
    };
    for i in 0..n {
        let at = |j| flat[(i + j) % n];
        let mut past_half = false;
        if (2..n).all(|j| {
            if orient2d(at(0), at(j - 1), at(j)) != forward {
                return false;
            }
            let turn = orient2d(at(0), at(1), at(j));
            if turn == Turn::Collinear && past_half {
                return false;
            }
            if turn == forward {
                !past_half
            } else {
                past_half = true;
                true
            }
        }) {
            ring.rotate_left(i);
            return Some(());
        }
    }
    None
}

/// Exterior half-edges already run opposite the incident faces. Use that
/// order directly, including when a selected run wraps past the first edge.
pub fn make_face(mesh: &RawMesh, kind: Kind) -> Result<Edit, &'static str> {
    let object = mesh.active_object();
    if mesh.object_locked(object) || !mesh.object_visible(object) {
        return Err("Unlock And Show The Active Object First");
    }
    let count = match kind {
        Kind::Vertices if mesh.selected_point_count() >= 3 => mesh.selected_point_count(),
        Kind::Edges if mesh.selected_edges().len() >= 2 => mesh.selected_edges().len(),
        _ => return Err("Select At Least Three Boundary Vertices Or Two Connected Boundary Edges"),
    };
    let topo = Topology::promote(mesh).map_err(|_| "Inspect And Repair Mesh Topology First")?;
    let mut ring = Vec::new();
    for boundary in topo.boundaries() {
        let sides: Vec<_> = boundary.map(|h| topo.links(h).unwrap()).collect();
        let n = sides.len();
        if n < count {
            continue;
        }
        let mut picked = Vec::with_capacity(n);
        for s in &sides {
            let inside = topo.links(s.twin).unwrap();
            picked.push(match kind {
                Kind::Vertices => mesh.is_point_selected(s.point as usize),
                _ => mesh.is_edge_selected(s.point, inside.point),
            });
        }
        if picked.iter().filter(|&&yes| yes).count() != count {
            continue;
        }
        let start = if n == count {
            0
        } else {
            (0..n)
                .find(|&i| picked[i] && !picked[(i + n - 1) % n])
                .unwrap()
        };
        if !(0..count).all(|i| picked[(start + i) % n]) {
            return Err("Select One Continuous Boundary");
        }
        let corners = if kind == Kind::Edges {
            (count + 1).min(n)
        } else {
            count
        };
        for i in 0..corners {
            let s = sides[(start + i) % n];
            // Every raw copy at a split point may carry different attributes.
            // Do not silently weld a seam or borrow another object's vertex.
            for h in topo.fan(s.origin).unwrap() {
                let link = topo.links(h).unwrap();
                if link.point != s.point {
                    return Err("Cannot Create A Face Across A Split Point Seam");
                }
                if let Some(f) = link.face
                    && mesh.object_of(topo.raw_face(f).unwrap() as usize) != object
                {
                    return Err("Select A Boundary On The Active Object");
                }
            }
            ring.push(s.point);
        }
        break;
    }
    drop(topo);
    if ring.len() < 3 {
        return Err("Select One Continuous Boundary");
    }
    choose_fan(mesh, &mut ring).ok_or("Cannot Form A Nonoverlapping Polygon")?;
    // The Inspector treats three shared corners as a duplicate rather
    // than a crossing. Check the display triangles as well as whole faces
    // so an n-gon cannot cover the same patch as existing triangles.
    let key = |mut t: [u32; 3]| {
        t.sort_unstable();
        t
    };
    let fan: std::collections::HashSet<_> = ring[1..]
        .windows(2)
        .map(|w| key([ring[0], w[0], w[1]]))
        .collect();
    if mesh.display_triangles().any(|(_, t)| fan.contains(&key(t))) {
        return Err("New Face Would Duplicate Existing Geometry");
    }
    let mut edit = Edit {
        added_faces: vec![ring],
        ..Edit::default()
    };
    let trial = edge_edit::validated_mesh(mesh, &edit)?;
    let new_id = mesh.face_count() as u32;
    if inspect::self_intersecting_faces(&trial).contains(&new_id) {
        return Err("New Face Would Intersect The Surface");
    }
    // Selecting the created polygon also selects its closing edge. Undo
    // restores the exact original chain before the new face is truncated.
    let flips = selection::change(&trial, &Found::Faces(vec![new_id]), Mode::Set);
    edit.toggled = flips.faces;
    edit.toggled_points = flips.points;
    edit.toggled_edges = flips.edges;
    Ok(edit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, promotion, test_meshes::quad_box};

    fn open_box() -> RawMesh {
        let mut m = quad_box(2.);
        m.set_removed(1, true);
        m
    }
    fn select(m: &mut RawMesh, found: Found) {
        let edit = selection::change(m, &found, Mode::Set).into_edit();
        History::default().apply(m, edit);
    }

    #[test]
    fn unordered_vertices_close_quad_with_original_winding_and_weights() {
        let mut m = open_box();
        m.insert_vertex_group(0, "weights".into());
        m.set_weight(0, 5, Some(0.75));
        select(&mut m, Found::Points(vec![7, 4, 6, 5]));
        let before = m.clone();
        let mut h = History::default();
        let edit = make_face(&m, Kind::Vertices).unwrap();
        assert_eq!(edit.added_faces.len(), 1);
        h.apply(&mut m, edit);
        assert_eq!(m.face(6).len(), 4);
        assert_eq!(m.vertex_groups(), before.vertex_groups());
        assert_eq!(m.positions(), before.positions());
        assert!(m.is_selected(6));
        assert_eq!(Topology::promote(&m).unwrap().boundaries().count(), 0);
        assert!(make_face(&m, Kind::Vertices).is_err());
        let after = m.clone();
        assert!(h.undo(&mut m));
        assert_eq!(m, before);
        assert!(!h.can_undo());
        assert!(h.redo(&mut m));
        assert_eq!(m, after);
    }

    #[test]
    fn every_two_edge_chain_closes_a_triangle_and_leaves_the_other_half() {
        for i in 0..4 {
            let mut m = open_box();
            let [a, b, c] = [0, 1, 2].map(|k| 4 + (i + k) % 4);
            select(&mut m, Found::Edges(vec![[c, b], [a, b]]));
            let before = m.clone();
            let edit = make_face(&m, Kind::Edges).unwrap();
            let mut history = History::default();
            history.apply(&mut m, edit);
            assert_eq!(m.face(6).len(), 3);
            assert!(m.is_edge_selected(c, a));
            let report = promotion::validate(&m);
            assert!(report.can_promote());
            assert_eq!(report.boundary_edges, 3);
            assert!(history.undo(&mut m));
            assert_eq!(m, before);
        }
    }

    #[test]
    fn pentagon_closes_as_a_single_polygon() {
        let mut m = RawMesh::new("cone");
        for i in 0..5 {
            let a = std::f32::consts::TAU * i as f32 / 5.;
            m.add_vertex([a.cos(), a.sin(), 0.]);
        }
        m.add_vertex([0., 0., -1.]);
        for i in 0..5 {
            m.add_face(&[(i + 1) % 5, i, 5]);
            m.set_edge_selected(i, (i + 1) % 5, true);
        }
        let edit = make_face(&m, Kind::Edges).unwrap();
        assert_eq!(edit.added_faces.len(), 1);
        assert_eq!(edit.added_faces[0].len(), 5);
        History::default().apply(&mut m, edit);
        assert_eq!(Topology::promote(&m).unwrap().boundaries().count(), 0);
    }

    #[test]
    fn reject_disjoint_interior_and_missing_selection() {
        let mut m = open_box();
        assert!(make_face(&m, Kind::Vertices).is_err());
        select(&mut m, Found::Edges(vec![[4, 5], [6, 7]]));
        assert!(make_face(&m, Kind::Edges).is_err());
        select(&mut m, Found::Points(vec![0, 4, 5]));
        assert!(make_face(&m, Kind::Vertices).is_err());
        m.set_removed(0, true);
        select(&mut m, Found::Points(vec![0, 1, 4, 5]));
        assert!(make_face(&m, Kind::Vertices).is_err());
        assert!(make_face(&m, Kind::Faces).is_err());
    }

    #[test]
    fn reject_locked_hidden_cross_object_and_split_seams() {
        let mut m = open_box();
        select(&mut m, Found::Points(vec![4, 5, 6, 7]));
        m.set_object_locked(0, true);
        assert!(make_face(&m, Kind::Vertices).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(make_face(&m, Kind::Vertices).is_err());
        m.set_object_visible(0, true);
        m.insert_object(1, "other".into());
        m.set_object_of(2, 1);
        assert!(make_face(&m, Kind::Vertices).is_err());
        m.set_object_of(2, 0);
        m.set_removed(2, true);
        let split = m.add_vertex(m.positions()[4]);
        m.add_face(&[0, 1, 5, split]);
        assert!(Topology::promote(&m).is_ok());
        assert!(make_face(&m, Kind::Vertices).is_err());
    }

    #[test]
    fn reject_existing_face_and_overlapping_triangulated_sheet() {
        let mut m = RawMesh::new("sheet");
        for p in [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2, 3]);
        select(&mut m, Found::Points(vec![0, 1, 2, 3]));
        assert!(make_face(&m, Kind::Vertices).is_err());
        m.set_removed(0, true);
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 2, 3]);
        assert!(make_face(&m, Kind::Vertices).is_err());
        m.set_removed(1, true);
        m.set_removed(2, true);
        m.add_face(&[0, 1, 3]);
        m.add_face(&[1, 2, 3]);
        assert!(make_face(&m, Kind::Vertices).is_err());
    }

    #[test]
    fn reject_intersection_with_another_surface() {
        let mut m = open_box();
        for p in [[0., 0., 1.], [0., 0., 3.], [0.4, 0., 3.]] {
            m.add_vertex(p);
        }
        m.add_face(&[8, 9, 10]);
        select(&mut m, Found::Points(vec![4, 5, 6, 7]));
        assert_eq!(
            make_face(&m, Kind::Vertices).unwrap_err(),
            "New Face Would Intersect The Surface"
        );
    }
}
