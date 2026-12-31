//! MeshForge — merge selected vertices at their centre | v1.0.0 | Thursday 31 December 2026
//! Reuse Weld's corner reduction, but never weld nearby unselected points.
//! As in SketchSmith, check every replacement before changing the mesh.
//! Follow SculptWerks' collapse guard on the surviving incident triangles.

use crate::{edge_edit, inspect, weld};
use forge_geom::DVec3;
use forge_mesh::{
    groups,
    history::Edit,
    promotion::{self, Welded},
    raw::RawMesh,
    selection::{self, Found, Mode},
};
use std::collections::HashSet;

/// Merge the selected live points of the active object in one undo step.
/// The lowest selected index survives. Other indices stay available to
/// history until packing, as with Weld.
pub fn merge(mesh: &RawMesh) -> Result<Edit, &'static str> {
    let ids = groups::selected_points(mesh);
    if ids.len() < 2 {
        return Err("Select At Least Two Vertices");
    }
    let object = mesh.active_object();
    if mesh.object_locked(object) || !mesh.object_visible(object) {
        return Err("Unlock And Show The Active Object First");
    }
    if !promotion::validate(mesh).can_promote() {
        return Err("Inspect And Repair Mesh Topology First");
    }
    let keep = ids[0];
    let mut selected = vec![false; mesh.vertex_count()];
    let mut places = HashSet::new();
    let key = |v: u32| mesh.positions()[v as usize].map(|x| if x == 0. { 0 } else { x.to_bits() });
    let pos = |v: u32| DVec3::from_array(mesh.positions()[v as usize].map(f64::from));
    for &v in &ids {
        selected[v as usize] = true;
        if !places.insert(key(v)) {
            return Err("Cannot Merge Split Point Seams");
        }
    }
    let n = ids.len() as f64;
    let centre = (ids.iter().map(|&v| pos(v)).sum::<DVec3>() / n)
        .as_vec3()
        .to_array();
    for v in mesh.packed_points() {
        if !selected[v as usize]
            && (places.contains(&key(v)) || mesh.positions()[v as usize] == centre)
        {
            return Err("Merge Would Affect A Seam Or An Unselected Vertex");
        }
    }
    let mut edit = selection::change(mesh, &Found::Points(vec![keep]), Mode::Set).into_edit();
    let before = mesh.positions()[keep as usize];
    if before != centre {
        edit.moved.push((keep, before, centre));
    }
    let density = (ids.iter().map(|&v| f64::from(mesh.density(v))).sum::<f64>() / n) as f32;
    if density != mesh.density(keep) {
        edit.painted.push((keep, mesh.density(keep), density));
    }
    for (g, group) in mesh.vertex_groups().iter().enumerate() {
        let old = group.weight(keep as usize);
        if group.locked && ids.iter().any(|&v| group.weight(v as usize) != old) {
            return Err("Selected Vertices Have Different Locked Weights");
        }
        let new = groups::mix(ids.iter().map(|&v| (group.weight(v as usize), 1. / n)));
        if old != new {
            edit.reweighted.push((g as u32, keep, old, new));
        }
    }

    let mut survives = false;
    let source = Welded::new(mesh);
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let face = mesh.face(f);
        if !face.iter().any(|&p| selected[p as usize]) {
            continue;
        }
        if mesh.object_of(f) != object {
            return Err("Select Vertices Within The Active Object");
        }
        for [a, b] in selection::face_edges(face) {
            if (selected[a as usize] || selected[b as usize]) && mesh.is_feature(a, b) {
                return Err("Cannot Merge A Tagged Feature");
            }
        }
        let new = weld::remap_face(face, |v| if selected[v as usize] { keep } else { v });
        if new.len() < 3 {
            edit.removed.push(f as u32);
            continue;
        }
        if new.iter().filter(|&&v| v == keep).count() != 1 {
            return Err("Merge Would Pinch A Polygon");
        }
        survives = true;
        let normal = source.area_vector(f);
        let at = |v| {
            if v == keep {
                DVec3::from_array(centre.map(f64::from))
            } else {
                pos(v)
            }
        };
        let origin = at(new[0]);
        if new[1..]
            .windows(2)
            .any(|w| (at(w[0]) - origin).cross(at(w[1]) - origin).dot(normal) <= 0.)
        {
            return Err("Merge Would Collapse Or Invert A Face");
        }
        if new != face {
            edit.removed.push(f as u32);
            edit.added_faces.push(new);
        }
    }
    drop(source);
    if !survives {
        return Err("Merge Would Remove The Entire Selected Surface");
    }
    let trial = edge_edit::validated_mesh(mesh, &edit)?;
    if trial.loose_point_count() != mesh.loose_point_count() + ids.len() - 1 {
        return Err("Merge Would Strand An Unselected Vertex");
    }
    if inspect::self_intersecting_faces(&trial)
        .iter()
        .any(|&f| trial.face(f as usize).contains(&keep))
    {
        return Err("Merge Would Leave Intersecting Faces");
    }
    Ok(edit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, test_meshes::quad_box, topology::Topology};

    fn square() -> RawMesh {
        let mut m = RawMesh::new("pair");
        for (point, d) in [
            ([0., 0., 0.], 0.25),
            ([2., 0., 0.], 0.75),
            ([2., 2., 0.], 0.5),
            ([0., 2., 0.], 0.5),
        ] {
            m.add_vertex_with_density(point, d);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 2, 3]);
        select(&mut m, &[0, 1]);
        m
    }

    fn select(m: &mut RawMesh, points: &[u32]) {
        let edit = selection::change(m, &Found::Points(points.to_vec()), Mode::Set).into_edit();
        History::default().apply(m, edit);
    }

    #[test]
    fn centre_blends_weights_and_density_in_one_step() {
        let mut m = square();
        m.insert_vertex_group(0, "mask".into());
        m.set_weight(0, 1, Some(0.75));
        m.set_weight(0, 2, Some(0.625));
        let before = m.clone();
        let edit = merge(&m).unwrap();
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert_eq!(m.live_face_count(), 1);
        assert_eq!(m.positions()[0], [1., 0., 0.]);
        assert_eq!(m.density(0), 0.5);
        assert_eq!(m.vertex_groups()[0].weight(0), Some(0.375));
        assert_eq!(m.vertex_groups()[0].weight(2), Some(0.625));
        assert_eq!(m.face(1), [0, 2, 3]);
        assert_eq!(m.selected_point_count(), 1);
        assert!(m.is_point_selected(0) && m.selected_edges().is_empty());
        let after = m.clone();
        assert!(h.undo(&mut m));
        assert_eq!(m, before);
        assert!(!h.can_undo());
        assert!(h.redo(&mut m));
        assert_eq!(m, after);
    }

    #[test]
    fn closed_quads_keep_winding_and_wraparound_corners() {
        let mut m = quad_box(2.);
        select(&mut m, &[0, 1]);
        let edit = merge(&m).unwrap();
        History::default().apply(&mut m, edit);
        assert_eq!(m.packed_points().len(), 7);
        assert_eq!(m.live_face_count(), 6);
        assert_eq!(Topology::promote(&m).unwrap().boundaries().count(), 0);
        assert_eq!(m.positions()[0], [0., -1., 0.]);
        assert_eq!(m.face(1), [4, 5, 6, 7]);
        assert!(m.is_live(1));
        assert!(inspect::self_intersecting_faces(&m).is_empty());
    }

    #[test]
    fn merge_three_adjacent_vertices_of_ngon() {
        let mut m = RawMesh::new("pentagon");
        for p in [
            [0., 0., 0.],
            [1., -1., 0.],
            [2., 0., 0.],
            [2., 2., 0.],
            [0., 2., 0.],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2, 3, 4]);
        select(&mut m, &[0, 1, 2]);
        let edit = merge(&m).unwrap();
        assert_eq!(edit.added_faces, [vec![0, 3, 4]]);
        assert_eq!(edit.moved[0].2, [1., -1. / 3., 0.]);
    }

    #[test]
    fn refuse_feature_locked_weight_object_and_seam() {
        let mut m = square();
        m.set_object_locked(0, true);
        assert!(merge(&m).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(merge(&m).is_err());
        m.set_object_visible(0, true);
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        assert!(merge(&m).is_err());
        m.set_object_of(1, 0);
        m.insert_vertex_group(0, "mask".into());
        m.set_weight(0, 0, Some(0.5));
        m.set_vertex_group_locked(0, true);
        assert!(merge(&m).is_err());
        m.set_weight(0, 1, Some(0.5));
        assert!(merge(&m).is_ok());
        History::default().apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 3]],
                ..Edit::default()
            },
        );
        assert!(merge(&m).is_err());
        let mut m = square();
        let v = m.add_vertex(m.positions()[0]);
        m.set_removed(1, true);
        m.add_face(&[v, 2, 3]);
        assert!(merge(&m).is_err());
    }

    #[test]
    fn reject_inversion_pinches_and_total_collapse() {
        let mut m = square();
        m.set_position(1, [8., 6., 0.]);
        assert_eq!(
            merge(&m).unwrap_err(),
            "Merge Would Collapse Or Invert A Face"
        );
        select(&mut m, &[0, 2]);
        assert!(merge(&m).is_err());
        select(&mut m, &[0]);
        assert!(merge(&m).is_err());
        let mut m = quad_box(2.);
        select(&mut m, &[0, 2]);
        assert!(merge(&m).is_err());
    }

    #[test]
    fn ignore_removed_intersections_but_refuse_live_crossings() {
        let mut m = square();
        for p in [[1., 1.5, -1.], [1., 1.5, 1.], [1.2, 1.5, 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[4, 5, 6]);
        assert_eq!(
            merge(&m).unwrap_err(),
            "Merge Would Leave Intersecting Faces"
        );
        m.set_removed(2, true);
        assert!(inspect::self_intersecting_faces(&m).is_empty());
        assert!(merge(&m).is_ok());
    }
}
