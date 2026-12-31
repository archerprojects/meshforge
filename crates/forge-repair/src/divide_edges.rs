//! MeshForge — Divide Edges | v1.0.0 | Thursday 31 December 2026

use forge_geom::DVec3;
use forge_mesh::{
    groups,
    history::{Edit, History},
    promotion,
    raw::{RawMesh, edge_key},
    selection::{self, Found, Mode},
};
use std::collections::BTreeMap;

/// Upper limit per edge in the interactive preview.
pub const MAX_SEGMENTS: usize = 64;
type Chains = BTreeMap<[u32; 2], Vec<u32>>;

fn directed(chains: &Chains, a: u32, b: u32) -> impl Iterator<Item = u32> + '_ {
    let points = &chains[&edge_key(a, b)];
    (0..points.len()).map(move |i| points[if a < b { i } else { points.len() - 1 - i }])
}

// Keep a polygon when a fan can still represent it. Moving the pivot on a
// nonplanar face would change the surface, so retain its original triangles.
fn replace_face(
    c: &[u32],
    chains: &Chains,
    pos: impl Fn(u32) -> DVec3,
    out: &mut Vec<Vec<u32>>,
) -> Result<(), &'static str> {
    let n = c.len();
    let split = |i: usize| chains.contains_key(&edge_key(c[i], c[(i + 1) % n]));
    let normal = |a, b, d| (pos(b) - pos(a)).cross(pos(d) - pos(a));
    let axis = normal(c[0], c[1], c[2]).normalize_or_zero();
    let planar = c
        .iter()
        .all(|&v| (pos(v) - pos(c[0])).dot(axis).abs() < 1e-10);
    let mut ring = Vec::new();
    let mut pivots = Vec::new();
    for i in 0..n {
        if (i == 0 || planar) && !split(i) && !split((i + n - 1) % n) {
            pivots.push(ring.len());
        }
        ring.push(c[i]);
        if split(i) {
            ring.extend(directed(chains, c[i], c[(i + 1) % n]));
        }
    }
    for pivot in pivots {
        let at = |i| ring[(pivot + i) % ring.len()];
        if (2..ring.len())
            .all(|i| normal(at(0), at(i - 1), at(i)).dot(axis) > 2. * promotion::ZERO_AREA)
        {
            ring.rotate_left(pivot);
            out.push(ring);
            return Ok(());
        }
    }
    // If all corners touch cuts, a single display fan creates zero-area
    // triangles. Split only exterior sides, never an internal fan diagonal.
    for i in 1..n - 1 {
        let tri = [c[0], c[i], c[i + 1]];
        let original = normal(tri[0], tri[1], tri[2]).normalize_or_zero();
        let mut pieces = vec![tri];
        for (j, outer) in [i == 1, true, i == n - 2].into_iter().enumerate() {
            let (a, b) = (tri[j], tri[(j + 1) % 3]);
            if !outer || !chains.contains_key(&edge_key(a, b)) {
                continue;
            }
            let (k, l) = pieces
                .iter()
                .enumerate()
                .find_map(|(k, t)| {
                    (0..3)
                        .find(|&l| t[l] == a && t[(l + 1) % 3] == b)
                        .map(|l| (k, l))
                })
                .ok_or("Cannot Divide This Face")?;
            let tip = pieces.swap_remove(k)[(l + 2) % 3];
            let mut prev = a;
            for v in directed(chains, a, b).chain([b]) {
                pieces.push([prev, v, tip]);
                prev = v;
            }
        }
        for [a, b, d] in pieces {
            if normal(a, b, d).dot(original) <= 2. * promotion::ZERO_AREA {
                return Err("Division Would Collapse A Triangle");
            }
            out.push(vec![a, b, d]);
        }
    }
    Ok(())
}

/// Construct a display mesh and the identical one-step history operation.
pub fn preview(mesh: &RawMesh, segments: usize) -> Result<(RawMesh, Edit), &'static str> {
    if !(2..=MAX_SEGMENTS).contains(&segments) {
        return Err("Choose 2 To 64 Segments");
    }
    let object = mesh.active_object();
    if mesh.object_locked(object) || !mesh.object_visible(object) {
        return Err("Unlock And Show The Active Object First");
    }
    let mut uses: BTreeMap<_, usize> = mesh.selected_edges().iter().map(|&e| (e, 0)).collect();
    if uses.is_empty() {
        return Err("Select Edges To Divide");
    }
    let mut edit = Edit::default();
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let mut affected = false;
        for e in selection::face_edges(mesh.face(f)) {
            if let Some(count) = uses.get_mut(&e) {
                if mesh.object_of(f) != object {
                    return Err("Select Edges On The Active Object Only");
                }
                *count += 1;
                affected = true;
            }
        }
        if affected {
            edit.removed.push(f as u32);
            if mesh.is_selected(f) {
                edit.toggled.push(f as u32);
            }
        }
    }
    if uses.values().any(|&n| !(1..=2).contains(&n)) {
        return Err("Select Live Manifold Edges");
    }
    let before = promotion::validate(mesh);
    if !before.can_promote() {
        return Err("Inspect And Repair Mesh Topology First");
    }
    let boundary =
        before.boundary_edges + uses.values().filter(|&&n| n == 1).count() * (segments - 1);
    let base = mesh.vertex_count();
    if uses.len() > (u32::MAX as usize - base) / (segments - 1) {
        return Err("Too Many New Vertices");
    }
    let mut chains = Chains::new();
    let mut children = Vec::new();
    let point = |v: u32| DVec3::from_array(mesh.positions()[v as usize].map(f64::from));
    for [a, b] in uses.into_keys() {
        let mut chain = Vec::with_capacity(segments - 1);
        let first = children.len();
        let mut prev = a;
        for i in 1..segments {
            let t = i as f64 / segments as f64;
            let id = (base + edit.added_points.len()) as u32;
            edit.added_points
                .push(point(a).lerp(point(b), t).as_vec3().to_array());
            let density =
                (f64::from(mesh.density(a)) * (1. - t) + f64::from(mesh.density(b)) * t) as f32;
            if density != 0.5 {
                edit.painted.push((id, 0.5, density));
            }
            for (g, group) in mesh.vertex_groups().iter().enumerate() {
                let w = groups::mix(
                    [
                        (group.weight(a as usize), 1. - t),
                        (group.weight(b as usize), t),
                    ]
                    .into_iter(),
                );
                edit.reweighted.push((g as u32, id, None, w));
            }
            chain.push(id);
            children.push(edge_key(prev, id));
            prev = id;
        }
        children.push(edge_key(prev, b));
        if mesh.is_feature(a, b) {
            edit.toggled_features.push([a, b]);
            edit.toggled_features.extend_from_slice(&children[first..]);
        }
        chains.insert([a, b], chain);
    }
    let pos = |v: u32| {
        if (v as usize) < base {
            point(v)
        } else {
            DVec3::from_array(edit.added_points[v as usize - base].map(f64::from))
        }
    };
    for &f in &edit.removed {
        replace_face(mesh.face(f as usize), &chains, pos, &mut edit.added_faces)?;
    }
    let mut trial = mesh.clone();
    let mut history = History::default();
    history.apply(&mut trial, edit.clone());
    let after = promotion::validate(&trial);
    if !after.can_promote()
        || after.boundary_edges != boundary
        || trial.coincident_groups().1 != mesh.coincident_groups().1 + edit.added_points.len()
    {
        return Err("Division Would Split A Seam Or Create Invalid Geometry");
    }
    let flips = selection::change(&trial, &Found::Edges(children), Mode::Set);
    edit.toggled.extend_from_slice(&flips.faces);
    edit.toggled_points.clone_from(&flips.points);
    edit.toggled_edges.clone_from(&flips.edges);
    history.apply(&mut trial, flips.into_edit());
    Ok((trial, edit))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> RawMesh {
        let mut m = RawMesh::new("square");
        for p in [[0., 0., 0.], [4., 0., 0.], [4., 4., 0.], [0., 4., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 2, 3]);
        m.set_edge_selected(0, 2, true);
        m
    }

    #[test]
    fn shared_chain_attributes_and_history() {
        let mut m = square();
        m.insert_vertex_group(0, "paint".into());
        m.set_weight(0, 0, Some(1.));
        m.set_selected(0, true);
        History::default().apply(
            &mut m,
            Edit {
                painted: vec![(0, 0.5, 0.), (2, 0.5, 1.)],
                toggled_features: vec![[0, 2]],
                ..Edit::default()
            },
        );
        let original = m.clone();
        let (display, edit) = preview(&m, 4).unwrap();
        assert_eq!(m, original);
        assert_eq!(
            edit.added_faces,
            vec![vec![1, 2, 6, 5, 4, 0], vec![3, 0, 4, 5, 6, 2]]
        );
        assert_eq!(
            &display.positions()[4..],
            &[[1., 1., 0.], [2., 2., 0.], [3., 3., 0.]]
        );
        assert_eq!(display.density(4), 0.25);
        assert_eq!(display.vertex_groups()[0].weight(4), Some(0.75));
        assert!(!display.is_feature(0, 2));
        assert!(!display.is_selected(0));
        assert_eq!(display.selected_edges().len(), 4);
        for [a, b] in [[0, 4], [4, 5], [5, 6], [6, 2]] {
            assert!(display.is_edge_selected(a, b) && display.is_feature(a, b));
        }
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert_eq!(m, display);
        h.undo(&mut m);
        assert_eq!(m, original);
        h.redo(&mut m);
        assert_eq!(m, display);
    }

    #[test]
    fn boundary_and_fully_divided_faces() {
        let mut m = square();
        m.set_edge_selected(0, 2, false);
        m.set_edge_selected(0, 1, true);
        let (d, e) = preview(&m, 2).unwrap();
        assert_eq!(e.removed, [0]);
        assert_eq!(d.face(2), [2, 0, 4, 1]);
        assert_eq!(promotion::validate(&d).boundary_edges, 5);
        for [a, b] in [[1, 2], [2, 0], [2, 3], [3, 0]] {
            m.set_edge_selected(a, b, true);
        }
        let (d, e) = preview(&m, 3).unwrap();
        assert_eq!(e.added_points.len(), 10);
        assert_eq!(e.added_faces.len(), 14);
        assert_eq!(d.selected_edges().len(), 15);
        assert_eq!(promotion::validate(&d).boundary_edges, 12);
    }

    #[test]
    fn closed_quads_keep_winding_and_connectivity() {
        let mut m = forge_mesh::test_meshes::quad_box(2.);
        m.set_edge_selected(0, 1, true);
        let (d, e) = preview(&m, 3).unwrap();
        assert_eq!(e.added_faces.len(), 2);
        assert!(e.added_faces.iter().all(|c| c.len() == 6));
        assert_eq!(promotion::validate(&d).boundary_edges, 0);
    }

    #[test]
    fn rejects_protected_stale_and_colliding_divisions() {
        let mut m = square();
        for n in [0, 1, MAX_SEGMENTS + 1] {
            assert!(preview(&m, n).is_err());
        }
        m.set_object_locked(0, true);
        assert!(preview(&m, 2).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(preview(&m, 2).is_err());
        m.set_object_visible(0, true);
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        assert!(preview(&m, 2).is_err());
        m.set_object_of(1, 0);
        m.set_edge_selected(0, 2, false);
        assert!(preview(&m, 2).is_err());
        m.set_edge_selected(1, 3, true);
        assert!(preview(&m, 2).is_err());
        m.set_edge_selected(1, 3, false);
        m.set_edge_selected(0, 2, true);
        m.add_vertex([2., 2., 0.]);
        assert!(preview(&m, 2).is_err());
    }

    #[test]
    fn split_point_seam_cannot_be_opened() {
        let mut m = square();
        m.set_removed(1, true);
        m.add_vertex(m.positions()[0]);
        m.add_vertex(m.positions()[2]);
        m.add_face(&[4, 5, 3]);
        assert!(promotion::validate(&m).can_promote());
        assert!(preview(&m, 2).is_err());
        m.set_edge_selected(4, 5, true);
        assert!(preview(&m, 2).is_err());
    }

    #[test]
    fn warped_quad_keeps_original_diagonal_at_max_segments() {
        let mut m = square();
        m.set_removed(0, true);
        m.set_removed(1, true);
        m.add_face(&[0, 1, 2, 3]);
        m.set_position(3, [0., 4., 1.]);
        m.set_edge_selected(0, 2, false);
        m.set_edge_selected(0, 1, true);
        let (d, e) = preview(&m, MAX_SEGMENTS).unwrap();
        assert_eq!(e.added_faces.len(), MAX_SEGMENTS + 1);
        assert!(e.added_faces.contains(&vec![0, 2, 3]));
        assert_eq!(d.selected_edges().len(), MAX_SEGMENTS);
    }
}
