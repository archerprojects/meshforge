//! MeshForge — Insert Loop (M16) | v1.0.0 | Thursday 31 December 2026
use crate::draw::Reference;
use forge_geom::{DVec3, bvh::TriangleBvh, predicates::crossing_pairs};
use forge_mesh::{
    groups,
    history::{Edit, History},
    promotion,
    raw::{RawMesh, edge_key},
    select_ops,
    selection::{self, Found, Mode},
};
use std::{collections::BTreeMap, sync::Arc};

const RING: &str = "Choose one continuous quad ring or an open quad strip";
const INVALID: &str = "Loop would fold, split a seam or collapse a face";
type Edge = [u32; 2];

/// Stable ring orientation and reference acceleration shared by slider updates.
pub struct InsertLoop {
    edges: Vec<Edge>,
    faces: Vec<u32>,
    source: Arc<RawMesh>,
    triangles: Vec<u32>,
    tree: TriangleBvh,
    expected_boundary: usize,
}

impl InsertLoop {
    /// Start at the lower numbered end of the seed, then carry that
    /// direction to opposite edges regardless of their index order.
    pub fn prepare(m: &RawMesh, source: Arc<RawMesh>) -> Result<Self, &'static str> {
        let seed = *m
            .selected_edges()
            .iter()
            .min()
            .ok_or("Select an edge across the desired loop")?;
        let obj = m.active_object();
        if m.object_locked(obj) || !m.object_visible(obj) {
            return Err("Show and unlock the active object first");
        }
        let (ring, faces) = select_ops::edge_ring(m, seed);
        if faces.is_empty()
            || m.selected_edges()
                .iter()
                .any(|e| ring.binary_search(e).is_err())
        {
            return Err(RING);
        }
        let before = promotion::validate(m);
        if !before.can_promote() {
            return Err("Repair mesh topology before inserting a loop");
        }
        let mut neighbors: BTreeMap<Edge, Vec<(Edge, Edge)>> = BTreeMap::new();
        for f in 0..m.face_count() {
            if !m.is_live(f) {
                continue;
            }
            let q = m.face(f);
            let mut cuts = 0;
            for (i, k) in selection::face_edges(q).enumerate() {
                if ring.binary_search(&k).is_err() {
                    continue;
                }
                if !m.face_visible(f)
                    || m.object_of(f) != obj
                    || faces.binary_search(&(f as u32)).is_err()
                {
                    return Err("Ring reaches a hidden, non-quad or different object face");
                }
                cuts += 1;
                let [a, b, c, d] = std::array::from_fn(|j| q[(i + j) % 4]);
                neighbors.entry(k).or_default().push(([a, b], [d, c]));
            }
            if cuts != 0 && cuts != 2 {
                return Err(RING);
            }
        }
        let mut directions = BTreeMap::new();
        let mut stack = vec![seed];
        while let Some([a, b]) = stack.pop() {
            let k = edge_key(a, b);
            if let Some(&previous) = directions.get(&k) {
                if previous != [a, b] {
                    return Err(RING);
                }
                continue;
            }
            directions.insert(k, [a, b]);
            for &(from, [x, y]) in neighbors.get(&k).ok_or(RING)? {
                stack.push(if from == [a, b] { [x, y] } else { [y, x] });
            }
        }
        let ends = neighbors.values().filter(|s| s.len() == 1).count();
        if directions.len() != ring.len() || !matches!(ends, 0 | 2) {
            return Err(RING);
        }
        let object = if source.object_count() == m.object_count() {
            obj
        } else {
            source.active_object()
        };
        let triangles: Vec<_> = source
            .display_triangles()
            .filter(|(f, _)| source.face_visible(*f) && source.object_of(*f) == object)
            .flat_map(|(_, t)| t)
            .collect();
        if triangles.is_empty() {
            return Err("No visible reference surface");
        }
        let tree = TriangleBvh::build(source.positions(), &triangles);
        Ok(Self {
            edges: directions.into_values().collect(),
            faces,
            source,
            triangles,
            tree,
            expected_boundary: before.boundary_edges + ends,
        })
    }

    /// Preview and Apply use the same edit, including the new selection.
    pub fn preview(&self, m: &RawMesh, percent: f64) -> Result<(RawMesh, Edit), &'static str> {
        if !(0.1..=99.9).contains(&percent) {
            return Err("Choose a position between 0.1 and 99.9 percent");
        }
        let t = percent / 100.;
        let reference = Reference::new(&self.tree, self.source.positions(), &self.triangles);
        let mut edit = Edit {
            removed: self.faces.clone(),
            ..Default::default()
        };
        let base = m.vertex_count();
        let point = |v: u32| DVec3::from_array(m.positions()[v as usize].map(f64::from));
        let mut ids = BTreeMap::new();
        for &[a, b] in &self.edges {
            let p = point(a).lerp(point(b), t);
            let hit = reference.snap(p).ok_or(INVALID)?;
            if hit.point.distance(p) > point(a).distance(point(b)) * 0.5 {
                return Err("Reference surface too far from ring");
            }
            let id = (base + edit.added_points.len()) as u32;
            ids.insert(edge_key(a, b), id);
            edit.added_points.push(hit.point.as_vec3().to_array());
            if m.is_feature(a, b) {
                edit.toggled_features
                    .extend([edge_key(a, b), edge_key(a, id), edge_key(id, b)]);
            }
            let density = (f64::from(m.density(a)) * (1. - t) + f64::from(m.density(b)) * t) as f32;
            if density != 0.5 {
                edit.painted.push((id, 0.5, density));
            }
            for (g, group) in m.vertex_groups().iter().enumerate() {
                let weight = groups::mix(
                    [
                        (group.weight(a as usize), 1. - t),
                        (group.weight(b as usize), t),
                    ]
                    .into_iter(),
                );
                edit.reweighted.push((g as u32, id, None, weight));
            }
        }
        let pos = |v: u32| {
            if (v as usize) < base {
                point(v)
            } else {
                DVec3::from_array(edit.added_points[v as usize - base].map(f64::from))
            }
        };
        let mut line = Vec::new();
        for &f in &self.faces {
            let q = m.face(f as usize);
            let i = selection::face_edges(q)
                .position(|e| ids.contains_key(&e))
                .ok_or(RING)?;
            let [a, b, c, d] = std::array::from_fn(|j| q[(i + j) % 4]);
            let x = ids[&edge_key(a, b)];
            let y = *ids.get(&edge_key(c, d)).ok_or(RING)?;
            let axis = (point(c) - point(a)).cross(point(d) - point(b));
            for face in [[a, x, y, d], [x, b, c, y]] {
                let p = face.map(pos);
                for j in 0..4 {
                    if (p[(j + 1) % 4] - p[j])
                        .cross(p[(j + 3) % 4] - p[j])
                        .dot(axis)
                        <= 0.
                    {
                        return Err(INVALID);
                    }
                }
                edit.added_faces.push(face.to_vec());
            }
            line.push(edge_key(x, y));
            if m.is_selected(f as usize) {
                edit.toggled.push(f);
            }
        }
        let mut display = m.clone();
        let mut history = History::default();
        history.apply(&mut display, edit.clone());
        let report = promotion::validate(&display);
        if !report.can_promote()
            || report.boundary_edges != self.expected_boundary
            || display.coincident_groups().1 != m.coincident_groups().1 + self.edges.len()
        {
            return Err(INVALID);
        }
        let tris = display.triangles();
        let start = tris.len() / 3 - edit.added_faces.len() * 2;
        let tree = TriangleBvh::build(display.positions(), &tris);
        let mut crosses = false;
        crossing_pairs(display.positions(), &tris, &tree, |a, b| {
            crosses |= a.max(b) as usize >= start
        });
        if crosses {
            return Err("Loop intersects the mesh");
        }
        let flips = selection::change(&display, &Found::Edges(line), Mode::Set);
        edit.toggled.extend_from_slice(&flips.faces);
        edit.toggled_points.clone_from(&flips.points);
        edit.toggled_edges.clone_from(&flips.edges);
        history.apply(&mut display, flips.into_edit());
        Ok((display, edit))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn strip() -> RawMesh {
        let mut m = RawMesh::new("Open strip");
        for [x, y] in [[0., 0.], [0., 1.], [1., 1.], [1., 0.], [2., 0.], [2., 1.]] {
            m.add_vertex_with_density([x, y, 0.], y);
        }
        m.add_face(&[0, 3, 2, 1]);
        m.add_face(&[3, 4, 5, 2]);
        m.set_edge_selected(0, 1, true);
        m
    }
    #[test]
    fn open_strip_keeps_position_and_attributes_across_reversed_ids() {
        let mut m = strip();
        History::default().apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 1]],
                ..Default::default()
            },
        );
        let plan = InsertLoop::prepare(&m, Arc::new(m.clone())).unwrap();
        for t in [0.1, 25., 50., 75., 99.9] {
            let (display, edit) = plan.preview(&m, t).unwrap();
            assert_eq!(edit.added_faces.len(), 4);
            assert_eq!(edit.added_points.len(), 3);
            assert_eq!(display.selected_edges().len(), 2);
            assert!(
                display.is_feature(0, 6) && display.is_feature(1, 6) && !display.is_feature(0, 1)
            );
            for v in 6..9 {
                assert!((display.positions()[v][1] - t as f32 / 100.).abs() < 1e-6);
                assert!((display.density(v as u32) - t as f32 / 100.).abs() < 1e-6);
            }
            let mut h = History::default();
            let mut copy = m.clone();
            h.apply(&mut copy, edit);
            assert_eq!(copy, display);
            assert!(h.undo(&mut copy));
            assert_eq!(copy, m);
            assert!(h.redo(&mut copy));
            assert_eq!(copy, display);
        }
    }
    #[test]
    fn closed_ring_shares_four_vertices() {
        let mut m = forge_mesh::test_meshes::quad_box(2.);
        m.set_edge_selected(0, 4, true);
        let plan = InsertLoop::prepare(&m, Arc::new(m.clone())).unwrap();
        let (d, e) = plan.preview(&m, 25.).unwrap();
        assert_eq!((e.added_points.len(), e.added_faces.len()), (4, 8));
        assert!(e.added_points.iter().all(|p| p[2] == 0.5));
        assert_eq!(d.selected_edges().len(), 4);
        assert_eq!(promotion::validate(&d).boundary_edges, 0);
    }
    #[test]
    fn projects_to_original_curved_surface() {
        let m = strip();
        let mut r = RawMesh::new("Ridge");
        for [y, z] in [[0., 0.], [0.5, 0.15], [1., 0.]] {
            for x in [0., 2.] {
                r.add_vertex([x, y, z]);
            }
        }
        r.add_face(&[0, 1, 3, 2]);
        r.add_face(&[2, 3, 5, 4]);
        let plan = InsertLoop::prepare(&m, Arc::new(r)).unwrap();
        let (_, e) = plan.preview(&m, 40.).unwrap();
        for [_, y, z] in e.added_points {
            assert!(z > 0.1 && (z - 0.3 * y).abs() < 1e-6);
        }
    }
    #[test]
    fn rejects_invalid_positions_mixed_selection_locks_and_nonquad_ends() {
        let mut m = strip();
        let r = Arc::new(m.clone());
        let plan = InsertLoop::prepare(&m, r.clone()).unwrap();
        for t in [0., 100., f64::NAN] {
            assert!(plan.preview(&m, t).is_err());
        }
        m.set_edge_selected(0, 3, true);
        assert!(InsertLoop::prepare(&m, r.clone()).is_err());
        m.set_edge_selected(0, 3, false);
        m.set_object_locked(0, true);
        assert!(InsertLoop::prepare(&m, r.clone()).is_err());
        m.set_object_locked(0, false);
        m.add_vertex([3., 0., 0.]);
        m.add_face(&[4, 6, 5]);
        assert!(InsertLoop::prepare(&m, r).is_err());
    }
}
