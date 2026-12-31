//! MeshForge — Slide Loop | v1.0.0 | Thursday 31 December 2026
//! Follow Loop Select's path. Winding identifies the same side on every
//! quad, even around a closed ring where global directions would disagree.

use crate::edge_edit;
use forge_geom::DVec3;
use forge_mesh::promotion::{ZERO_AREA, ZERO_LENGTH};
use forge_mesh::{history::Edit, raw::RawMesh, select_ops::edge_loop};
use std::collections::{BTreeMap, HashSet};

/// Prepared once per selection. Each vertex has one neighbour on either side.
pub struct SlideLoop {
    rails: BTreeMap<u32, [u32; 2]>,
    quads: Vec<[u32; 4]>,
    object: u32,
    point_count: usize,
}

fn key(p: [f32; 3]) -> [u32; 3] {
    p.map(|x| if x == 0. { 0 } else { x.to_bits() })
}

impl SlideLoop {
    /// Accept one seed or the complete run through regular vertices.
    pub fn prepare(mesh: &RawMesh) -> Result<Self, &'static str> {
        let selected = mesh.selected_edges();
        let seed = *selected
            .iter()
            .min()
            .ok_or("Select An Interior Edge Or Loop")?;
        let path = edge_loop(mesh, seed);
        let edges: HashSet<_> = path.iter().copied().collect();
        if edges.is_empty() || (selected.len() != 1 && *selected != edges) {
            return Err("Select One Edge Or One Complete Loop");
        }
        // Orient the ordered run, independent of which seed was clicked.
        let mut from = path[0][0];
        if path.get(1).is_some_and(|e| e.contains(&from)) {
            from = path[0][1];
        }
        let mut directed = HashSet::new();
        for e in path {
            if !e.contains(&from) {
                return Err("Disconnected Loop");
            }
            let to = if e[0] == from { e[1] } else { e[0] };
            directed.insert([from, to]);
            from = to;
        }
        // Use the lowest edge in ascending order as the sign convention.
        let reverse = !directed.contains(edges.iter().min().unwrap());
        let pairs = edge_edit::interior_pairs(mesh, &edges)?;
        let mut rails = BTreeMap::new();
        let mut used = HashSet::new();
        let mut quads = Vec::new();
        for pair in pairs {
            let [a, b] = pair.edge;
            let flip = directed.contains(&pair.edge) == reverse;
            for (side, (f, p, q)) in [(pair.faces[0], a, b), (pair.faces[1], b, a)]
                .into_iter()
                .enumerate()
            {
                if !used.insert(f) {
                    return Err("Loop Must Not Turn Within A Face");
                }
                let mut quad: [u32; 4] = mesh
                    .face(f as usize)
                    .try_into()
                    .map_err(|_| "Slide Loop Requires Quads On Both Sides")?;
                quads.push(quad);
                let start = quad.iter().position(|&v| v == p).unwrap();
                quad.rotate_left(start);
                let slot = side ^ usize::from(flip);
                for (v, neighbour) in [(p, quad[3]), (q, quad[2])] {
                    let rail = &mut rails.entry(v).or_insert([u32::MAX; 2])[slot];
                    if *rail != u32::MAX && *rail != neighbour {
                        return Err("Ambiguous Slide At A Pole");
                    }
                    *rail = neighbour;
                }
            }
        }
        let mut places = HashSet::new();
        for (&v, &[l, r]) in &rails {
            if l == r
                || [l, r]
                    .iter()
                    .any(|u| *u == u32::MAX || rails.contains_key(u))
            {
                return Err("Loop Needs Two Distinct Rails Per Vertex");
            }
            places.insert(key(mesh.positions()[v as usize]));
        }
        // Every incident face must be accounted for. A coincident point
        // owned by another polygon must never be pulled away from its seam.
        for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
            let c = mesh.face(f);
            for (i, &p) in c.iter().enumerate() {
                if !places.contains(&key(mesh.positions()[p as usize])) {
                    continue;
                }
                if !used.contains(&(f as u32)) || !rails.contains_key(&p) {
                    return Err("Loop Ends At A Pole Or Split Point Seam");
                }
                if [c[(i + 1) % 4], c[(i + 3) % 4]]
                    .iter()
                    .any(|&q| mesh.is_feature(p, q))
                {
                    return Err("Cannot Move A Tagged Feature");
                }
            }
        }
        Ok(Self {
            rails,
            quads,
            object: mesh.active_object(),
            point_count: mesh.vertex_count(),
        })
    }

    /// Interpolate from the unmodified source, never the previous preview.
    pub fn preview(&self, mesh: &RawMesh, percent: f64) -> Result<(RawMesh, Edit), &'static str> {
        if !percent.is_finite() || percent.abs() >= 100. || percent == 0. {
            return Err("Choose A Nonzero Slide Below 100%");
        }
        if mesh.vertex_count() != self.point_count
            || mesh.active_object() != self.object
            || mesh.object_locked(self.object)
            || !mesh.object_visible(self.object)
        {
            return Err("Active Object Changed");
        }
        let mut display = mesh.clone();
        let mut edit = Edit::default();
        let mut targets = HashSet::new();
        for (&v, rail) in &self.rails {
            let target = rail[usize::from(percent < 0.)];
            let before = mesh.positions()[v as usize];
            let end = mesh.positions()[target as usize];
            let after = std::array::from_fn(|i| {
                (f64::from(before[i])
                    + (f64::from(end[i]) - f64::from(before[i])) * (percent.abs() / 100.))
                    as f32
            });
            if after == before || !targets.insert(key(after)) {
                return Err("Slide Collapses At Mesh Precision");
            }
            display.set_position(v as usize, after);
            edit.moved.push((v, before, after));
        }
        if mesh
            .positions()
            .iter()
            .enumerate()
            .any(|(i, &p)| targets.contains(&key(p)) && !self.rails.contains_key(&(i as u32)))
        {
            return Err("Slide Would Merge Vertices");
        }
        for quad in &self.quads {
            // Test both display triangles and the other two corners too.
            let points = |m: &RawMesh| {
                quad.map(|v| DVec3::from_array(m.positions()[v as usize].map(f64::from)))
            };
            let (old, new) = (points(mesh), points(&display));
            if (new[2] - new[0]).cross(new[3] - new[1]).length() * 0.5 < ZERO_AREA {
                return Err("Slide Would Collapse A Face");
            }
            for i in 0..4 {
                let area = |p: &[DVec3; 4]| (p[(i + 1) % 4] - p[i]).cross(p[(i + 3) % 4] - p[i]);
                if new[i].distance(new[(i + 1) % 4]) < ZERO_LENGTH
                    || area(&old).dot(area(&new)) <= 0.
                {
                    return Err("Slide Would Collapse Or Invert A Quad");
                }
            }
        }
        Ok((display, edit))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, promotion};

    fn strip(closed: bool) -> RawMesh {
        let mut m = RawMesh::new("strip");
        for y in [-2., 0., 1.] {
            for (i, [x, z]) in [[1., 0.], [0., 1.], [-1., 0.], [0., -1.]]
                .into_iter()
                .enumerate()
            {
                m.add_vertex_with_density(if closed { [x, y, z] } else { [i as f32, y, 0.] }, 1.25);
            }
        }
        for base in [0, 4] {
            for i in 0..if closed { 4 } else { 3 } {
                let a = base + i;
                let b = base + (i + 1) % 4;
                m.add_face(&[a, b, b + 4, a + 4]);
            }
        }
        m.set_edge_selected(5, 6, true);
        m
    }

    #[test]
    fn seed_expands_and_each_side_uses_its_own_length() {
        let mut m = strip(false);
        m.insert_vertex_group(0, "weights".into());
        m.set_weight(0, 5, Some(0.375));
        let original = m.clone();
        let plan = SlideLoop::prepare(&m).unwrap();
        for (pct, y) in [(50., 0.5), (-50., -1.), (25., 0.25)] {
            let (display, edit) = plan.preview(&m, pct).unwrap();
            assert_eq!(edit.moved.len(), 4);
            assert_eq!(display.triangles(), original.triangles());
            assert!(promotion::validate(&display).can_promote());
            for i in 4..8 {
                assert_eq!(display.positions()[i][1], y);
            }
            assert_eq!(m, original);
            let mut history = History::default();
            history.apply(&mut m, edit);
            assert_eq!(m, display);
            assert_eq!(m.vertex_groups(), original.vertex_groups());
            assert_eq!(m.density(5), original.density(5));
            assert_eq!(m.selected_edges(), original.selected_edges());
            assert!(history.undo(&mut m));
            assert_eq!(m, original);
            assert!(history.redo(&mut m));
            assert_eq!(m, display);
            assert!(history.undo(&mut m));
        }
    }

    #[test]
    fn closed_ring_direction_is_stable_for_every_seed_and_full_selection() {
        let mut m = strip(true);
        let ring = [[4, 5], [5, 6], [6, 7], [7, 4]];
        for seed in ring.into_iter().map(Some).chain([None]) {
            for [a, b] in ring {
                m.set_edge_selected(a, b, seed.is_none() || seed == Some([a, b]));
            }
            let plan = SlideLoop::prepare(&m).unwrap();
            for pct in [-20., 40.] {
                let (display, edit) = plan.preview(&m, pct).unwrap();
                assert_eq!(edit.moved.len(), 4);
                for i in 4..8 {
                    assert_eq!(display.positions()[i][1], if pct < 0. { -0.4 } else { 0.4 });
                }
                assert!(promotion::validate(&display).can_promote());
            }
        }
    }

    #[test]
    fn reject_partial_boundary_and_unrelated_selections() {
        let mut m = strip(false);
        m.set_edge_selected(4, 5, true);
        assert!(SlideLoop::prepare(&m).is_err());
        m.set_edge_selected(6, 7, true);
        assert!(SlideLoop::prepare(&m).is_ok());
        m.set_edge_selected(1, 5, true);
        assert!(SlideLoop::prepare(&m).is_err());
        let mut m = strip(false);
        m.set_edge_selected(5, 6, false);
        assert!(SlideLoop::prepare(&m).is_err());
        m.set_edge_selected(0, 1, true);
        assert!(SlideLoop::prepare(&m).is_err());
    }

    #[test]
    fn refuse_locked_hidden_cross_object_tagged_and_split_seams() {
        let mut m = strip(false);
        m.set_object_locked(0, true);
        assert!(SlideLoop::prepare(&m).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(SlideLoop::prepare(&m).is_err());
        m.set_object_visible(0, true);
        m.insert_object(1, "neighbour".into());
        m.set_object_of(0, 1);
        assert!(SlideLoop::prepare(&m).is_err());
        for e in [[4, 5], [1, 5], [6, 10]] {
            let mut m = strip(false);
            History::default().apply(
                &mut m,
                Edit {
                    toggled_features: vec![e],
                    ..Edit::default()
                },
            );
            assert!(SlideLoop::prepare(&m).is_err());
        }
        let mut m = strip(false);
        m.set_removed(4, true);
        let split = m.add_vertex(m.positions()[5]);
        m.add_face(&[split, 6, 10, 9]);
        assert!(promotion::validate(&m).can_promote());
        assert!(SlideLoop::prepare(&m).is_err());
    }

    #[test]
    fn refuse_collapse_collision_and_inverted_quads() {
        let mut m = strip(false);
        let plan = SlideLoop::prepare(&m).unwrap();
        for pct in [0., 100., -100., 101., f64::NAN, f64::INFINITY, 99.9999] {
            assert!(plan.preview(&m, pct).is_err());
        }
        m.add_vertex([1., 0.5, 0.]);
        assert!(SlideLoop::prepare(&m).unwrap().preview(&m, 50.).is_err());
        let mut m = strip(false);
        // Both rows start convex. The long left rail eventually folds
        // the sheared lower row even though no endpoint is reached.
        for i in 0..4 {
            m.set_position(i, [4. + i as f32, -2., 0.]);
        }
        m.set_position(8, [0., 4., 0.]);
        let plan = SlideLoop::prepare(&m).unwrap();
        assert!(plan.preview(&m, 10.).is_ok());
        assert_eq!(
            plan.preview(&m, 75.).unwrap_err(),
            "Slide Would Collapse Or Invert A Quad"
        );
    }
}
