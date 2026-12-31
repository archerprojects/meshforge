//! MeshForge — direct quad Pole Move | v1.0.0 | Thursday 31 December 2026
//! Like M14's pole binding, relocate an existing pole without rotating
//! diagonals. Only its position changes, so every fan keeps its degree.

use forge_geom::{DVec3, bvh::TriangleBvh, predicates::pair_crosses};
use forge_mesh::{
    history::Edit,
    promotion::{ZERO_AREA, ZERO_LENGTH},
    raw::RawMesh,
    topology::Topology,
};

/// Prepared for one immutable source revision. Only the selected fan changes.
pub struct PoleMove {
    point: u32,
    object: u32,
    vertices: usize,
    fan: Vec<[u32; 4]>,
    triangles: Vec<u32>,
    fixed: usize,
    tree: TriangleBvh,
}

impl PoleMove {
    /// Locate the selected interior vertex and walk its radial edges in order.
    pub fn prepare(mesh: &RawMesh) -> Result<Self, &'static str> {
        let object = mesh.active_object();
        if mesh.object_locked(object) || !mesh.object_visible(object) {
            return Err("Unlock And Show The Active Object First");
        }
        if mesh.selected_point_count() != 1 {
            return Err("Select One Interior Three- Or Five-Edge Pole");
        }
        let topo = Topology::promote(mesh).map_err(|_| "Inspect And Repair Mesh Topology First")?;
        let side = topo
            .edges()
            .flat_map(|e| topo.pair(e).unwrap())
            .map(|h| topo.links(h).unwrap())
            .find(|l| mesh.is_point_selected(l.point as usize))
            .ok_or("Select A Connected Pole")?;
        let point = side.point;
        let mut fan = Vec::new();
        for h in topo.fan(side.origin).unwrap() {
            let l = topo.links(h).unwrap();
            let f = topo
                .raw_face(l.face.ok_or("Cannot Move A Boundary Vertex")?)
                .unwrap() as usize;
            if l.point != point {
                return Err("Cannot Move A Split Point Seam");
            }
            if mesh.object_of(f) != object {
                return Err("Pole Must Belong To The Active Object");
            }
            let mut q: [u32; 4] = mesh
                .face(f)
                .try_into()
                .map_err(|_| "Pole Requires A Complete Quad Fan")?;
            let i = q.iter().position(|&p| p == point).unwrap();
            q.rotate_left(i);
            if mesh.is_feature(point, q[1]) || mesh.is_feature(point, q[3]) {
                return Err("Cannot Move A Tagged Feature");
            }
            fan.push(q);
        }
        if !matches!(fan.len(), 3 | 5) {
            return Err("Select A Three- Or Five-Edge Pole");
        }
        drop(topo);

        // Index stationary display triangles once. Canonical point IDs let
        // the intersection test recognise coincident neighbours at STL seams.
        let (mut place, count) = mesh.coincident_groups();
        let mut rep = vec![u32::MAX; count];
        for (i, g) in place.iter_mut().enumerate() {
            let r = &mut rep[*g as usize];
            if *r == u32::MAX {
                *r = i as u32;
            }
            *g = *r;
        }
        let original = mesh.positions()[point as usize];
        let mut triangles = Vec::with_capacity(mesh.triangle_count() * 3);
        let mut moving = Vec::new();
        for (_, t) in mesh.display_triangles() {
            let canonical = t.map(|p| {
                if mesh.positions()[p as usize] == original {
                    point
                } else {
                    place[p as usize]
                }
            });
            if t.contains(&point) {
                moving.extend(canonical);
            } else {
                triangles.extend(canonical);
            }
        }
        let fixed = triangles.len() / 3;
        let tree = TriangleBvh::build(mesh.positions(), &triangles);
        triangles.extend(moving);
        Ok(Self {
            point,
            object,
            vertices: mesh.vertex_count(),
            fan,
            triangles,
            fixed,
            tree,
        })
    }

    /// One direction per incident edge, in fan order.
    pub fn degree(&self) -> usize {
        self.fan.len()
    }

    /// Move a fraction of the distance to the adjacent vertex.
    pub fn preview(
        &self,
        mesh: &RawMesh,
        direction: usize,
        percent: f64,
    ) -> Result<(RawMesh, Edit), &'static str> {
        let target = self.fan.get(direction).ok_or("Choose An Incident Edge")?[1];
        if !percent.is_finite() || percent <= 0. || percent >= 100. {
            return Err("Choose A Distance Between 0 And 100%");
        }
        if mesh.vertex_count() != self.vertices
            || mesh.active_object() != self.object
            || mesh.object_locked(self.object)
            || !mesh.object_visible(self.object)
            || !mesh.is_point_selected(self.point as usize)
        {
            return Err("Pole Selection Or Object Changed");
        }
        let v = self.point as usize;
        let before = mesh.positions()[v];
        let pos = |p: u32| DVec3::from_array(mesh.positions()[p as usize].map(f64::from));
        let a = pos(self.point);
        let after = a.lerp(pos(target), percent / 100.).as_vec3().to_array();
        if after == before || mesh.positions().contains(&after) {
            return Err("Move Would Coincide With Another Vertex");
        }
        let moved = DVec3::from_array(after.map(f64::from));
        for quad in &self.fan {
            let [_, b, c, d] = quad.map(pos);
            let normal = (c - a).cross(d - b).normalize_or_zero();
            let points = [moved, b, c, d];
            if (c - moved).cross(d - b).length() * 0.5 < ZERO_AREA {
                return Err("Move Would Collapse A Quad");
            }
            // M14's corner test, against the original normal of every quad.
            for i in 0..4 {
                let x = points[(i + 1) % 4] - points[i];
                let y = points[(i + 3) % 4] - points[i];
                if x.length() < ZERO_LENGTH
                    || x.cross(y).dot(normal) <= 0.025 * x.length() * y.length()
                {
                    return Err("Move Would Fold Or Collapse A Quad");
                }
            }
        }
        let mut display = mesh.clone();
        display.set_position(v, after);
        let points = display.positions();
        for t in self.fixed..self.triangles.len() / 3 {
            let (mut lo, mut hi) = (after, after);
            for &p in &self.triangles[t * 3..t * 3 + 3] {
                for k in 0..3 {
                    lo[k] = lo[k].min(points[p as usize][k]);
                    hi[k] = hi[k].max(points[p as usize][k]);
                }
            }
            let crosses = |u| pair_crosses(points, &self.triangles, t as u32, u);
            let mut hit = false;
            self.tree
                .overlapping(points, &self.triangles, lo, hi, |u| hit |= crosses(u));
            if hit || (self.fixed as u32..t as u32).any(crosses) {
                return Err("Move Would Intersect Another Face");
            }
        }
        Ok((
            display,
            Edit {
                moved: vec![(self.point, before, after)],
                ..Edit::default()
            },
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, test_meshes::quad_box};

    fn fan(n: u32) -> RawMesh {
        let mut m = RawMesh::new("fan");
        m.add_vertex_with_density([0.; 3], 0.8);
        for i in 0..2 * n {
            let a = std::f32::consts::PI * i as f32 / n as f32;
            m.add_vertex([a.cos(), a.sin(), 0.]);
        }
        for i in 0..n {
            m.add_face(&[0, 1 + 2 * i, 2 + 2 * i, 1 + (2 * i + 2) % (2 * n)]);
        }
        m.set_point_selected(0, true);
        m
    }

    #[test]
    fn each_direction_keeps_every_face_index_attribute_and_history() {
        for degree in [3, 5] {
            let mut m = fan(degree);
            m.insert_vertex_group(0, "mask".into());
            m.set_weight(0, 0, Some(0.6));
            let plan = PoleMove::prepare(&m).unwrap();
            assert_eq!(plan.degree(), degree as usize);
            let source = m.clone();
            let mut history = History::default();
            let mut targets = Vec::new();
            for i in 0..plan.degree() {
                let (display, edit) = plan.preview(&m, i, 20.).unwrap();
                assert_eq!(m, source);
                assert_eq!(edit.moved.len(), 1);
                let p = display.positions()[0];
                assert!(!targets.contains(&p));
                targets.push(p);
                let mut expected = source.clone();
                expected.set_position(
                    0,
                    source.positions()[plan.fan[i][1] as usize].map(|x| x * 0.2),
                );
                assert!(
                    expected.positions()[0]
                        .iter()
                        .zip(p)
                        .all(|(a, b)| (a - b).abs() < 1e-6)
                );
                expected.set_position(0, p);
                assert_eq!(display, expected);
                history.apply(&mut m, edit);
                assert_eq!(m, display);
                assert!(history.undo(&mut m));
                assert_eq!(m, source);
                assert!(history.redo(&mut m));
                assert_eq!(m, display);
                assert!(history.undo(&mut m));
            }
        }
    }

    #[test]
    fn closed_box_preserves_neighbouring_poles_and_rejects_obstacle() {
        let mut m = quad_box(2.);
        m.set_point_selected(0, true);
        let plan = PoleMove::prepare(&m).unwrap();
        let i = plan.fan.iter().position(|q| q[1] == 1).unwrap();
        let (preview, _) = plan.preview(&m, i, 50.).unwrap();
        assert_eq!(preview.positions()[0], [0., -1., 0.]);
        assert_eq!(preview.triangles(), m.triangles());
        assert_eq!(&preview.positions()[1..], &m.positions()[1..]);
        // The original left wall is x=-1. Its shifted triangle passes
        // through (-2/3,-1/3,2/3), the centroid of [3,0,4].
        for p in [[-0.8, -0.4, 0.66], [-0.5, -0.4, 0.66], [-0.65, -0.2, 0.66]] {
            m.add_vertex(p);
        }
        m.add_face(&[8, 9, 10]);
        let plan = PoleMove::prepare(&m).unwrap();
        let i = plan.fan.iter().position(|q| q[1] == 1).unwrap();
        assert!(plan.preview(&m, i, 5.).is_ok());
        assert_eq!(
            plan.preview(&m, i, 50.).unwrap_err(),
            "Move Would Intersect Another Face"
        );
    }

    #[test]
    fn reject_boundary_regular_vertex_split_and_partial_fans() {
        assert!(PoleMove::prepare(&fan(4)).is_err());
        let mut m = fan(5);
        m.set_point_selected(1, true);
        assert!(PoleMove::prepare(&m).is_err());
        m.set_point_selected(0, false);
        assert!(PoleMove::prepare(&m).is_err());
        let mut m = fan(3);
        m.set_removed(0, true);
        assert!(PoleMove::prepare(&m).is_err());
        let other = m.add_vertex([0.; 3]);
        m.add_face(&[other, 1, 2, 3]);
        assert!(PoleMove::prepare(&m).is_err());
        m.set_removed(3, true);
        m.add_face(&[0, 1, 3]);
        assert!(PoleMove::prepare(&m).is_err());
    }

    #[test]
    fn reject_tags_locked_hidden_and_cross_object_fans() {
        let mut m = fan(5);
        m.set_object_locked(0, true);
        assert!(PoleMove::prepare(&m).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(PoleMove::prepare(&m).is_err());
        m.set_object_visible(0, true);
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        assert!(PoleMove::prepare(&m).is_err());
        m.set_object_of(1, 0);
        History::default().apply(
            &mut m,
            Edit {
                toggled_features: vec![[0, 1]],
                ..Edit::default()
            },
        );
        assert!(PoleMove::prepare(&m).is_err());
    }

    #[test]
    fn reject_invalid_direction_collapses_and_folds() {
        let m = fan(3);
        let plan = PoleMove::prepare(&m).unwrap();
        assert!(plan.preview(&m, 3, 20.).is_err());
        for pct in [-5., 0., 100., f64::NAN, 99.9999] {
            assert!(plan.preview(&m, 0, pct).is_err());
        }
        // The edge 3-4 is vertical. Moving past its supporting line
        // folds the adjacent quad before reaching point 1.
        let mut m = fan(5);
        m.set_position(4, [m.positions()[3][0], 1.4, 0.]);
        let plan = PoleMove::prepare(&m).unwrap();
        let i = plan.fan.iter().position(|q| q[1] == 1).unwrap();
        assert!(plan.preview(&m, i, 10.).is_ok());
        assert_eq!(
            plan.preview(&m, i, 60.).unwrap_err(),
            "Move Would Fold Or Collapse A Quad"
        );
    }
}
