//! MeshForge — Relax on Surface (M16) | v1.0.0 | Thursday 31 December 2026

use crate::draw::Reference;
use forge_geom::{DVec3, bvh::TriangleBvh, predicates::crossing_pairs};
use forge_mesh::{history::Edit, raw::RawMesh, selection};
use forge_remesh::smooth::{Method, SmoothValues, smooth};
use std::sync::Arc;

const FIXED: &str = "No movable points · Select uneven interior points away from features";
const FOLD: &str = "Relaxation would fold or intersect the mesh · Reduce strength";
const MISS: &str = "Cannot follow the reference surface · Reduce strength";

struct Move {
    vertex: u32,
    start: DVec3,
    tangent: DVec3,
    normal: DVec3,
    limit: f64,
}

/// One simultaneous relaxation pass. Cache the original scan and tangent
/// directions so every slider value starts from the same positions.
pub struct Relax {
    source: Arc<RawMesh>,
    triangles: Vec<u32>,
    tree: TriangleBvh,
    moves: Vec<Move>,
}

fn point(p: [f32; 3]) -> DVec3 {
    DVec3::from_array(p.map(f64::from))
}

impl Relax {
    /// Use the current feature angle and optional vertex-group threshold.
    pub fn prepare(
        mesh: &RawMesh,
        source: Arc<RawMesh>,
        angle: f64,
        groups: Option<f64>,
    ) -> Result<Self, &'static str> {
        let obj = mesh.active_object();
        if mesh.object_locked(obj) || !mesh.object_visible(obj) {
            return Err("Show and unlock the active object first");
        }
        let (places, n) = mesh.coincident_groups();
        let place = |i: u32| places[i as usize] as usize;
        let mut pinned = vec![false; n];
        let mut scale = vec![f64::INFINITY; n];
        // Protect coincident copies as a unit, including object seams.
        for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
            let face = mesh.face(f);
            if mesh.object_of(f) != obj || !mesh.face_visible(f) {
                for &v in face {
                    pinned[place(v)] = true;
                }
                continue;
            }
            for [a, b] in selection::face_edges(face) {
                let d = point(mesh.positions()[a as usize])
                    .distance(point(mesh.positions()[b as usize]));
                for v in [a, b] {
                    scale[place(v)] = scale[place(v)].min(d);
                }
            }
        }
        for (edge, _) in forge_field::features::detect(mesh, angle, groups) {
            for v in edge {
                pinned[place(v)] = true;
            }
        }
        // The shared smoother already respects selection, open rims, exact
        // position groups and locked vertex groups.
        let targets = smooth(
            mesh,
            &SmoothValues {
                method: Method::Laplacian { cotangent: false },
                steps: 1,
                keep_boundary: true,
            },
        );
        let object = if mesh.object_count() == source.object_count() {
            obj
        } else {
            source.active_object()
        };
        let triangles: Vec<_> = source
            .display_triangles()
            .filter(|(f, _)| source.object_of(*f) == object && source.face_visible(*f))
            .flat_map(|(_, t)| t)
            .collect();
        if triangles.is_empty() {
            return Err("Open a visible reference surface first");
        }
        let tree = TriangleBvh::build(source.positions(), &triangles);
        let reference = Reference::new(&tree, source.positions(), &triangles);
        let mut moves = Vec::new();
        for (vertex, before, average) in targets.moved {
            let g = place(vertex);
            if pinned[g] || !scale[g].is_finite() || scale[g] <= 0. {
                continue;
            }
            let start = point(before);
            let hit = reference.snap(start).ok_or(MISS)?;
            let limit = scale[g] * 0.5;
            if hit.point.distance(start) > limit {
                return Err(MISS);
            }
            let delta = point(average) - start;
            let tangent = delta - hit.normal * delta.dot(hit.normal);
            if tangent.length() > scale[g] * 1e-7 {
                moves.push(Move {
                    vertex,
                    start,
                    tangent,
                    normal: hit.normal,
                    limit,
                });
            }
        }
        if moves.is_empty() {
            return Err(FIXED);
        }
        Ok(Self {
            source,
            triangles,
            tree,
            moves,
        })
    }

    /// Reproject after blending. Blending after projection would leave
    /// vertices inside curved surfaces at intermediate strengths.
    pub fn preview(&self, mesh: &RawMesh, percent: f64) -> Result<(RawMesh, Edit), &'static str> {
        if !(0. < percent && percent <= 100.) {
            return Err("Choose a strength up to 100%");
        }
        let reference = Reference::new(&self.tree, self.source.positions(), &self.triangles);
        let mut display = mesh.clone();
        let mut edit = Edit::default();
        let mut changed = vec![false; mesh.vertex_count()];
        for m in &self.moves {
            let i = m.vertex as usize;
            let before = *mesh.positions().get(i).ok_or("Mesh changed")?;
            if point(before) != m.start {
                return Err("Mesh changed");
            }
            let target = m.start + m.tangent * (percent / 100.);
            let hit = reference.snap(target).ok_or(MISS)?;
            if hit.normal.dot(m.normal) <= 0. || hit.point.distance(target) > m.limit {
                return Err(MISS);
            }
            let after = hit.point.as_vec3().to_array();
            if after != before {
                display.set_position(i, after);
                edit.moved.push((m.vertex, before, after));
                changed[i] = true;
            }
        }
        if edit.moved.is_empty() {
            return Err(FIXED);
        }
        let tris = mesh.triangles();
        let mut affected = Vec::with_capacity(tris.len() / 3);
        for t in tris.as_chunks::<3>().0 {
            let moved = t.iter().any(|&i| changed[i as usize]);
            affected.push(moved);
            if moved {
                let normal = |m: &RawMesh| {
                    let [a, b, c] = [0, 1, 2].map(|j| point(m.positions()[t[j] as usize]));
                    (b - a).cross(c - a)
                };
                let old = normal(mesh);
                if old.dot(normal(&display)) <= 1e-7 * old.length_squared() {
                    return Err(FOLD);
                }
            }
        }
        let bvh = TriangleBvh::build(display.positions(), &tris);
        let mut crosses = false;
        crossing_pairs(display.positions(), &tris, &bvh, |a, b| {
            crosses |= affected[a as usize] || affected[b as usize]
        });
        if crosses || display.coincident_groups().1 != mesh.coincident_groups().1 {
            return Err(FOLD);
        }
        Ok((display, edit))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;

    fn grid() -> RawMesh {
        let mut m = RawMesh::new("Uneven grid");
        for y in 0..3 {
            for x in 0..4 {
                let u = match (x, y) {
                    (1, 1) => 0.6,
                    (2, 1) => 2.2,
                    _ => x as f32,
                };
                m.add_vertex([u, y as f32, 0.]);
            }
        }
        for i in [0, 1, 2, 4, 5, 6] {
            m.add_face(&[i, i + 1, i + 5, i + 4]);
        }
        m
    }
    fn prepare(m: &RawMesh) -> Result<Relax, &'static str> {
        Relax::prepare(m, Arc::new(m.clone()), 30., None)
    }

    #[test]
    fn strength_is_absolute_selection_and_rim_are_preserved() {
        let mut m = grid();
        m.set_point_selected(5, true);
        let plan = prepare(&m).unwrap();
        for t in [100., 25., 50., 25.] {
            let (out, e) = plan.preview(&m, t).unwrap();
            assert_eq!(e.moved.len(), 1);
            assert_eq!(e.moved[0].0, 5);
            assert!((out.positions()[5][0] - (0.6 + 0.45 * t as f32 / 100.)).abs() < 1e-6);
            for i in 0..m.vertex_count() {
                if i != 5 {
                    assert_eq!(out.positions()[i], m.positions()[i]);
                }
            }
            assert_eq!(out.triangles(), m.triangles());
        }
        for t in [0., -1., 101., f64::NAN] {
            assert!(plan.preview(&m, t).is_err());
        }
    }

    #[test]
    fn reprojects_partial_steps_to_the_original_ridge() {
        let mut m = grid();
        m.set_point_selected(5, true);
        m.set_position(5, [0.6, 1., 0.12]);
        let mut source = RawMesh::new("Ridge");
        for y in [0., 2.] {
            for [x, z] in [[0., 0.], [0.75, 0.15], [3., -0.3]] {
                source.add_vertex([x, y, z]);
            }
        }
        source.add_face(&[0, 1, 4, 3]);
        source.add_face(&[1, 2, 5, 4]);
        let plan = Relax::prepare(&m, Arc::new(source), 0., None).unwrap();
        for t in [25., 60., 100.] {
            let (out, _) = plan.preview(&m, t).unwrap();
            let [x, _, z] = out.positions()[5];
            assert!(x > 0.6);
            assert!((z - (0.15 - 0.2 * (x - 0.75).abs())).abs() < 1e-6);
        }
    }

    #[test]
    fn marked_features_locks_and_hidden_points_stay_fixed() {
        let mut m = grid();
        let mut h = History::default();
        h.apply(
            &mut m,
            Edit {
                toggled_features: vec![[1, 5]],
                ..Default::default()
            },
        );
        let (_, e) = prepare(&m).unwrap().preview(&m, 50.).unwrap();
        assert_eq!(e.moved.len(), 1);
        assert_eq!(e.moved[0].0, 6);
        h.apply(
            &mut m,
            Edit {
                toggled_hidden: vec![2],
                ..Default::default()
            },
        );
        assert!(prepare(&m).is_err());
        h.undo(&mut m);
        m.insert_vertex_group(0, "hold".into());
        m.set_weight(0, 6, Some(1.));
        m.set_vertex_group_locked(0, true);
        assert!(prepare(&m).is_err());
        m.set_vertex_group_locked(0, false);
        m.set_object_locked(0, true);
        assert!(prepare(&m).is_err());
    }

    #[test]
    fn protects_other_objects_and_rejects_distant_reference() {
        let mut m = grid();
        let other = m.insert_object(1, "Other".into());
        m.set_object_of(2, other);
        m.set_active_object(0);
        let (out, e) = prepare(&m).unwrap().preview(&m, 50.).unwrap();
        assert_eq!(e.moved.len(), 1);
        for &v in m.face(2) {
            assert_eq!(m.positions()[v as usize], out.positions()[v as usize]);
        }
        let mut far = m.clone();
        for i in 0..far.vertex_count() {
            let [x, y, _] = far.positions()[i];
            far.set_position(i, [x, y, 100.]);
        }
        assert!(Relax::prepare(&m, Arc::new(far), 30., None).is_err());
    }
}
