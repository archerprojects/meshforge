//! MeshForge — surface density | v1.0.0 | Thursday 31 December 2026
//!
//! Walk display triangles through paired sides within the brush footprint.
//! Exact endpoint positions connect STL corners without welding the mesh.
//! A stroke cannot cross a point contact, non-manifold side or object.

use forge_geom::DVec3;
use forge_mesh::{
    history::Edit,
    raw::{RawMesh, edge_key},
};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

const NONE: u32 = u32::MAX;

/// Brush destination. Density is a control value, not a displacement.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    /// Smaller quads.
    #[default]
    Finer,
    /// Larger quads.
    Coarser,
    /// Return toward the neutral value.
    Erase,
}

/// Indexed like the picker's display triangles.
#[derive(Clone)]
pub struct Surface {
    pub(crate) triangles: Arc<Vec<[u32; 3]>>,
    pub(crate) faces: Arc<Vec<u32>>,
    pub(crate) neighbours: Arc<Vec<[u32; 3]>>,
    pub(crate) island: Arc<Vec<u32>>,
    writable: Arc<Vec<bool>>,
    visible: Arc<Vec<bool>>,
}

impl Surface {
    /// Construct once per shape and object configuration on a worker.
    pub fn build(mesh: &RawMesh) -> Self {
        let obj = mesh.active_object();
        let enabled = mesh.object_visible(obj) && !mesh.object_locked(obj);
        let (places, _) = mesh.coincident_groups();
        let mut triangles = Vec::with_capacity(mesh.triangle_count());
        let mut faces = Vec::with_capacity(triangles.capacity());
        let mut visible = Vec::new();
        let mut sides = Vec::new();
        let mut island = Vec::new();
        for (f, tri) in mesh.display_triangles() {
            let object = mesh.object_of(f);
            let t = triangles.len() as u32;
            triangles.push(tri);
            faces.push(f as u32);
            visible.push(mesh.face_visible(f));
            if enabled && object == obj && mesh.face_visible(f) {
                let keys = tri.map(|v| places[v as usize]);
                if keys[0] != keys[1] && keys[1] != keys[2] && keys[2] != keys[0] {
                    island.push(t);
                    for i in 0..3 {
                        sides.push((edge_key(keys[i], keys[(i + 1) % 3]), t, i as u8));
                    }
                    continue;
                }
            }
            island.push(NONE);
        }
        drop(places);
        let mut neighbours = vec![[NONE; 3]; triangles.len()];
        sides.sort_unstable();
        for group in sides.chunk_by(|x, y| x.0 == y.0) {
            if let [(_, a, i), (_, b, j)] = group {
                neighbours[*a as usize][*i as usize] = *b;
                neighbours[*b as usize][*j as usize] = *a;
            }
        }
        drop(sides);
        let mut stack = Vec::new();
        for t in 0..triangles.len() as u32 {
            if island[t as usize] != t {
                continue;
            }
            stack.push(t);
            while let Some(f) = stack.pop() {
                for n in neighbours[f as usize] {
                    if n != NONE && island[n as usize] != t {
                        island[n as usize] = t;
                        stack.push(n);
                    }
                }
            }
        }
        // A shared vertex would change another island or a locked object.
        let mut owner = vec![None; mesh.vertex_count()];
        for (&tri, &id) in triangles.iter().zip(&island) {
            for v in tri {
                let old = owner[v as usize].get_or_insert(id);
                if *old != id {
                    *old = NONE;
                }
            }
        }
        let writable = owner
            .into_iter()
            .map(|id| id.is_some_and(|i| i != NONE))
            .collect();
        Self {
            triangles: Arc::new(triangles),
            faces: Arc::new(faces),
            neighbours: Arc::new(neighbours),
            island: Arc::new(island),
            writable: Arc::new(writable),
            visible: Arc::new(visible),
        }
    }

    /// Hidden triangles may be skipped, visible locked ones occlude a dab.
    pub fn visible(&self, t: u32) -> bool {
        self.visible[t as usize]
    }
    /// Candidate for a stroke on the active object.
    pub fn accepts(&self, t: u32) -> bool {
        self.island[t as usize] != NONE
    }

    /// Reset only painted, editable points on the active object.
    pub fn reset(&self, mesh: &RawMesh) -> Edit {
        let mut edit = Edit::default();
        for (v, &ok) in self.writable.iter().enumerate() {
            if ok && mesh.density(v as u32) != 0.5 {
                edit.painted.push((v as u32, mesh.density(v as u32), 0.5));
            }
        }
        edit
    }
}

/// Strongest dab per point makes a pass independent of event rate.
pub struct Stroke {
    island: Option<u32>,
    target: f64,
    strength: f64,
    radius: f64,
    influence: HashMap<u32, f64>,
}
impl Stroke {
    /// Radius in millimetres, strength from zero to one.
    pub fn new(mode: Mode, radius: f64, strength: f64) -> Self {
        Self {
            island: None,
            target: match mode {
                Mode::Finer => 1.,
                Mode::Coarser => 0.,
                Mode::Erase => 0.5,
            },
            strength: strength.clamp(0., 1.),
            radius,
            influence: HashMap::new(),
        }
    }

    /// Write a preview only. An interrupted stroke leaves the mesh intact.
    pub fn dab(
        &mut self,
        s: &Surface,
        mesh: &RawMesh,
        preview: &mut [f32],
        seed: u32,
        centre: DVec3,
    ) -> bool {
        if !s.accepts(seed) || self.radius <= 0. || self.strength <= 0. {
            return false;
        }
        let id = s.island[seed as usize];
        if *self.island.get_or_insert(id) != id {
            return false;
        }
        let at = |v: u32| DVec3::from_array(mesh.positions()[v as usize].map(f64::from));
        let normal = |t: u32| {
            let [a, b, c] = s.triangles[t as usize].map(at);
            (b - a).cross(c - a)
        };
        let n = normal(seed);
        let mut visited = HashSet::new();
        let mut stack = vec![seed];
        let mut changed = false;
        while let Some(t) = stack.pop() {
            if !visited.insert(t) || n.dot(normal(t)) <= 0. {
                continue;
            }
            let tri = s.triangles[t as usize];
            for (i, &v) in tri.iter().enumerate() {
                let p = at(v);
                let next = s.neighbours[t as usize][i];
                if next != NONE && !visited.contains(&next) {
                    let d = at(tri[(i + 1) % 3]) - p;
                    let closest = p + d * ((centre - p).dot(d) / d.length_squared()).clamp(0., 1.);
                    if closest.distance_squared(centre) < self.radius * self.radius {
                        stack.push(next);
                    }
                }
                if !s.writable[v as usize] {
                    continue;
                }
                // SketchSmith smith-ops/modify.rs, Falloff::Smooth.
                let x = (1. - p.distance(centre) / self.radius).clamp(0., 1.);
                let weight = self.strength * x * x * (3. - 2. * x);
                if weight <= 0. {
                    continue;
                }
                let best = self.influence.entry(v).or_default();
                if weight <= *best {
                    continue;
                }
                *best = weight;
                let old = f64::from(mesh.density(v));
                let new = (old + (self.target - old) * weight) as f32;
                changed |= preview[v as usize] != new;
                preview[v as usize] = new;
            }
        }
        changed
    }

    /// Commit the preview as one sparse undo step, dropping unchanged points.
    pub fn finish(self, mesh: &RawMesh, preview: &[f32]) -> Edit {
        let mut edit = Edit::default();
        for v in self.influence.into_keys() {
            let old = mesh.density(v);
            let new = preview[v as usize];
            if old != new {
                edit.painted.push((v, old, new));
            }
        }
        edit.painted.sort_unstable_by_key(|e| e.0);
        edit
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;

    fn plates() -> RawMesh {
        let mut m = RawMesh::new("plates");
        for z in [0., 0.01] {
            let a = m.add_vertex([0., 0., z]);
            m.add_vertex([1., 0., z]);
            m.add_vertex([0., 1., z]);
            m.add_face(&[a, a + 1, a + 2]);
        }
        m
    }
    fn preview(m: &RawMesh) -> Vec<f32> {
        (0..m.vertex_count() as u32).map(|v| m.density(v)).collect()
    }

    #[test]
    fn strength_falloff_and_stacked_sheets() {
        let m = plates();
        let surface = Surface::build(&m);
        let mut values = preview(&m);
        let mut stroke = Stroke::new(Mode::Finer, 2., 0.5);
        assert!(stroke.dab(&surface, &m, &mut values, 0, DVec3::ZERO));
        assert!(!stroke.dab(&surface, &m, &mut values, 0, DVec3::ZERO));
        assert!(!stroke.dab(&surface, &m, &mut values, 1, DVec3::Z * 0.01));
        assert_eq!(values, [0.75, 0.625, 0.625, 0.5, 0.5, 0.5]);
        assert_eq!(preview(&m), [0.5; 6]);
    }

    #[test]
    fn stroke_erase_reset_undo_and_compaction() {
        let mut m = plates();
        let mut h = History::default();
        let surface = Surface::build(&m);
        let mut values = preview(&m);
        let mut stroke = Stroke::new(Mode::Coarser, 1., 1.);
        for p in [DVec3::ZERO, DVec3::X, DVec3::ZERO] {
            stroke.dab(&surface, &m, &mut values, 0, p);
        }
        let edit = stroke.finish(&m, &values);
        assert_eq!(edit.painted.len(), 2);
        assert!(edit.keeps_shape());
        h.apply(&mut m, edit);
        assert_eq!(preview(&m.compacted()), [0., 0., 0.5, 0.5, 0.5, 0.5]);
        assert!(h.undo(&mut m));
        assert_eq!(preview(&m), [0.5; 6]);
        assert!(!h.can_undo());
        assert!(h.redo(&mut m));
        let mut erase = Stroke::new(Mode::Erase, 0.9, 1.);
        erase.dab(&surface, &m, &mut values, 0, DVec3::ZERO);
        let edit = erase.finish(&m, &values);
        h.apply(&mut m, edit);
        assert_eq!(m.density(0), 0.5);
        assert_eq!(m.density(1), 0.);
        let edit = surface.reset(&m);
        h.apply(&mut m, edit);
        assert_eq!(preview(&m), [0.5; 6]);
        assert!(surface.reset(&m).is_empty());
        assert!(h.undo(&mut m));
        assert_eq!(m.density(1), 0.);
        assert_eq!(h.paint_revision(), 6);
    }

    #[test]
    fn protects_shared_points_and_locked_objects() {
        let mut m = plates();
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        m.set_active_object(1);
        m.add_face(&[0, 3, 4]);
        m.set_active_object(0);
        m.set_object_locked(1, true);
        let s = Surface::build(&m);
        let mut values = preview(&m);
        let mut stroke = Stroke::new(Mode::Finer, 3., 1.);
        assert!(!stroke.dab(&s, &m, &mut values, 1, DVec3::ZERO));
        assert!(stroke.dab(&s, &m, &mut values, 0, DVec3::ZERO));
        assert_eq!(values[0], 0.5);
        assert_eq!(&values[3..], &[0.5; 3]);
        m.set_object_locked(0, true);
        let locked = Surface::build(&m);
        assert!(!locked.accepts(0));
        assert!(locked.reset(&m).is_empty());
        m.set_object_visible(0, false);
        assert!(!Surface::build(&m).visible(0));
    }

    #[test]
    fn paired_stl_corners_share_dabs_but_not_a_three_way_seam() {
        let mut m = plates();
        for p in [[1., 0., 0.], [1., 1., 0.], [0., 1., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[6, 7, 8]);
        let mut values = preview(&m);
        Stroke::new(Mode::Finer, 2., 1.).dab(&Surface::build(&m), &m, &mut values, 0, DVec3::ZERO);
        assert!(values[7] > 0.5);
        assert_eq!(values[1], values[6]);
        assert_eq!(values[2], values[8]);
        m.add_face(&[1, 2, 3]);
        let mut values = preview(&m);
        Stroke::new(Mode::Finer, 2., 1.).dab(&Surface::build(&m), &m, &mut values, 0, DVec3::ZERO);
        assert_eq!(values[7], 0.5);
    }

    #[test]
    fn zero_strength_and_small_radius_do_not_add_history() {
        let m = plates();
        let mut values = preview(&m);
        for (radius, strength) in [(2., 0.), (0.01, 1.)] {
            let mut stroke = Stroke::new(Mode::Finer, radius, strength);
            stroke.dab(
                &Surface::build(&m),
                &m,
                &mut values,
                0,
                DVec3::new(0.3, 0.3, 0.),
            );
            assert!(stroke.finish(&m, &values).is_empty());
        }
    }
}
