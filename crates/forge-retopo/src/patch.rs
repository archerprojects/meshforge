//! MeshForge — Patch Fill (M16) | v1.0.0 | Thursday 31 December 2026

use crate::draw::Reference;
use forge_geom::{DVec3, bvh::TriangleBvh, predicates::crossing_pairs};
use forge_mesh::{
    history::Edit,
    raw::RawMesh,
    selection::{self, Kind},
    topology::Topology,
};

const SELECT: &str = "Select one or more edges on a single open boundary";
const FOLD: &str = "Patch folds or faces away from the reference";
const MISS: &str = "Patch cannot reach the original surface";

/// The exterior half-edges already run against their incident faces.
/// A single edge identifies a rim; never silently fill other holes.
fn boundary(m: &RawMesh) -> Result<Vec<u32>, &'static str> {
    let count = m.selected_edges().len();
    if count == 0 {
        return Err(SELECT);
    }
    if m.object_locked(m.active_object()) {
        return Err("Unlock the active object first");
    }
    let t = Topology::promote(m).map_err(|_| "Repair non-manifold geometry before Patch Fill")?;
    for cycle in t.boundaries() {
        let mut ring = Vec::new();
        let mut matches = 0;
        let mut visible = true;
        for h in cycle {
            let link = t.links(h).unwrap();
            let side = t.links(link.twin).unwrap();
            let f = t.raw_face(side.face.unwrap()).unwrap() as usize;
            visible &= m.face_visible(f) && m.object_of(f) == m.active_object();
            let a = t.links(side.next).unwrap().point;
            matches += usize::from(m.is_edge_selected(a, side.point));
            ring.push(a);
        }
        if matches == count {
            if !visible {
                return Err("Choose a visible boundary on the active object");
            }
            if ring.len() < 4 || !ring.len().is_multiple_of(2) {
                return Err("A quad patch needs an even boundary of at least four edges");
            }
            if ring.len() > 256 {
                return Err("Patch Fill supports up to 256 boundary edges");
            }
            return Ok(ring);
        }
    }
    Err(SELECT)
}

fn point(m: &RawMesh, i: u32) -> DVec3 {
    DVec3::from_array(m.positions()[i as usize].map(f64::from))
}

/// Choose four opposing corners by turning angle. Prefer balanced
/// dimensions when a circular boundary has no distinct corners.
fn layout(m: &RawMesh, ring: &mut [u32]) -> (usize, usize) {
    let n = ring.len();
    let p = |i: usize| point(m, ring[i % n]);
    let turn: Vec<_> = (0..n)
        .map(|i| {
            1. + (p(i + n - 1) - p(i))
                .normalize_or_zero()
                .dot((p(i + 1) - p(i)).normalize_or_zero())
        })
        .collect();
    let mut best = f64::NEG_INFINITY;
    let mut start = 0;
    let mut width = 1;
    for a in 0..n / 2 {
        for w in 1..n / 2 {
            let h = n / 2 - w;
            let score = turn[a]
                + turn[a + n / 2]
                + turn[a + w]
                + turn[(a + w + n / 2) % n]
                + 0.001 * (w.min(h) as f64 / w.max(h) as f64);
            if score > best {
                best = score;
                start = a;
                width = w;
            }
        }
    }
    ring.rotate_left(start);
    (width, n / 2 - width)
}

/// Interpolate between all four sides (Coons patch), reusing every
/// existing boundary ID. Only new interior vertices are projected.
pub fn build(m: &RawMesh, original: &RawMesh) -> Result<Edit, &'static str> {
    let mut ring = boundary(m)?;
    let (w, h) = layout(m, &mut ring);
    let n = ring.len();
    let rim = |i: usize| point(m, ring[i % n]);
    let object = if original.object_count() == m.object_count() {
        m.active_object()
    } else {
        original.active_object()
    };
    let tris: Vec<_> = original
        .display_triangles()
        .filter(|(f, _)| original.face_visible(*f) && original.object_of(*f) == object)
        .flat_map(|(_, t)| t)
        .collect();
    if tris.is_empty() {
        return Err(MISS);
    }
    let tree = TriangleBvh::build(original.positions(), &tris);
    let reference = Reference::new(&tree, original.positions(), &tris);
    let mut edit = selection::none(m, Kind::Edges).into_edit();
    let mut ids = Vec::new();
    let mut pts = Vec::new();
    let step = (0..n)
        .map(|i| rim(i).distance(rim(i + 1)))
        .fold(0., f64::max);
    for y in 0..=h {
        let v = y as f64 / h as f64;
        for x in 0..=w {
            let u = x as f64 / w as f64;
            let i = if y == 0 {
                x
            } else if x == w {
                w + y
            } else if y == h {
                2 * w + h - x
            } else if x == 0 {
                n - y
            } else {
                n
            };
            if i < n {
                ids.push(ring[i]);
                pts.push(rim(i));
            } else {
                let edges = rim(x).lerp(rim(2 * w + h - x), v) + rim(n - y).lerp(rim(w + y), u);
                let corners = rim(0)
                    .lerp(rim(w), u)
                    .lerp(rim(2 * w + h).lerp(rim(w + h), u), v);
                let q = edges - corners;
                let hit = reference.snap(q).ok_or(MISS)?;
                if q.distance(hit.point) > step {
                    return Err(MISS);
                }
                ids.push((m.vertex_count() + edit.added_points.len()) as u32);
                let p = hit.point.as_vec3();
                pts.push(p.as_dvec3());
                edit.added_points.push(p.to_array());
            }
        }
    }
    for y in 0..h {
        for x in 0..w {
            let i = y * (w + 1) + x;
            let cell = [i, i + 1, i + w + 2, i + w + 1];
            let p = cell.map(|j| pts[j]);
            let center = p.iter().sum::<DVec3>() * 0.25;
            let hit = reference.snap(center).ok_or(MISS)?;
            if hit.point.distance(center) > step {
                return Err(MISS);
            }
            for k in 0..4 {
                let a = p[(k + 1) % 4] - p[k];
                let b = p[(k + 3) % 4] - p[k];
                if a.cross(b).dot(hit.normal) <= 1e-7 * a.length() * b.length() {
                    return Err(FOLD);
                }
            }
            edit.added_faces.push(cell.map(|j| ids[j]).to_vec());
        }
    }
    let mut result = m.clone();
    for &p in &edit.added_points {
        result.add_vertex(p);
    }
    for f in &edit.added_faces {
        result.add_face(f);
    }
    Topology::promote(&result).map_err(|_| FOLD)?;
    let t = result.triangles();
    let start = t.len() / 3 - edit.added_faces.len() * 2;
    let bvh = TriangleBvh::build(result.positions(), &t);
    let mut crosses = false;
    crossing_pairs(result.positions(), &t, &bvh, |a, b| {
        crosses |= a.max(b) as usize >= start
    });
    if crosses {
        return Err("Patch intersects the mesh");
    }
    Ok(edit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;
    fn grid(w: usize, h: usize) -> (RawMesh, RawMesh) {
        let mut m = RawMesh::new("arched");
        let id = |x: usize, y: usize| (x + y * (w + 3)) as u32;
        for y in 0..h + 3 {
            for x in 0..w + 3 {
                m.add_vertex([
                    x as f32,
                    y as f32,
                    if x > 1 && x <= w && y > 1 && y <= h {
                        0.25
                    } else {
                        0.
                    },
                ]);
            }
        }
        for y in 0..h + 2 {
            for x in 0..w + 2 {
                m.add_face(&[id(x, y), id(x + 1, y), id(x + 1, y + 1), id(x, y + 1)]);
            }
        }
        let original = m.clone();
        for y in 1..=h {
            for x in 1..=w {
                m.set_removed(y * (w + 2) + x, true);
            }
        }
        m.set_edge_selected(id(1, 1), id(2, 1), true);
        (m, original)
    }
    #[test]
    fn projected_grid_closes_only_the_inner_loop_and_undo_restores_it() {
        for (w, h) in [(1, 1), (1, 4), (2, 2), (3, 2), (4, 5)] {
            let (mut m, r) = grid(w, h);
            let e = build(&m, &r).unwrap();
            assert_eq!(e.added_faces.len(), w * h);
            assert_eq!(e.added_points.len(), (w - 1) * (h - 1));
            let t = r.triangles();
            let tree = TriangleBvh::build(r.positions(), &t);
            let reference = Reference::new(&tree, r.positions(), &t);
            for p in &e.added_points {
                let p = DVec3::from_array(p.map(f64::from));
                assert!(p.z > 0. && reference.snap(p).unwrap().point.distance(p) < 1e-6);
            }
            let mut history = History::default();
            history.apply(&mut m, e);
            assert_eq!(Topology::promote(&m).unwrap().boundaries().len(), 1);
            assert!(history.undo(&mut m));
            assert_eq!(Topology::promote(&m).unwrap().boundaries().len(), 2);
            assert_eq!(m.selected_edges().len(), 1);
            assert!(history.redo(&mut m));
            assert_eq!(Topology::promote(&m).unwrap().boundaries().len(), 1);
        }
    }
    #[test]
    fn rejects_mixed_boundaries_outer_sheet_and_missing_reference() {
        let (mut m, r) = grid(2, 2);
        assert!(build(&m, &RawMesh::new("empty")).is_err());
        m.set_edge_selected(0, 1, true);
        assert!(build(&m, &r).is_err());
        m.set_edge_selected(6, 7, false);
        assert!(build(&m, &r).is_err());
        m.set_edge_selected(0, 1, false);
        assert!(build(&m, &r).is_err());
    }
    #[test]
    fn rejects_odd_rim() {
        let mut m = RawMesh::new("triangle");
        for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.set_edge_selected(0, 1, true);
        assert!(boundary(&m).unwrap_err().contains("even"));
    }
}
