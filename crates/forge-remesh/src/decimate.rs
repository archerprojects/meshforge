//! MeshForge — Decimate | v1.0.0 | Thursday 31 December 2026
//!
//! Fewer triangles, the shape kept (M12; Overwatch, Tuesday 24 November
//! 2026). Free of UI: a mesh and its values in, one [`Edit`] out.
//!
//! **Method:** quadric error edge collapse (Garland and Heckbert, "Surface
//! Simplification Using Quadric Error Metrics", SIGGRAPH 1997). Each point
//! carries the sum of its triangles' plane quadrics, weighted by area; the
//! edge whose collapse costs least goes first, to the point of least error
//! (the quadric's minimum, else the better end or the middle). Ties go to
//! the lower edge, so the same input gives the same output.
//!
//! * **Points at one place are one** (an STL's own points per triangle).
//!   Faces of four or more corners in scope are cut into triangles first.
//! * **Kept:** a collapse that would fold a triangle over (its normal turned
//!   past 90°), leave one without area, or break the surface (Dey's link
//!   condition) is refused. Feature edges (sharper than the Feature Angle)
//!   and, with Keep Boundary, open edges are held by planes through them
//!   square to their faces, weighted a thousandfold (Garland and Heckbert's
//!   boundary planes). Points of locked vertex groups, and points shared
//!   with faces outside the scope, never move; an edge may still collapse
//!   onto them.
//! * **Scope:** the selection's faces, else every live face.
//! * **Vertex groups:** a collapse keeps one end's point, with its weights.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use forge_geom::{DMat3, DVec3};
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Decimate's values.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Values {
    /// Triangles to keep in scope.
    pub target: usize,
    /// Edges sharper than this, degrees, are held.
    pub feature_angle: f64,
    /// Open edges are held.
    pub keep_boundary: bool,
}

/// What [`decimate`] did.
#[derive(Debug, Default)]
pub struct Decimated {
    /// The edit, one undo step.
    pub edit: Edit,
    /// Triangles in scope before and after.
    pub before: usize,
    /// See `before`.
    pub after: usize,
    /// The largest collapse's error, mm: the root of its mean squared
    /// distance to the planes it gathered (area-weighted).
    pub error: f64,
}

/// A symmetric 4 × 4 quadric, upper triangle, and the sum of its planes'
/// weights (so a cost over it is a mean squared distance).
#[derive(Debug, Clone, Copy, Default)]
struct Quadric([f64; 10], f64);

impl Quadric {
    /// The plane through `p` with unit normal `n`, weighted `w`.
    fn plane(n: DVec3, p: DVec3, w: f64) -> Quadric {
        let d = -n.dot(p);
        let (a, b, c) = (n.x, n.y, n.z);
        Quadric(
            [
                a * a,
                a * b,
                a * c,
                a * d,
                b * b,
                b * c,
                b * d,
                c * c,
                c * d,
                d * d,
            ]
            .map(|v| v * w),
            w,
        )
    }

    fn add(&mut self, o: &Quadric) {
        for k in 0..10 {
            self.0[k] += o.0[k];
        }
        self.1 += o.1;
    }

    fn cost(&self, v: DVec3) -> f64 {
        let q = &self.0;
        let (x, y, z) = (v.x, v.y, v.z);
        (q[0] * x * x
            + 2.0 * q[1] * x * y
            + 2.0 * q[2] * x * z
            + 2.0 * q[3] * x
            + q[4] * y * y
            + 2.0 * q[5] * y * z
            + 2.0 * q[6] * y
            + q[7] * z * z
            + 2.0 * q[8] * z
            + q[9])
            .max(0.0)
    }

    /// The point of least cost, if the quadric fixes one.
    fn minimum(&self) -> Option<DVec3> {
        let q = &self.0;
        let a = DMat3::from_cols(
            DVec3::new(q[0], q[1], q[2]),
            DVec3::new(q[1], q[4], q[5]),
            DVec3::new(q[2], q[5], q[7]),
        );
        let det = a.determinant();
        let scale = q[0].abs() + q[4].abs() + q[7].abs();
        (det.abs() > 1e-12 * scale.powi(3).max(1e-300))
            .then(|| a.inverse() * -DVec3::new(q[3], q[6], q[8]))
    }
}

/// A candidate collapse in the heap: cheapest first, then the lower edge.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Candidate {
    cost: f64,
    /// The collapse's mean squared distance to its planes, mm².
    mean: f64,
    a: u32,
    b: u32,
    /// The ends' versions when costed.
    va: u32,
    vb: u32,
    to: [f64; 3],
}

impl Eq for Candidate {}

impl Ord for Candidate {
    fn cmp(&self, o: &Self) -> Ordering {
        o.cost
            .total_cmp(&self.cost)
            .then_with(|| (o.a, o.b).cmp(&(self.a, self.b)))
    }
}

impl PartialOrd for Candidate {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// The working mesh: places, triangles over places, and what is kept.
struct Work {
    at: Vec<DVec3>,
    quadric: Vec<Quadric>,
    tris: Vec<[u32; 3]>,
    alive: Vec<bool>,
    /// Each place's live triangles.
    of: Vec<Vec<u32>>,
    /// Never moves.
    frozen: Vec<bool>,
    /// On an open edge (kept merged on collapse).
    border: Vec<bool>,
    version: Vec<u32>,
    gone: Vec<bool>,
}

impl Work {
    fn normal(&self, t: [u32; 3]) -> DVec3 {
        let (a, b, c) = (
            self.at[t[0] as usize],
            self.at[t[1] as usize],
            self.at[t[2] as usize],
        );
        (b - a).cross(c - a)
    }

    fn neighbours(&self, p: u32) -> Vec<u32> {
        let mut n: Vec<u32> = self.of[p as usize]
            .iter()
            .flat_map(|&t| self.tris[t as usize])
            .filter(|&q| q != p)
            .collect();
        n.sort_unstable();
        n.dedup();
        n
    }

    /// Where the edge `a b` would collapse to, and its cost; `None` when
    /// both ends are frozen.
    fn costed(&self, a: u32, b: u32) -> Option<Candidate> {
        let (fa, fb) = (self.frozen[a as usize], self.frozen[b as usize]);
        if fa && fb {
            return None;
        }
        let mut q = self.quadric[a as usize];
        q.add(&self.quadric[b as usize]);
        let (pa, pb) = (self.at[a as usize], self.at[b as usize]);
        let to = if fa {
            pa
        } else if fb {
            pb
        } else {
            match q.minimum() {
                // Not far off the edge: a wild minimum where the quadric is
                // near flat is no good.
                Some(m) if (m - (pa + pb) / 2.0).length() <= 2.0 * (pb - pa).length() + 1e-12 => m,
                _ => [pa, pb, (pa + pb) / 2.0]
                    .into_iter()
                    .min_by(|x, y| q.cost(*x).total_cmp(&q.cost(*y)))
                    .unwrap_or(pa),
            }
        };
        let cost = q.cost(to);
        Some(Candidate {
            cost,
            mean: if q.1 > 0.0 { cost / q.1 } else { 0.0 },
            a: a.min(b),
            b: a.max(b),
            va: self.version[a.min(b) as usize],
            vb: self.version[a.max(b) as usize],
            to: to.to_array(),
        })
    }

    /// Whether collapsing `a b` to `to` keeps the surface whole and
    /// unfolded.
    fn allowed(&self, a: u32, b: u32, to: DVec3) -> bool {
        let shared: Vec<u32> = self.of[a as usize]
            .iter()
            .copied()
            .filter(|t| self.tris[*t as usize].contains(&b))
            .collect();
        if shared.is_empty() {
            return false;
        }
        // The link condition: the ends share exactly the far corners of the
        // triangles on the edge.
        let (na, nb) = (self.neighbours(a), self.neighbours(b));
        let common = na.iter().filter(|x| nb.binary_search(x).is_ok()).count();
        if common != shared.len() {
            return false;
        }
        // Two open-edge points joined across the inside pinch the surface.
        if shared.len() == 2 && self.border[a as usize] && self.border[b as usize] {
            return false;
        }
        // No triangle folds over or loses its area.
        for &p in &[a, b] {
            for &t in &self.of[p as usize] {
                let tri = self.tris[t as usize];
                if tri.contains(&a) && tri.contains(&b) {
                    continue;
                }
                let before = self.normal(tri);
                let moved = tri.map(|v| if v == a || v == b { u32::MAX } else { v });
                let corner = |v: u32| {
                    if v == u32::MAX {
                        to
                    } else {
                        self.at[v as usize]
                    }
                };
                let (x, y, z) = (corner(moved[0]), corner(moved[1]), corner(moved[2]));
                let after = (y - x).cross(z - x);
                if after.length_squared() <= 1e-12 * before.length_squared().max(1e-300)
                    || after.dot(before) <= 0.0
                {
                    return false;
                }
            }
        }
        true
    }

    /// Collapses `b` into `a` at `to`; returns the triangles removed.
    fn collapse(&mut self, a: u32, b: u32, to: DVec3) -> usize {
        // Keep the frozen end, if one is.
        let (keep, drop) = if self.frozen[b as usize] {
            (b, a)
        } else {
            (a, b)
        };
        let mut removed = 0;
        let drop_tris = std::mem::take(&mut self.of[drop as usize]);
        for t in drop_tris {
            let tri = &mut self.tris[t as usize];
            if tri.contains(&keep) {
                self.alive[t as usize] = false;
                removed += 1;
                for &v in tri.iter() {
                    if v != drop {
                        self.of[v as usize].retain(|&x| x != t);
                    }
                }
            } else {
                for v in tri.iter_mut() {
                    if *v == drop {
                        *v = keep;
                    }
                }
                self.of[keep as usize].push(t);
            }
        }
        self.at[keep as usize] = to;
        let qd = self.quadric[drop as usize];
        self.quadric[keep as usize].add(&qd);
        self.border[keep as usize] |= self.border[drop as usize];
        self.version[keep as usize] += 1;
        self.version[drop as usize] += 1;
        self.gone[drop as usize] = true;
        removed
    }
}

/// Decimates `mesh` by `values`: the faces in scope replaced, one edit.
pub fn decimate(mesh: &RawMesh, values: &Values) -> Decimated {
    let (place, places) = mesh.coincident_groups();
    let pos = |v: u32| DVec3::from(mesh.positions()[v as usize].map(f64::from));
    let mut at = vec![DVec3::ZERO; places];
    let mut first = vec![u32::MAX; places];
    for (v, &g) in place.iter().enumerate() {
        let g = g as usize;
        if first[g] == u32::MAX {
            first[g] = v as u32;
            at[g] = pos(v as u32);
        }
    }
    // Scope: the selection's faces (all their points chosen), else all.
    let scope_points = forge_mesh::selection::moving_points(mesh);
    let mut chosen = vec![scope_points.is_empty(); mesh.vertex_count()];
    for &p in &scope_points {
        chosen[p as usize] = true;
    }
    let live: Vec<usize> = (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f))
        .collect();
    let (inside, outside): (Vec<usize>, Vec<usize>) = live
        .into_iter()
        .partition(|&f| mesh.face(f).iter().all(|&v| chosen[v as usize]));
    let mut frozen = vec![false; places];
    for &f in &outside {
        for &v in mesh.face(f) {
            frozen[place[v as usize] as usize] = true;
        }
    }
    for g in mesh.vertex_groups().iter().filter(|g| g.locked) {
        for v in 0..mesh.vertex_count() {
            if g.weight(v).is_some() {
                frozen[place[v] as usize] = true;
            }
        }
    }
    // Triangles over places; ones that lost their area to welding dropped.
    let mut tris: Vec<[u32; 3]> = Vec::new();
    for &f in &inside {
        let c: Vec<u32> = mesh.face(f).iter().map(|&v| place[v as usize]).collect();
        for i in 1..c.len().saturating_sub(1) {
            let t = [c[0], c[i], c[i + 1]];
            if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
                tris.push(t);
            }
        }
    }
    let before = tris.len();
    let mut out = Decimated {
        before,
        after: before,
        ..Decimated::default()
    };
    if before <= values.target || before == 0 {
        return out;
    }
    let mut w = Work {
        quadric: vec![Quadric::default(); places],
        alive: vec![true; tris.len()],
        of: vec![Vec::new(); places],
        border: vec![false; places],
        version: vec![0; places],
        gone: vec![false; places],
        frozen,
        at,
        tris,
    };
    for (t, tri) in w.tris.iter().enumerate() {
        for &v in tri {
            w.of[v as usize].push(t as u32);
        }
    }
    // Face planes, by area.
    let normals: Vec<DVec3> = w.tris.iter().map(|&t| w.normal(t)).collect();
    for (t, tri) in w.tris.iter().enumerate() {
        let n = normals[t];
        let area = n.length() / 2.0;
        if let Some(u) = n.try_normalize() {
            let q = Quadric::plane(u, w.at[tri[0] as usize], area);
            for &v in tri {
                w.quadric[v as usize].add(&q);
            }
        }
    }
    // Edges: each with its triangles; open and feature edges held.
    let mut edges: Vec<(u32, u32, u32)> = Vec::new();
    for (t, tri) in w.tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            edges.push((a.min(b), a.max(b), t as u32));
        }
    }
    edges.sort_unstable();
    let cos_feature = values.feature_angle.to_radians().cos();
    let mut unique: Vec<(u32, u32)> = Vec::new();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i;
        while j < edges.len() && (edges[j].0, edges[j].1) == (edges[i].0, edges[i].1) {
            j += 1;
        }
        let (a, b) = (edges[i].0, edges[i].1);
        unique.push((a, b));
        let faces: Vec<u32> = edges[i..j].iter().map(|e| e.2).collect();
        let open = faces.len() == 1;
        let sharp = faces.len() == 2 && {
            let (n0, n1) = (
                normals[faces[0] as usize].normalize_or_zero(),
                normals[faces[1] as usize].normalize_or_zero(),
            );
            n0.dot(n1) < cos_feature
        };
        if open {
            w.border[a as usize] = true;
            w.border[b as usize] = true;
        }
        if (open && values.keep_boundary) || sharp || faces.len() > 2 {
            let (pa, pb) = (w.at[a as usize], w.at[b as usize]);
            let along = pb - pa;
            for &f in &faces {
                let n = normals[f as usize];
                if let Some(side) = along.cross(n).try_normalize() {
                    let q = Quadric::plane(side, pa, 1000.0 * along.length_squared());
                    w.quadric[a as usize].add(&q);
                    w.quadric[b as usize].add(&q);
                }
            }
        }
        i = j;
    }
    let mut heap: BinaryHeap<Candidate> =
        unique.iter().filter_map(|&(a, b)| w.costed(a, b)).collect();
    let mut count = before;
    let mut worst = 0.0f64;
    while count > values.target {
        let Some(c) = heap.pop() else { break };
        let (a, b) = (c.a, c.b);
        if w.gone[a as usize]
            || w.gone[b as usize]
            || w.version[a as usize] != c.va
            || w.version[b as usize] != c.vb
        {
            continue;
        }
        let to = DVec3::from(c.to);
        if !w.allowed(a, b, to) {
            continue;
        }
        count -= w.collapse(a, b, to);
        worst = worst.max(c.mean);
        let keep = if w.gone[a as usize] { b } else { a };
        for n in w.neighbours(keep) {
            if let Some(next) = w.costed(keep, n) {
                heap.push(next);
            }
        }
    }
    // The edit: the faces in scope out, the triangles left in, each place
    // by its first point; kept places' points moved.
    let mut edit = Edit::default();
    for &f in &inside {
        edit.removed.push(f as u32);
    }
    for (t, tri) in w.tris.iter().enumerate() {
        if w.alive[t] {
            edit.added_faces
                .push(tri.iter().map(|&p| first[p as usize]).collect());
        }
    }
    for (v, &g) in place.iter().enumerate() {
        let g = g as usize;
        if w.gone[g] || w.frozen[g] {
            continue;
        }
        let before = mesh.positions()[v];
        let p = w.at[g];
        let after = [p.x as f32, p.y as f32, p.z as f32];
        if after != before {
            edit.moved.push((v as u32, before, after));
        }
    }
    out.after = count;
    out.error = worst.sqrt();
    out.edit = edit;
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;

    fn grid(n: usize, z: impl Fn(f64, f64) -> f64) -> RawMesh {
        let mut m = RawMesh::new("grid");
        for y in 0..=n {
            for x in 0..=n {
                let (fx, fy) = (x as f64, y as f64);
                m.add_vertex([fx as f32, fy as f32, z(fx, fy) as f32]);
            }
        }
        let at = |x: usize, y: usize| (y * (n + 1) + x) as u32;
        for y in 0..n {
            for x in 0..n {
                m.add_face(&[at(x, y), at(x + 1, y), at(x + 1, y + 1)]);
                m.add_face(&[at(x, y), at(x + 1, y + 1), at(x, y + 1)]);
            }
        }
        m
    }

    fn applied(m: &RawMesh, e: Edit) -> RawMesh {
        let mut out = m.clone();
        History::default().apply(&mut out, e);
        out
    }

    /// Every edge of live faces used by one or two faces; no face folded
    /// (normals all one way for a flat sheet facing +Z is checked apart).
    fn manifold(m: &RawMesh) -> bool {
        let (place, _) = m.coincident_groups();
        let mut e: Vec<(u32, u32)> = Vec::new();
        for f in (0..m.face_count()).filter(|&f| m.is_live(f)) {
            let c = m.face(f);
            for k in 0..c.len() {
                let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
                e.push((a.min(b), a.max(b)));
            }
        }
        e.sort_unstable();
        e.chunk_by(|x, y| x == y).all(|r| r.len() <= 2)
    }

    #[test]
    fn a_flat_sheet_halves_stays_flat_and_keeps_its_edge() {
        let m = grid(20, |_, _| 0.0);
        let d = decimate(
            &m,
            &Values {
                target: 400,
                feature_angle: 30.0,
                keep_boundary: true,
            },
        );
        assert!(d.after <= 400 && d.after >= 390, "{}", d.after);
        let out = applied(&m, d.edit);
        assert!(manifold(&out));
        for f in (0..out.face_count()).filter(|&f| out.is_live(f)) {
            let c = out.face(f);
            let p = |v: u32| DVec3::from(out.positions()[v as usize].map(f64::from));
            let n = (p(c[1]) - p(c[0])).cross(p(c[2]) - p(c[0]));
            assert!(n.z > 0.0, "no face folded");
            for &v in c {
                assert_eq!(out.positions()[v as usize][2], 0.0, "flat");
            }
        }
        // The border's corners stay where they were.
        let has = |x: f32, y: f32| out.positions().iter().any(|p| p[0] == x && p[1] == y);
        assert!(has(0.0, 0.0) && has(20.0, 20.0) && has(0.0, 20.0) && has(20.0, 0.0));
    }

    #[test]
    fn a_curved_sheet_meets_its_target_and_does_so_the_same_each_time() {
        let m = grid(30, |x, y| (x * 0.3).sin() * 2.0 + (y * 0.2).cos());
        let values = Values {
            target: 600,
            feature_angle: 30.0,
            keep_boundary: true,
        };
        let one = decimate(&m, &values);
        let two = decimate(&m, &values);
        assert!(one.after <= 600 && one.after >= 594, "{}", one.after);
        assert_eq!(one.edit.added_faces, two.edit.added_faces, "deterministic");
        assert!(one.error < 0.5, "{}", one.error);
        assert!(manifold(&applied(&m, one.edit)));
    }

    #[test]
    fn a_box_keeps_its_corners_and_a_selection_limits_it() {
        // A 10 mm box of 10 × 10 quads a side.
        let mut m = RawMesh::new("box");
        let n = 10i64;
        let mut index = std::collections::HashMap::new();
        let mut point = |m: &mut RawMesh, p: [i64; 3]| {
            *index
                .entry(p)
                .or_insert_with(|| m.add_vertex(p.map(|c| c as f32)))
        };
        for axis in 0..3 {
            for side in [0, n] {
                for i in 0..n {
                    for j in 0..n {
                        let corner = |a: i64, b: i64| {
                            let mut p = [0i64; 3];
                            p[axis] = side;
                            p[(axis + 1) % 3] = a;
                            p[(axis + 2) % 3] = b;
                            p
                        };
                        let mut q: Vec<u32> = [
                            corner(i, j),
                            corner(i + 1, j),
                            corner(i + 1, j + 1),
                            corner(i, j + 1),
                        ]
                        .into_iter()
                        .map(|p| point(&mut m, p))
                        .collect();
                        if side == 0 {
                            q.reverse();
                        }
                        m.add_face(&q);
                    }
                }
            }
        }
        let d = decimate(
            &m,
            &Values {
                target: 120,
                feature_angle: 30.0,
                keep_boundary: true,
            },
        );
        assert!(d.after <= 120, "{}", d.after);
        let out = applied(&m, d.edit);
        assert!(manifold(&out));
        // Every corner of the box is still a point of it, and no point left
        // the box's faces.
        for c in 0..8 {
            let want = [0, 1, 2].map(|k| if c & (1 << k) != 0 { 10.0 } else { 0.0 });
            assert!(out.positions().contains(&want), "corner {want:?}");
        }
        for f in (0..out.face_count()).filter(|&f| out.is_live(f)) {
            for &v in out.face(f) {
                let p = out.positions()[v as usize];
                assert!(
                    p.iter().any(|&c| c.abs() < 1e-4 || (c - 10.0).abs() < 1e-4),
                    "{p:?} off the box"
                );
            }
        }
        // A selection: one side's faces only change.
        let mut sel = m.clone();
        for f in 0..100 {
            sel.set_selected(f, true);
        }
        for f in 0..100 {
            for &v in sel.face(f).to_vec().iter() {
                sel.set_point_selected(v as usize, true);
            }
        }
        let d = decimate(
            &sel,
            &Values {
                target: 50,
                feature_angle: 30.0,
                keep_boundary: true,
            },
        );
        assert!(
            d.edit.removed.iter().all(|&f| f < 100),
            "only the chosen side"
        );
    }
}
