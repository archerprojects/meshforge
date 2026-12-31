//! MeshForge — dual contouring | v1.0.0 | Thursday 31 December 2026
//!
//! Adapted from SculptWerks 2c9798e, crates/werks-volume/src/extract.rs.
//! Full surface extraction, with each edge owned by its lower sample's brick.
//! Only crossed tetrahedra need stored vertices.
//!
//! * **The cells** between samples are each split into the same six
//!   tetrahedra round the cell's main diagonal (Freudenthal's split), so
//!   neighbouring cells cut their shared faces alike.
//! * **One point per tetrahedron the surface crosses.** A tetrahedron holds
//!   at most one sheet of the surface, so this is one point per sheet. It is
//!   placed where the planes through the crossings, each facing along the
//!   field's gradient there, best meet (a QEF, drawn a little toward the
//!   crossings' middle so it stays steady where the planes are nearly
//!   parallel), and kept inside its own tetrahedron (past it, at the
//!   crossings' middle). Gradients from neighbouring samples soften creases.
//! * **One face per crossed edge** of the tetrahedra: the points of every
//!   tetrahedron round that edge, in order round it, facing from inside to
//!   outside, cut into triangles the way that keeps its worst triangle best
//!   (by dynamic programming over its corners).
//!
//! The faces are the dual of the marching-tetrahedra surface, which is
//! always closed and manifold, so they are too: each face's edges are each
//! shared with exactly one other face, and the faces round each point make
//! one fan. A sample at exactly zero counts as outside, and a crossing is
//! kept a fiftieth of an edge off its ends.

mod guard;
pub mod refine;

use crate::grid::{BRICK, Grid, Slot};
use forge_geom::{DMat3, DVec3};
use forge_mesh::raw::RawMesh;
use std::collections::HashMap;
/// A tetrahedron: its cell's first sample and which of the six (the order
/// of the axes stepped through).
type TetKey = ([i64; 3], u8);
/// A tetrahedra edge: its lower sample and its step (bits for x, y, z).
type EdgeKey = ([i64; 3], u8);

/// The six orders of the axes.
const ORDERS: [[usize; 3]; 6] = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 0, 2],
    [1, 2, 0],
    [2, 0, 1],
    [2, 1, 0],
];

/// How far from an edge's end a crossing may lie, as a share of the edge,
/// so a sample at exactly zero does not draw every tetrahedron round it to
/// one place.
const OFF_END: f64 = 0.02;

/// How strongly the QEF is drawn toward the crossings' middle.
const PULL: f64 = 0.05;

/// Tetrahedron `t`'s four corners, as sample coordinates.
fn corners((cell, order): TetKey) -> [[i64; 3]; 4] {
    let o = ORDERS[order as usize];
    let mut c = [cell; 4];
    for k in 1..4 {
        c[k] = c[k - 1];
        c[k][o[k - 1]] += 1;
    }
    c
}

/// Relaxing passes over each update's new points.
const RELAX_PASSES: usize = 2;
/// How far toward its neighbours' middle a pass slides a point.
const RELAX: f64 = 0.5;

/// Whether `x` lies in tetrahedron `t` of `grid`.
fn in_tet(grid: &Grid, t: TetKey, x: DVec3) -> bool {
    let u = (x - grid.position(t.0)) / grid.voxel();
    let o = ORDERS[t.1 as usize];
    let eps = 1e-9;
    u[o[0]] <= 1.0 + eps && u[o[0]] + eps >= u[o[1]] && u[o[1]] + eps >= u[o[2]] && u[o[2]] >= -eps
}
/// The point of tetrahedron `t`, if the surface crosses it.
fn tet_point(grid: &Grid, t: TetKey) -> Option<DVec3> {
    tet_fit(grid, t).map(|(point, _)| point)
}

/// Return the fitted position and the interior centroid used for fallback.
fn tet_fit(grid: &Grid, t: TetKey) -> Option<(DVec3, DVec3)> {
    let c = corners(t);
    let v = c.map(|g| f64::from(grid.value(g)));
    let inside = v.map(|x| x < 0.0);
    if inside.iter().all(|&x| x) || inside.iter().all(|&x| !x) {
        return None;
    }
    let (mut a, mut b, mut mid, mut n) = (DMat3::ZERO, DVec3::ZERO, DVec3::ZERO, 0.0);
    for i in 0..4 {
        for j in i + 1..4 {
            if inside[i] == inside[j] {
                continue;
            }
            let s = (v[i] / (v[i] - v[j])).clamp(OFF_END, 1.0 - OFF_END);
            let p = grid.position(c[i]).lerp(grid.position(c[j]), s);
            let g = grid
                .gradient(c[i])
                .lerp(grid.gradient(c[j]), s)
                .normalize_or_zero();
            a += DMat3::from_cols(g * g.x, g * g.y, g * g.z);
            b += g * g.dot(p);
            mid += p;
            n += 1.0;
        }
    }
    mid /= n;
    let pull = PULL * grid.voxel() * grid.voxel();
    let a = a + DMat3::from_diagonal(DVec3::splat(pull / (grid.voxel() * grid.voxel())));
    let b = b + mid * (pull / (grid.voxel() * grid.voxel()));
    let x = if a.determinant().abs() > 1e-12 {
        a.inverse() * b
    } else {
        mid
    };
    // Kept inside its own tetrahedron, so no two points meet and the faces
    // round an edge stay round it; past it, the crossings' middle (always
    // inside: it is an average of points on the tetrahedron's edges).
    Some((if in_tet(grid, t, x) { x } else { mid }, mid))
}

/// The tetrahedra with edge `e`, each with its other two corners.
fn round_edge((a, bits): EdgeKey) -> Vec<(TetKey, [[i64; 3]; 2])> {
    let d = [
        (bits & 1) as i64,
        ((bits >> 1) & 1) as i64,
        ((bits >> 2) & 1) as i64,
    ];
    let b = [a[0] + d[0], a[1] + d[1], a[2] + d[2]];
    let mut out = Vec::new();
    // Every cell holding both ends.
    for z in b[2] - 1..=a[2] {
        for y in b[1] - 1..=a[1] {
            for x in b[0] - 1..=a[0] {
                let cell = [x, y, z];
                for o in 0..6u8 {
                    let c = corners((cell, o));
                    let (Some(i), Some(j)) = (
                        c.iter().position(|&q| q == a),
                        c.iter().position(|&q| q == b),
                    ) else {
                        continue;
                    };
                    let rest: Vec<[i64; 3]> =
                        (0..4).filter(|&k| k != i && k != j).map(|k| c[k]).collect();
                    out.push(((cell, o), [rest[0], rest[1]]));
                }
            }
        }
    }
    out
}

/// The tetrahedra round an edge in order round it: each shares a corner
/// with the next.
fn in_ring<T>(mut tets: Vec<(T, [[i64; 3]; 2])>) -> Vec<(T, [[i64; 3]; 2])> {
    if tets.is_empty() {
        return tets;
    }
    let mut ring = vec![tets.swap_remove(0)];
    let mut end = ring[0].1[1];
    while !tets.is_empty() {
        let Some(i) = tets.iter().position(|(_, r)| r[0] == end || r[1] == end) else {
            break;
        };
        let t = tets.swap_remove(i);
        end = if t.1[0] == end { t.1[1] } else { t.1[0] };
        ring.push(t);
    }
    ring
}

/// A triangle's shape: 1 for one with equal sides, toward 0 as it
/// thins (4√3 × area over the sum of its sides squared).
fn shape(a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let sides = a.distance_squared(b) + b.distance_squared(c) + c.distance_squared(a);
    if sides <= 0.0 {
        return 0.0;
    }
    2.0 * 3f64.sqrt() * (b - a).cross(c - a).length() / sides
}

/// The triangles of polygon `p` (in order round it) whose worst shape is
/// best, among every way of cutting it into triangles (dynamic programming
/// over its corners, as for the minimum-weight triangulation).
fn best_triangles(p: &[DVec3]) -> Vec<[usize; 3]> {
    let n = p.len();
    if n == 3 {
        return vec![[0, 1, 2]];
    }
    // best[i][j]: the worst shape of the best cut of corners i..=j, and the
    // corner k it joins i and j to.
    let mut best = vec![vec![(f64::INFINITY, 0usize); n]; n];
    for len in 2..n {
        for i in 0..n - len {
            let j = i + len;
            let mut top = (f64::NEG_INFINITY, i + 1);
            for k in i + 1..j {
                let mut worst = shape(p[i], p[k], p[j]);
                if k > i + 1 {
                    worst = worst.min(best[i][k].0);
                }
                if j > k + 1 {
                    worst = worst.min(best[k][j].0);
                }
                if worst > top.0 {
                    top = (worst, k);
                }
            }
            best[i][j] = top;
        }
    }
    let mut out = Vec::new();
    let mut todo = vec![(0, n - 1)];
    while let Some((i, j)) = todo.pop() {
        if j < i + 2 {
            continue;
        }
        let k = best[i][j].1;
        out.push([i, k, j]);
        todo.push((i, k));
        todo.push((k, j));
    }
    out
}

/// Extract the zero isosurface as an independent triangle mesh.
/// A one-brick exterior halo closes fields that touch the grid boundary.
pub fn surface(grid: &Grid) -> Result<RawMesh, &'static str> {
    extract(grid, None, &mut |_, _, _| {})?.ok_or("No surface at this voxel size.")
}

fn extract(
    grid: &Grid,
    local: Option<refine::Local>,
    observe: &mut dyn FnMut(usize, usize, &RawMesh),
) -> Result<Option<RawMesh>, &'static str> {
    let mut s = Surface {
        mesh: RawMesh::new("Voxel"),
        points: HashMap::new(),
        tet_of: Vec::new(),
        around: Vec::new(),
    };
    let (lo, hi) = grid.brick_range();
    let n = BRICK as i64;
    for z in lo[2] - 1..hi[2] {
        for y in lo[1] - 1..hi[1] {
            for x in lo[0] - 1..hi[0] {
                let slot = grid.slot([x, y, z]);
                if !matches!(slot, Slot::Brick(_))
                    && (1..8).all(|i| {
                        grid.slot([x + (i & 1), y + ((i >> 1) & 1), z + ((i >> 2) & 1)]) == slot
                    })
                {
                    continue;
                }
                for k in z * n..(z + 1) * n {
                    for j in y * n..(y + 1) * n {
                        for i in x * n..(x + 1) * n {
                            let a = [i, j, k];
                            let inside = grid.inside(a);
                            for bits in 1..8u8 {
                                let b = [
                                    i + i64::from(bits & 1),
                                    j + i64::from((bits >> 1) & 1),
                                    k + i64::from((bits >> 2) & 1),
                                ];
                                if inside != grid.inside(b) {
                                    if let Some(ref patch) = local
                                        && patch.handles(a, b)
                                    {
                                        continue;
                                    }
                                    s.emit(grid, (a, bits), b, inside)?;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    let refined_centres = match local {
        Some(patch) => patch.finish(grid, &mut s)?,
        None => Vec::new(),
    };
    if s.mesh.face_count() == 0 {
        return Ok(None);
    }
    drop(std::mem::take(&mut s.points));
    let tris = s.mesh.triangles();
    guard::unfold(&mut s.mesh, &tris, &s.around, |v| {
        if v >= s.tet_of.len() {
            return refined_centres.get(v - s.tet_of.len()).copied();
        }
        let t = *s.tet_of.get(v)?;
        tet_fit(grid, t).map(|(_, mid)| mid)
    });
    drop(refined_centres);
    observe(0, s.tet_of.len(), &s.mesh);
    s.relax(grid, &tris, observe);
    for (_, tri) in s.mesh.display_triangles() {
        let [a, b, c] =
            tri.map(|i| DVec3::from_array(s.mesh.positions()[i as usize].map(f64::from)));
        if !(b - a).cross(c - a).is_finite() || (b - a).cross(c - a) == DVec3::ZERO {
            return Err("Voxel surface lost precision. Increase voxel size or centre the mesh.");
        }
    }
    Ok(Some(s.mesh))
}

struct Surface {
    mesh: RawMesh,
    points: HashMap<TetKey, u32>,
    tet_of: Vec<TetKey>,
    around: Vec<Vec<u32>>,
}

impl Surface {
    fn emit(
        &mut self,
        grid: &Grid,
        e: EdgeKey,
        b: [i64; 3],
        inside: bool,
    ) -> Result<(), &'static str> {
        let tets = round_edge(e);
        let expected = tets.len();
        let ring = in_ring(tets);
        if ring.len() != expected || expected < 3 {
            return Err("Incomplete voxel edge ring.");
        }
        let mut ids = Vec::with_capacity(expected);
        for &(t, _) in &ring {
            let id = if let Some(&id) = self.points.get(&t) {
                id
            } else {
                let p = tet_point(grid, t).ok_or("Missing crossed tetrahedron.")?;
                if self.mesh.vertex_count() >= u32::MAX as usize {
                    return Err("Too many voxel vertices.");
                }
                self.add_point(t, p)
            };
            ids.push(id);
        }
        // Work in local lattice coordinates to avoid cancellation far from the origin.
        let a = e.0;
        let relative = |q: [i64; 3]| DVec3::from_array([0, 1, 2].map(|i| (q[i] - a[i]) as f64));
        let out = if inside { relative(b) } else { -relative(b) };
        let centres: Vec<_> = ring
            .iter()
            .map(|(t, _)| corners(*t).map(relative).into_iter().sum::<DVec3>() / 4.)
            .collect();
        self.polygon(ids, &centres, out)
    }

    fn polygon(
        &mut self,
        mut ids: Vec<u32>,
        centres: &[DVec3],
        out: DVec3,
    ) -> Result<(), &'static str> {
        let mut normal = DVec3::ZERO;
        for k in 0..centres.len() {
            normal += centres[k].cross(centres[(k + 1) % centres.len()]);
        }
        if normal.dot(out) < 0.0 {
            ids.reverse();
        }
        let pos: Vec<DVec3> = ids
            .iter()
            .map(|&i| DVec3::from_array(self.mesh.positions()[i as usize].map(f64::from)))
            .collect();
        for [a, b, c] in best_triangles(&pos) {
            let tri = [ids[a], ids[b], ids[c]];
            let face = self.mesh.face_count();
            if face >= u32::MAX as usize / 3 || !self.mesh.add_face(&tri) {
                return Err("Invalid or oversized voxel output.");
            }
            for v in tri {
                self.around[v as usize].push(face as u32);
            }
        }
        Ok(())
    }
    /// Adds the point of tetrahedron `t` at `p`.
    fn add_point(&mut self, t: TetKey, p: DVec3) -> u32 {
        let i = self.mesh.add_vertex(p.as_vec3().to_array());
        self.points.insert(t, i);
        self.tet_of.push(t);
        self.around.push(Vec::new());
        i
    }

    // Tangential relaxation only. Each vertex stays in its own tetrahedron.
    fn relax(
        &mut self,
        grid: &Grid,
        tris: &[u32],
        observe: &mut dyn FnMut(usize, usize, &RawMesh),
    ) {
        let at = |m: &RawMesh, v: u32| DVec3::from_array(m.positions()[v as usize].map(f64::from));
        let mut near = Vec::new();
        for pass in 1..=RELAX_PASSES {
            let mut moves = Vec::new();
            for (v, faces) in self.around.iter().take(self.tet_of.len()).enumerate() {
                near.clear();
                let mut normal = DVec3::ZERO;
                for &face in faces {
                    let f = self.mesh.face(face as usize);
                    for &w in f {
                        if w as usize != v && !near.contains(&w) {
                            near.push(w);
                        }
                    }
                    let [a, b, c] = [f[0], f[1], f[2]].map(|i| at(&self.mesh, i));
                    normal += (b - a).cross(c - a);
                }
                if near.is_empty() {
                    continue;
                }
                let p = at(&self.mesh, v as u32);
                let mid =
                    near.iter().map(|&w| at(&self.mesh, w)).sum::<DVec3>() / near.len() as f64;
                let normal = normal.normalize_or_zero();
                let mv = mid - p;
                let q = p + (mv - normal * mv.dot(normal)) * RELAX;
                if in_tet(grid, self.tet_of[v], q) {
                    moves.push((v, q.as_vec3().to_array()));
                }
            }
            guard::apply(&mut self.mesh, tris, moves);
            observe(pass, self.tet_of.len(), &self.mesh);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::convert::from_mesh;
    use forge_geom::winding::Winding;
    /// Checks `m`'s live faces are closed and manifold: every edge used by
    /// exactly two faces, in opposite directions, and the faces round each
    /// point one fan.
    pub fn closed_manifold(m: &RawMesh) {
        let mut edge: HashMap<(u32, u32), usize> = HashMap::new();
        let mut around: HashMap<u32, Vec<(u32, u32)>> = HashMap::new();
        let mut faces = 0;
        for f in (0..m.face_count()).filter(|&f| m.is_live(f)) {
            faces += 1;
            let c = m.face(f);
            for i in 0..c.len() {
                let (a, b) = (c[i], c[(i + 1) % c.len()]);
                *edge.entry((a, b)).or_insert(0) += 1;
                // At point b, the face spans a → b → next.
                around.entry(b).or_default().push((a, c[(i + 2) % c.len()]));
            }
        }
        assert!(faces > 0, "no surface");
        for (&(a, b), &n) in &edge {
            assert_eq!(n, 1, "edge {a}–{b} used {n} times one way");
            assert_eq!(edge.get(&(b, a)), Some(&1), "edge {a}–{b} open");
        }
        // One fan: following each face's next to the face whose previous it
        // is visits every face at the point.
        for (p, spans) in &around {
            let mut seen = 1;
            let mut at = spans[0].1;
            while at != spans[0].0 {
                let Some(next) = spans.iter().find(|s| s.0 == at) else {
                    panic!("point {p}: fan broken");
                };
                at = next.1;
                seen += 1;
                assert!(seen <= spans.len(), "point {p}: more than one fan");
            }
            assert_eq!(seen, spans.len(), "point {p}: more than one fan");
        }
    }

    fn shell(m: &mut RawMesh, r: f32, reverse: bool) {
        let base = m.vertex_count() as u32;
        for i in 0..8u32 {
            m.add_vertex([0, 1, 2].map(|k| if i & (1u32 << k) != 0 { r } else { -r }));
        }
        for mut f in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            if reverse {
                f.reverse();
            }
            assert!(m.add_face(&f.map(|v| base + v)));
        }
    }

    #[test]
    fn hollow_box_round_trip() {
        let mut m = RawMesh::new("cavity");
        shell(&mut m, 6.5, false);
        shell(&mut m, 3.5, true);
        let out = surface(&from_mesh(&m, 1.).unwrap()).unwrap();
        closed_manifold(&out);
        let w = Winding::build(out.positions(), &out.triangles());
        assert!(w.at(DVec3::ZERO).abs() < 0.05);
        for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
            assert!(w.inside(axis * 5.));
            assert!(!w.inside(axis * 7.));
        }
        let (lo, hi) = out.bounds().unwrap();
        for k in 0..3 {
            assert!(
                (lo[k] + 6.5).abs() < 0.25 && (hi[k] - 6.5).abs() < 0.25,
                "{lo:?} {hi:?}"
            );
        }
    }

    #[test]
    fn aligned_surface_across_bricks() {
        let mut m = RawMesh::new("aligned");
        shell(&mut m, 4., true);
        let g = from_mesh(&m, 0.5).unwrap();
        let out = surface(&g).unwrap();
        closed_manifold(&out);
        let (lo, hi) = out.bounds().unwrap();
        for k in 0..3 {
            assert!((hi[k] - lo[k] - 8.).abs() < 0.25);
        }
    }

    #[test]
    fn noisy_fields_with_saddles_stay_manifold() {
        let mut g = Grid::new(1., DVec3::splat(-5.), DVec3::splat(5.)).unwrap();
        for x in [-1, 0] {
            let values = std::array::from_fn(|i| {
                let p = g.position([
                    x * 8 + (i % 8) as i64,
                    ((i / 8) % 8) as i64,
                    (i / 64) as i64,
                ]);
                ((p.x * 1.7).sin() * (p.y * 1.3).cos() + (p.z * 1.1).sin() * 0.8 - 0.1) as f32 * 0.6
            });
            g.set_brick([x, 0, 0], &values).unwrap();
        }
        closed_manifold(&surface(&g).unwrap());
    }

    #[test]
    fn empty_and_uniform_brick_boundaries() {
        let mut g = Grid::new(1., DVec3::ZERO, DVec3::ONE).unwrap();
        assert!(surface(&g).is_err());
        g.set_side(g.brick_range().0, true).unwrap();
        closed_manifold(&surface(&g).unwrap());
    }
}
