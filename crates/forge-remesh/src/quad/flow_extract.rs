//! # Quad flow extraction
//!
//! MeshForge — quad remesh flow extraction | v1.0.0 | Thursday 31 December 2026
//!
//! QuadriFlow's last stage (Huang, Zhou, Nießner, Shewchuk and Guibas,
//! SGP 2018), ported from its source (`hjwdzh/QuadriFlow`, BSD-3-Clause;
//! its notice in `THIRD_PARTY.md`; Overwatch, Monday 30 November 2026:
//! ported now, optimised and unneeded references removed after the first
//! release). From the integer grid of [`super::flow`]:
//!
//! 1. **Positions fixed** (`optimize_positions_fixed`): the points joined by
//!    zero-offset edges solved together, each group's lattice offsets
//!    matched in a least-squares solve.
//! 2. **Quads extracted** (`AdvancedExtractQuad`, `BuildTriangleManifold`):
//!    every zero-offset edge collapsed; the triangles left on the coarsest
//!    edge graph, a point whose fan splits cut apart; the two triangles
//!    across each diagonal edge (offset ±1, ±1) made one quad; then
//!    `FixHoles` closes holes of under 25 edges with quads.
//! 3. **Valence fixed** (`FixValence`): two-sided points removed, a point
//!    whose fan splits cut apart, points of valence over five split.
//! 4. **Positions dynamic** (`optimize_positions_dynamic`): each quad edge's
//!    ideal offset from the grid, missing ones filled round their point,
//!    ten passes of a least-squares solve with each point moved to its
//!    nearest surface point, irregular points smoothed at the end.
//!
//! Not as the reference: its sparse LU solves are conjugate gradients here
//! ([`solve_symmetric`]; the systems are symmetric, so the solution is the
//! same to the tolerance). Crease edges reach the integer grid from 0.0.88
//! (Feature Angle, [`sharp_edges`]); from 0.0.89 the extraction snaps crease
//! points onto the crease lines ([`optimize_positions_sharp`]) and both the
//! fixed and dynamic position solves hold them there (§6.2 item 82). The
//! dynamic stage's ideal offsets use each edge's two points' mean size where
//! the reference uses one scale for the mesh (the same when the size is
//! even). `FixHoles`' search over a hole's quads is exhaustive in the
//! reference; here it stops at [`HOLE_BUDGET`] steps and leaves that hole.
//! The reference's rotation in `FindNearest` uses an axis it does not
//! normalise (its `normalized()` result is dropped); kept, through Eigen's
//! formula, so the numbers are the reference's.

#![allow(clippy::needless_range_loop)]

use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

use forge_geom::DVec3;

use super::flow::{
    DisjointTree, EdgeGraph, Grid, compat_orient_index, direct_graph, rotate90_by, rshift90,
};

/// No edge.
const INVALID: i32 = -1;

/// The reference's π, to nine places as it writes it (not `PI`), so the
/// angles are its own.
#[allow(clippy::approx_constant)]
const REF_PI: f64 = 3.141592654;

/// Steps `FixHoles`' search may take for one hole before leaving it open.
const HOLE_BUDGET: usize = 200_000;

/// QuadriFlow's quads: the points and the faces.
pub(crate) struct Quads {
    pub o: Vec<DVec3>,
    pub faces: Vec<[u32; 4]>,
    pub(super) patches: Vec<Patch>,
    pub(super) protected: BTreeSet<u32>,
}

pub(super) struct Patch {
    pub v: usize,
    pub degree: usize,
    pub patch: BTreeSet<u32>,
}

/// Count a single oriented cycle of quads, never a border, split fan or
/// coincidental number of incident faces.
pub(super) fn closed_fan(faces: &[impl AsRef<[u32]>], v: u32, degree: usize) -> bool {
    let mut links = BTreeMap::new();
    for f in faces {
        let f = f.as_ref();
        let Some(j) = f.iter().position(|&x| x == v) else {
            continue;
        };
        if f.len() != 4
            || f.iter().collect::<BTreeSet<_>>().len() != 4
            || links.insert(f[(j + 1) % 4], f[(j + 3) % 4]).is_some()
        {
            return false;
        }
    }
    if links.len() != degree || degree < 3 {
        return false;
    }
    let start = *links.keys().next().unwrap();
    let mut at = start;
    while let Some(next) = links.remove(&at) {
        at = next;
    }
    at == start && links.is_empty()
}

fn sound(f: &[u32], p: &[DVec3], normal: DVec3) -> bool {
    (0..4).all(|i| {
        let a = p[f[i] as usize];
        let b = p[f[(i + 1) % 4] as usize] - a;
        let c = p[f[(i + 3) % 4] as usize] - a;
        b.cross(c).dot(normal) > 0.025 * b.length() * c.length()
    })
}

/// Record pole identities as well as counts. Include opposite corners:
/// a diagonal substitution can affect vertices that do not touch the pin
/// by an edge. Ignore open and split fans.
pub(super) fn neighbouring_poles(faces: &[Vec<u32>], centre: u32) -> BTreeMap<u32, usize> {
    let ring: BTreeSet<_> = faces
        .iter()
        .filter(|f| f.contains(&centre))
        .flatten()
        .copied()
        .filter(|&i| i != centre)
        .collect();
    let mut local = BTreeMap::<u32, Vec<&[u32]>>::new();
    for face in faces {
        for &i in face {
            if ring.contains(&i) {
                local.entry(i).or_default().push(face);
            }
        }
    }
    local
        .into_iter()
        .filter_map(|(i, fan)| {
            let n = fan.len();
            (matches!(n, 3 | 5) && closed_fan(&fan, i, n)).then_some((i, n))
        })
        .collect()
}

pub(super) struct Binding {
    pub vertex: u32,
    pub degree: usize,
    pub target: DVec3,
    pub neighbours: BTreeMap<u32, usize>,
}

impl Binding {
    /// Keep identities across stitching, compaction and reflection.
    pub(super) fn remap(&self, map: impl Fn(u32) -> Option<u32>) -> Result<Self, &'static str> {
        let get = |v| map(v).ok_or("A pole or its neighbour was lost during remeshing.");
        let neighbours = self
            .neighbours
            .iter()
            .map(|(&v, &n)| Ok((get(v)?, n)))
            .collect::<Result<BTreeMap<_, _>, &'static str>>()?;
        if neighbours.len() != self.neighbours.len() {
            return Err("Pole neighbours merged.");
        }
        Ok(Self {
            vertex: get(self.vertex)?,
            degree: self.degree,
            target: self.target,
            neighbours,
        })
    }

    pub(super) fn verify(&self, faces: &[Vec<u32>], point: [f32; 3]) -> Result<(), &'static str> {
        if !closed_fan(faces, self.vertex, self.degree)
            || (self.degree != 4 && point != self.target.to_array().map(|x| x as f32))
        {
            return Err("Remeshing changed a pole constraint.");
        }
        if self.neighbours != neighbouring_poles(faces, self.vertex) {
            return Err("Remeshing changed neighbouring poles. Try another variant or target.");
        }
        Ok(())
    }
}

/// Relocate only an existing pole of the requested degree. Connectivity
/// is read-only: rotating a shared edge between two regular quads creates
/// two three-poles and two five-poles, even with the same perimeter.
/// Rebind after smoothing and source projection. A cancelled endpoint
/// requires a regular fan but must not become a positional constraint.
pub(super) fn bind_poles(
    patches: &[Patch],
    mut protected: BTreeSet<u32>,
    source: &[DVec3],
    size: &[f64],
    p: &mut [DVec3],
    faces: &[Vec<u32>],
) -> Result<Vec<Binding>, &'static str> {
    let mut checks = Vec::new();
    // Give active pins first choice when patches overlap.
    for pin in patches
        .iter()
        .filter(|pin| pin.degree != 4)
        .chain(patches.iter().filter(|pin| pin.degree == 4))
    {
        let target = source[pin.v];
        let degree = pin.degree;
        let mut candidates: Vec<_> = pin
            .patch
            .iter()
            .copied()
            .filter(|&i| !protected.contains(&i) && p[i as usize].distance(target) <= size[pin.v])
            .collect();
        candidates.sort_by_key(|&i| p[i as usize].distance_squared(target).to_bits());
        let mut found = None;
        for i in candidates {
            let exact = closed_fan(faces, i, degree);
            if degree == 4 && !exact && (closed_fan(faces, i, 3) || closed_fan(faces, i, 5)) {
                return Err(
                    "A cancelled pole remains in the layout. Try another variant or target.",
                );
            }
            if !exact {
                continue;
            }
            let old = p[i as usize];
            if degree != 4 {
                let normals: Vec<_> = faces
                    .iter()
                    .filter(|f| f.contains(&i))
                    .map(|f| (f, super::newell(f, p)))
                    .collect();
                p[i as usize] = target;
                if !normals.iter().all(|(f, n)| sound(f, p, *n)) {
                    p[i as usize] = old;
                    continue;
                }
            }
            found = Some(i);
            break;
        }
        let i =
            found.ok_or("No safe matching pole or regular fan. Try another variant or target.")?;
        protected.insert(i);
        checks.push(Binding {
            vertex: i,
            degree,
            target,
            neighbours: neighbouring_poles(faces, i),
        });
    }
    Ok(checks)
}

/// `compat_orientation_extrinsic_4` (its ties kept to a 1e-6 margin).
fn compat_orient(q0: DVec3, n0: DVec3, q1: DVec3, n1: DVec3) -> (DVec3, DVec3) {
    let a = [q0, n0.cross(q0)];
    let b = [q1, n1.cross(q1)];
    let (mut best, mut ba, mut bb) = (f64::NEG_INFINITY, 0usize, 0usize);
    for i in 0..2 {
        for j in 0..2 {
            let score = a[i].dot(b[j]).abs();
            if score > best + 1e-6 {
                (best, ba, bb) = (score, i, j);
            }
        }
    }
    let dp = a[ba].dot(b[bb]);
    (
        a[ba],
        b[bb] * if dp.is_sign_negative() { -1.0 } else { 1.0 },
    )
}

/// Eigen's `normalize()`: unchanged when zero.
fn normalized(v: DVec3) -> DVec3 {
    let l = v.length();
    if l > 0.0 { v / l } else { v }
}

/// Eigen's `AngleAxisd(angle, axis).toRotationMatrix() * d`, the axis taken
/// as given (not normalised), as the reference passes it.
fn angle_axis(angle: f64, axis: DVec3, d: DVec3) -> DVec3 {
    let (s, c) = angle.sin_cos();
    let sa = axis * s;
    let c1 = axis * (1.0 - c);
    let m = [
        [
            c1.x * axis.x + c,
            c1.x * axis.y - sa.z,
            c1.x * axis.z + sa.y,
        ],
        [
            c1.y * axis.x + sa.z,
            c1.y * axis.y + c,
            c1.y * axis.z - sa.x,
        ],
        [
            c1.z * axis.x - sa.y,
            c1.z * axis.y + sa.x,
            c1.z * axis.z + c,
        ],
    ];
    DVec3::new(
        m[0][0] * d.x + m[0][1] * d.y + m[0][2] * d.z,
        m[1][0] * d.x + m[1][1] * d.y + m[1][2] * d.z,
        m[2][0] * d.x + m[2][1] * d.y + m[2][2] * d.z,
    )
}

/// Solves the symmetric system of `rows` (each row's (column, value)) for
/// `b`, from `x0`: conjugate gradients with the diagonal as preconditioner.
/// In place of the reference's sparse LU.
pub(crate) fn solve_symmetric(rows: &[Vec<(usize, f64)>], b: &[f64], x0: &[f64]) -> Vec<f64> {
    let mut clock = super::StageClock::start();
    let mut iterations = 0;
    let n = b.len();
    let mul = |x: &[f64], out: &mut [f64]| {
        for (i, r) in rows.iter().enumerate() {
            out[i] = r.iter().map(|&(j, a)| a * x[j]).sum();
        }
    };
    let diag: Vec<f64> = rows
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let d = r.iter().find(|&&(j, _)| j == i).map_or(0.0, |&(_, a)| a);
            if d.abs() > 1e-300 { 1.0 / d } else { 1.0 }
        })
        .collect();
    let mut x = x0.to_vec();
    let mut ax = vec![0.0; n];
    mul(&x, &mut ax);
    let mut r: Vec<f64> = (0..n).map(|i| b[i] - ax[i]).collect();
    let mut z: Vec<f64> = (0..n).map(|i| r[i] * diag[i]).collect();
    let mut p = z.clone();
    let mut rz: f64 = (0..n).map(|i| r[i] * z[i]).sum();
    let bnorm = b.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-300);
    let mut ap = vec![0.0; n];
    for _ in 0..(4 * n).clamp(100, 5000) {
        let rnorm = r.iter().map(|v| v * v).sum::<f64>().sqrt();
        if rnorm <= 1e-10 * bnorm {
            break;
        }
        iterations += 1;
        mul(&p, &mut ap);
        let pap: f64 = (0..n).map(|i| p[i] * ap[i]).sum();
        if pap.abs() < 1e-300 || !pap.is_finite() {
            break;
        }
        let alpha = rz / pap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        for i in 0..n {
            z[i] = r[i] * diag[i];
        }
        let rz2: f64 = (0..n).map(|i| r[i] * z[i]).sum();
        let beta = rz2 / rz;
        rz = rz2;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
    }
    clock.lap(format_args!(
        "conjugate gradient rows={n} iterations={iterations}"
    ));
    x
}

/// Sparse rows built by sums, as the reference's maps of entries.
fn rows_of(entries: Vec<BTreeMap<usize, f64>>) -> Vec<Vec<(usize, f64)>> {
    entries
        .into_iter()
        .map(|m| m.into_iter().collect())
        .collect()
}

/// Each grid edge's ideal 3D offset between its points: the lattice offset
/// in the two frames' mean, by the two points' mean size.
fn ideal_offset(g: &Grid, v1: usize, v2: usize, diff: [i32; 2]) -> DVec3 {
    let (q1, q2, n1, n2) = (g.q[v1], g.q[v2], g.n[v1], g.n[v2]);
    let (q1y, q2y) = (n1.cross(q1), n2.cross(q2));
    let (a, b) = compat_orient_index(q1, n1, q2, n2);
    let rank = (b + 4 - a) % 4;
    let qx = 0.5 * (rotate90_by(q2, n2, rank) + q1);
    let qy = 0.5 * (rotate90_by(q2y, n2, rank) + q1y);
    let scale = 0.5 * (g.s[v1] + g.s[v2]);
    diff[0] as f64 * scale * qx + diff[1] as f64 * scale * qy
}

/// `optimize_positions_fixed`, without creases.
/// The original vertices on a crease (both ends of every sharp edge).
fn sharp_vertex_set(g: &Grid) -> BTreeSet<usize> {
    let mut set = BTreeSet::new();
    for (i, &s) in g.sharp_edges.iter().enumerate() {
        if s {
            set.insert(g.faces[i / 3][i % 3] as usize);
            set.insert(g.faces[i / 3][(i + 1) % 3] as usize);
        }
    }
    set
}

/// `optimize_positions_sharp` (optimizer.cpp): trace the crease edges into
/// chains and loops, space each one's points evenly along its length, and
/// record per-point constraints — a position on the line and the line's
/// direction — for the position solves to hold. Snapped crease points are
/// written into `g.o`. Sizing is uniform (isotropic), so points are spaced by
/// arc length (`with_scale` false in the reference's terms).
fn optimize_positions_sharp(
    g: &mut Grid,
    sharp_vertices: &BTreeSet<usize>,
) -> BTreeMap<usize, (DVec3, DVec3)> {
    let mut sharp_constraints: BTreeMap<usize, (DVec3, DVec3)> = BTreeMap::new();
    let nv = g.v.len();
    let mut tree = DisjointTree::new(nv);
    for (i, d) in g.edge_diff.iter().enumerate() {
        if d[0].abs() + d[1].abs() == 0 {
            tree.merge(g.edge_values[i][0] as usize, g.edge_values[i][1] as usize);
        }
    }
    tree.build_compact_parent();

    let key = |a: usize, b: usize| if a < b { (a, b) } else { (b, a) };
    let mut compact_sharp_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut sharp_links: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for (i, &s) in g.sharp_edges.iter().enumerate() {
        if s {
            let v1 = g.faces[i / 3][i % 3] as usize;
            let v2 = g.faces[i / 3][(i + 1) % 3] as usize;
            compact_sharp_edges.insert(key(tree.index(v1), tree.index(v2)));
            sharp_links.entry(v1).or_default().insert(v2);
        }
    }
    // A dense index per sharp compact point.
    let mut compact_sharp: BTreeMap<usize, usize> = BTreeMap::new();
    for &v in sharp_vertices {
        let p = tree.index(v);
        let next = compact_sharp.len();
        compact_sharp.entry(p).or_insert(next);
    }
    let num = compact_sharp.len();
    // Each sharp compact point's original vertices: corners/ends first.
    let mut to_original: Vec<Vec<usize>> = vec![Vec::new(); num];
    for (&v, links) in &sharp_links {
        if links.len() != 2 {
            to_original[compact_sharp[&tree.index(v)]].push(v);
        }
    }
    for (&v, links) in &sharp_links {
        if links.len() == 2 {
            to_original[compact_sharp[&tree.index(v)]].push(v);
        }
    }
    for i in 0..nv {
        if sharp_vertices.contains(&i) {
            continue;
        }
        if let Some(&c) = compact_sharp.get(&tree.index(i)) {
            to_original[c].push(i);
        }
    }
    // Neighbour links among sharp compact points.
    let mut links: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); num];
    for e in 0..g.edge_diff.len() {
        let (p1, p2) = (
            tree.index(g.edge_values[e][0] as usize),
            tree.index(g.edge_values[e][1] as usize),
        );
        if p1 == p2 || !compact_sharp_edges.contains(&key(p1, p2)) {
            continue;
        }
        let (c1, c2) = (compact_sharp[&p1], compact_sharp[&p2]);
        links[c1].insert(c2);
        links[c2].insert(c1);
    }

    // Trace each chain or loop (degree-2 runs), set constraints, space evenly.
    let next_link = |links: &[BTreeSet<usize>], v: usize, prev: isize| -> usize {
        *links[v].iter().find(|&&nv| nv as isize != prev).unwrap()
    };
    let mut hash = vec![false; num];
    for start in 0..num {
        if hash[start] || links[start].len() != 2 {
            continue;
        }
        let mut q: Vec<usize> = vec![start];
        hash[start] = true;
        let mut is_loop = false;
        let (mut v, mut prev) = (start, -1isize);
        while links[v].len() == 2 {
            let nv = next_link(&links, v, prev);
            if hash[nv] {
                is_loop = true;
                break;
            }
            if links[nv].len() == 2 {
                hash[nv] = true;
            }
            q.push(nv);
            prev = v as isize;
            v = nv;
        }
        if !is_loop && q.len() >= 2 {
            let mut back: Vec<usize> = Vec::new();
            let (mut v, mut prev) = (start, q[1] as isize);
            while links[v].len() == 2 {
                let nv = next_link(&links, v, prev);
                if hash[nv] {
                    is_loop = true;
                    break;
                }
                if links[nv].len() == 2 {
                    hash[nv] = true;
                }
                back.push(nv);
                prev = v as isize;
                v = nv;
            }
            back.reverse();
            back.extend(q.iter().copied());
            q = back;
        }
        if q.len() < 3 {
            continue;
        }
        if is_loop {
            q.push(q[0]);
        }
        let n = q.len();
        let mut o = vec![DVec3::ZERO; n];
        for i in 0..n {
            if let Some(&v0) = to_original[q[i]].first() {
                o[i] = g.o[v0];
            }
        }
        let mut new_o = o.clone();
        // The crease-line direction at each point. Where the crease turns
        // sharply (a corner — two plane arcs meeting at a symmetry pole, a
        // feature edge bending) the direction is zero, which pins the point in
        // both dimensions so the remesh seats one clean vertex there instead of
        // rounding the corner into a cluster.
        for i in 0..n {
            let interior = is_loop || (i != 0 && i + 1 != n);
            let dir = if interior {
                let (prev, next) = if is_loop {
                    ((i + n - 1) % n, (i + 1) % n)
                } else {
                    (i - 1, i + 1)
                };
                let incoming = (o[i] - o[prev]).normalize_or_zero();
                let outgoing = (o[next] - o[i]).normalize_or_zero();
                if incoming.dot(outgoing) < 0.5 {
                    DVec3::ZERO
                } else {
                    (o[next] - o[prev]).normalize_or_zero()
                }
            } else if links[q[i]].len() == 1 {
                if i == 0 {
                    (o[i + 1] - o[i]).normalize_or_zero()
                } else {
                    (o[i] - o[i - 1]).normalize_or_zero()
                }
            } else {
                DVec3::ZERO
            };
            for &ind in &to_original[q[i]] {
                sharp_constraints.insert(ind, (o[i], dir));
            }
        }
        // Space the interior points evenly by arc length.
        let mut len = 0.0;
        for i in 0..n - 1 {
            len += (o[i + 1] - o[i]).length();
        }
        let scale = (n - 1) as f64;
        if len == 0.0 {
            continue;
        }
        let seg = len / scale;
        let (mut cur, mut cur_norm, mut left) = (0usize, (o[1] - o[0]).length(), seg);
        for i in 1..n - 1 {
            while left >= cur_norm && cur + 2 < n {
                left -= cur_norm;
                cur += 1;
                cur_norm = (o[cur + 1] - o[cur]).length();
            }
            if cur_norm <= 0.0 {
                continue;
            }
            new_o[i] = (o[cur + 1] * left + o[cur] * (cur_norm - left)) / cur_norm;
            o[cur] = new_o[i];
            cur_norm -= left;
            left = seg;
        }
        for i in 0..n {
            for &v in &to_original[q[i]] {
                g.o[v] = new_o[i];
            }
        }
    }
    sharp_constraints
}

fn optimize_positions_fixed(
    g: &mut Grid,
    sharp_vertices: &BTreeSet<usize>,
    sharp_constraints: &BTreeMap<usize, (DVec3, DVec3)>,
) {
    let nv = g.v.len();
    let mut tree = DisjointTree::new(nv);
    for (i, d) in g.edge_diff.iter().enumerate() {
        if d[0].abs() + d[1].abs() == 0 {
            tree.merge(g.edge_values[i][0] as usize, g.edge_values[i][1] as usize);
        }
    }
    tree.build_compact_parent();
    let num = tree.compact_num;
    let mut pos = vec![DVec3::ZERO; num];
    let mut count = vec![0usize; num];
    for i in 0..nv {
        pos[tree.index(i)] += g.o[i];
        count[tree.index(i)] += 1;
    }
    for i in 0..num {
        if count[i] > 0 {
            pos[i] /= count[i] as f64;
        }
    }
    let mut dist = vec![1e30f64; num];
    let mut index = vec![usize::MAX; num];
    for i in 0..nv {
        let p = tree.index(i);
        let d = (pos[p] - g.v[i]).length_squared();
        if d < dist[p] {
            dist[p] = d;
            index[p] = i;
        }
    }
    // A crease point's representative is the crease vertex, at its snapped
    // offset position. Unlike the reference, its reference point `g.v` is not
    // moved to `g.o`: that `V.col(v) = O.col(v)` corrupts our global solve
    // (it roughly doubles the mean deviation) for no gain here.
    for &v in sharp_vertices {
        let p = tree.index(v);
        pos[p] = g.o[v];
        index[p] = v;
    }
    let mut ideal: Vec<BTreeMap<usize, (u32, DVec3)>> = vec![BTreeMap::new(); num];
    for e in 0..g.edge_diff.len() {
        let [v1, v2] = g.edge_values[e].map(|x| x as usize);
        let (p1, p2) = (tree.index(v1), tree.index(v2));
        let (q1, q2) = (index[p1], index[p2]);
        let c = ideal_offset(g, v1, v2, g.edge_diff[e]) + g.v[q1] - g.v[q2];
        let slot = ideal[p1].entry(p2).or_insert((0, DVec3::ZERO));
        slot.0 += 1;
        slot.1 += c;
    }
    let mut entries: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); num * 2];
    let mut b = vec![0.0f64; num * 2];
    for m in 0..num {
        let v1 = index[m];
        for (&p2, &(cnt, sum)) in &ideal[m] {
            let v2 = index[p2];
            let mut q1 = g.q[v1];
            let mut q2 = g.q[v2];
            if let Some(&(_, d)) = sharp_constraints.get(&v1)
                && d != DVec3::ZERO
            {
                q1 = d;
            }
            if let Some(&(_, d)) = sharp_constraints.get(&v2)
                && d != DVec3::ZERO
            {
                q2 = d;
            }
            let (q1y, q2y) = (g.n[v1].cross(q1), g.n[v2].cross(q2));
            let w = [q2, q2y, -q1, -q1y];
            let vid = [p2 * 2, p2 * 2 + 1, m * 2, m * 2 + 1];
            let dis = sum / cnt as f64;
            for i in 0..4 {
                for j in 0..4 {
                    *entries[vid[i]].entry(vid[j]).or_insert(0.0) += w[i].dot(w[j]);
                }
                b[vid[i]] += w[i].dot(dis);
            }
        }
    }
    let mut x = vec![0.0f64; num * 2];
    let mut fixed_dim = vec![false; num * 2];
    for i in 0..num {
        let p = index[i];
        let mut q = g.q[p];
        if let Some(&(_, dir)) = sharp_constraints.get(&p) {
            // A crease point is pinned across the line; it moves only along it.
            fixed_dim[i * 2 + 1] = true;
            if dir != DVec3::ZERO {
                q = dir;
            } else {
                fixed_dim[i * 2] = true;
            }
        }
        let n = g.n[p];
        x[i * 2] = (pos[i] - g.v[p]).dot(q);
        x[i * 2 + 1] = (pos[i] - g.v[p]).dot(n.cross(q));
    }
    // Eliminate the fixed dimensions from the system (Dirichlet conditions).
    for i in 0..num * 2 {
        if fixed_dim[i] {
            b[i] = x[i];
            entries[i].clear();
            entries[i].insert(i, 1.0);
        } else {
            let mut kept: BTreeMap<usize, f64> = BTreeMap::new();
            for (&col, &val) in &entries[i] {
                if fixed_dim[col] {
                    b[i] -= val * x[col];
                } else {
                    kept.insert(col, val);
                }
            }
            entries[i] = kept;
        }
    }
    for (i, e) in entries.iter_mut().enumerate() {
        if e.is_empty() {
            e.insert(i, 1.0);
        }
    }
    let solved = solve_symmetric(&rows_of(entries), &b, &x);
    for i in 0..x.len() {
        if solved[i].is_finite() {
            x[i] = solved[i];
        }
    }
    for i in 0..g.o.len() {
        let p = tree.index(i);
        let c = index[p];
        let mut q = g.q[c];
        if fixed_dim[p * 2 + 1]
            && let Some(&(_, dir)) = sharp_constraints.get(&c)
            && dir != DVec3::ZERO
        {
            q = dir;
        }
        let n = g.n[c];
        g.o[i] = g.v[c] + q * x[p * 2] + n.cross(q) * x[p * 2 + 1];
    }
}

/// The quad mesh as it is extracted (`*_compact` in the reference).
#[derive(Default)]
struct Compact {
    /// Each point's grid points.
    vset: Vec<Vec<usize>>,
    o: Vec<DVec3>,
    q: Vec<DVec3>,
    n: Vec<DVec3>,
    f: Vec<[u32; 4]>,
    v2e: Vec<i32>,
    e2e: Vec<i32>,
    /// The directed edges of the quads (`Quad_edges`).
    quad_edges: BTreeSet<(u32, u32)>,
}

impl Compact {
    /// `compute_direct_graph_quad`.
    fn graph(&mut self) {
        let d = direct_graph(self.o.len(), &self.f);
        self.v2e = d.v2e;
        self.e2e = d.e2e;
    }

    fn push_copy(&mut self, i: usize) {
        self.vset.push(self.vset[i].clone());
        self.o.push(self.o[i]);
        self.n.push(self.n[i]);
        self.q.push(self.q[i]);
    }
}

/// Local rim search only. Cache subloops so rejected patches do not
/// exhaust the step budget through repeated visits to the same interval.
type RimCache = BTreeMap<Vec<u32>, (f64, Vec<[u32; 4]>)>;
struct RimSearch<'a> {
    cache: RimCache,
    allowed: &'a dyn Fn([u32; 4]) -> bool,
}

/// `QuadEnergy`: the best quads over a loop by their corners' angles; the
/// work counted against `budget`.
fn quad_energy(
    c: &Compact,
    lv: &[u32],
    out: &mut Vec<[u32; 4]>,
    budget: &mut usize,
    search: &mut Option<RimSearch<'_>>,
) -> f64 {
    if let Some((energy, faces)) = search.as_ref().and_then(|s| s.cache.get(lv)) {
        out.clone_from(faces);
        return *energy;
    }
    let energy = solve_loop(c, lv, out, budget, search);
    if let Some(s) = search {
        s.cache.insert(lv.to_vec(), (energy, out.clone()));
    }
    energy
}

fn solve_loop(
    c: &Compact,
    lv: &[u32],
    out: &mut Vec<[u32; 4]>,
    budget: &mut usize,
    search: &mut Option<RimSearch<'_>>,
) -> f64 {
    if *budget == 0 {
        return 1e30;
    }
    *budget -= 1;
    if lv.len() < 4 {
        return 0.0;
    }
    if lv.len() == 4 {
        if search
            .as_ref()
            .is_some_and(|s| !(s.allowed)([lv[0], lv[3], lv[2], lv[1]]))
        {
            return 1e30;
        }
        let mut energy = 0.0;
        for j in 0..4 {
            let (v0, v2, v1) = (
                lv[j] as usize,
                lv[(j + 1) % 4] as usize,
                lv[(j + 3) % 4] as usize,
            );
            let p1 = normalized(c.o[v1] - c.o[v0]);
            let p2 = normalized(c.o[v2] - c.o[v0]);
            let nn = p1.cross(p2);
            let mut sina = nn.length();
            if nn.dot(c.n[v0]) < 0.0 {
                sina = -sina;
            }
            let mut angle = sina.atan2(p1.dot(p2)) / REF_PI * 180.0;
            if angle < 0.0 {
                angle += 360.0;
            }
            energy += angle * angle;
        }
        out.push([lv[0], lv[3], lv[2], lv[1]]);
        return energy;
    }
    let mut best = 1e30;
    let n = lv.len();
    let mut seg1 = 2;
    while seg1 < n {
        let mut seg2 = seg1 + 1;
        while seg2 < n {
            let mut quads: [Vec<[u32; 4]>; 4] = Default::default();
            let mut energy = quad_energy(
                c,
                &[lv[0], lv[1], lv[seg1], lv[seg2]],
                &mut quads[0],
                budget,
                search,
            );
            if seg1 > 2 {
                let mut v = lv[1..seg1].to_vec();
                v.push(lv[seg1]);
                energy += quad_energy(c, &v, &mut quads[1], budget, search);
            }
            if seg2 != seg1 + 1 {
                let mut v = lv[seg1..seg2].to_vec();
                v.push(lv[seg2]);
                energy += quad_energy(c, &v, &mut quads[2], budget, search);
            }
            if seg2 + 1 != n {
                let mut v = lv[seg2..].to_vec();
                v.push(lv[0]);
                energy += quad_energy(c, &v, &mut quads[3], budget, search);
            }
            if best > energy {
                best = energy;
                out.clear();
                for q in &quads {
                    out.extend_from_slice(q);
                }
            }
            seg2 += 2;
        }
        seg1 += 2;
    }
    best
}

/// Use the same bounded search as QuadriFlow on a local, ordered rim.
/// quad_energy emits the opposite winding to the surrounding boundary.
pub(super) fn rim_quads(
    points: Vec<DVec3>,
    normals: Vec<DVec3>,
    allowed: impl Fn([u32; 4]) -> bool,
) -> Vec<[u32; 4]> {
    let n = points.len();
    if !(4..=24).contains(&n) || !n.is_multiple_of(2) {
        return vec![];
    }
    let c = Compact {
        o: points,
        n: normals,
        ..Default::default()
    };
    let mut budget = HOLE_BUDGET;
    let mut quads = Vec::new();
    quad_energy(
        &c,
        &(0..n as u32).collect::<Vec<_>>(),
        &mut quads,
        &mut budget,
        &mut Some(RimSearch {
            cache: BTreeMap::new(),
            allowed: &allowed,
        }),
    );
    if budget == 0 || quads.len() * 2 + 2 != n {
        quads.clear();
    }
    quads
}

/// `FixHoles` for one loop.
fn fix_hole(c: &mut Compact, loop_vertices: &[u32]) {
    let mut arrays: Vec<Vec<u32>> = Vec::new();
    let mut map: BTreeMap<u32, usize> = BTreeMap::new();
    for i in 0..loop_vertices.len() {
        if let Some(&j) = map.get(&loop_vertices[i]) {
            arrays.push(Vec::new());
            if i - j > 3 && (i - j).is_multiple_of(2) {
                for k in j..i {
                    if map.remove(&loop_vertices[k]).is_some() {
                        arrays.last_mut().expect("an array").push(loop_vertices[k]);
                    }
                }
            }
        }
        map.insert(loop_vertices[i], i);
    }
    if map.len() >= 3 {
        arrays.push(Vec::new());
        for &v in loop_vertices {
            if map.remove(&v).is_some() {
                arrays.last_mut().expect("an array").push(v);
            }
        }
    }
    for lv in &arrays {
        if lv.is_empty() {
            return;
        }
        let mut quads = Vec::new();
        let mut budget = HOLE_BUDGET;
        quad_energy(c, lv, &mut quads, &mut budget, &mut None);
        if budget == 0 {
            continue;
        }
        for p in quads {
            let taken = (0..4).any(|j| c.quad_edges.contains(&(p[j], p[(j + 1) % 4])));
            if !taken {
                for j in 0..4 {
                    c.quad_edges.insert((p[j], p[(j + 1) % 4]));
                }
                c.f.push(p);
            }
        }
    }
}

/// `FixHoles`: every border loop under 25 edges closed with quads.
fn fix_holes(c: &mut Compact) {
    for f in &c.f {
        for j in 0..4 {
            c.quad_edges.insert((f[j], f[(j + 1) % 4]));
        }
    }
    let mut detected = vec![false; c.e2e.len()];
    for i in 0..c.e2e.len() {
        if detected[i] || c.e2e[i] != INVALID {
            continue;
        }
        let mut loop_edges = Vec::new();
        let mut cur = i;
        while !detected[cur] {
            detected[cur] = true;
            loop_edges.push(cur);
            cur = cur / 4 * 4 + (cur + 1) % 4;
            while c.e2e[cur] != INVALID {
                cur = c.e2e[cur] as usize;
                cur = cur / 4 * 4 + (cur + 1) % 4;
            }
        }
        let lv: Vec<u32> = loop_edges.iter().map(|&e| c.f[e / 4][e % 4]).collect();
        if lv.len() < 25 {
            fix_hole(c, &lv);
        }
    }
}

/// `AdvancedExtractQuad` with `BuildTriangleManifold`.
fn advanced_extract_quad(g: &Grid) -> Result<(Compact, DisjointTree), &'static str> {
    let fh = EdgeGraph::downsample(
        g.face_edge_orients.clone(),
        g.face_edge_ids.clone(),
        g.edge_diff.clone(),
        &g.allow_changes,
        -1,
    )?;
    let nv = g.v.len();
    let mut tree = DisjointTree::new(nv);
    for (i, d) in g.edge_diff.iter().enumerate() {
        if *d == [0, 0] {
            tree.merge(g.edge_values[i][0] as usize, g.edge_values[i][1] as usize);
        }
    }
    tree.build_compact_parent();
    let last = fh.f2e.len() - 1;
    let (f2e, e2f, edge_diff, fq) = (
        &fh.f2e[last],
        &fh.e2f[last],
        &fh.edge_diff[last],
        &fh.fq[last],
    );
    let mut face = vec![0usize; f2e.len()];
    for i in 0..g.faces.len() {
        let mut t = i as i32;
        for up in &fh.to_upper_faces {
            t = up[t as usize];
            if t < 0 {
                break;
            }
        }
        if t >= 0 && (t as usize) < face.len() {
            face[t as usize] = i;
        }
    }
    // The grid points gathered into compact points.
    let num_v = tree.compact_num;
    let mut c = Compact {
        vset: vec![Vec::new(); num_v],
        o: vec![DVec3::ZERO; num_v],
        q: vec![DVec3::ZERO; num_v],
        n: vec![DVec3::ZERO; num_v],
        f: Vec::new(),
        v2e: Vec::new(),
        e2e: Vec::new(),
        quad_edges: BTreeSet::new(),
    };
    let mut counter = vec![0usize; num_v];
    for i in 0..g.o.len() {
        let cv = tree.index(i);
        c.vset[cv].push(i);
        c.o[cv] += g.o[i];
        c.n[cv] = normalized(c.n[cv] * counter[cv] as f64 + g.n[i]);
        if counter[cv] == 0 {
            c.q[cv] = g.q[i];
        } else {
            let (a, b) = compat_orient(c.q[cv], c.n[cv], g.q[i], g.n[i]);
            c.q[cv] = normalized(a * counter[cv] as f64 + b);
        }
        counter[cv] += 1;
    }
    for i in 0..num_v {
        if counter[i] > 0 {
            c.o[i] /= counter[i] as f64;
        }
    }

    // BuildTriangleManifold.
    let mut e2e = fh.level_e2e(last);
    let nt = f2e.len();
    let mut tv = vec![[-1i32; 3]; nt];
    let mut num_v = 0i32;
    let (mut vs, mut qs, mut ns, mut os): (Vec<Vec<usize>>, Vec<DVec3>, Vec<DVec3>, Vec<DVec3>) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for i in 0..nt {
        for j in 0..3 {
            if tv[i][j] != -1 {
                continue;
            }
            let f = face[i];
            let v = tree.index(g.faces[f][j] as usize);
            vs.push(c.vset[v].clone());
            qs.push(c.q[v]);
            ns.push(c.n[v]);
            os.push(c.o[v]);
            let deid0 = (i * 3 + j) as i32;
            let mut deid = deid0;
            loop {
                tv[deid as usize / 3][deid as usize % 3] = num_v;
                deid = e2e[(deid / 3 * 3 + (deid + 2) % 3) as usize];
                if deid == deid0 || deid == INVALID {
                    break;
                }
            }
            if deid == INVALID {
                deid = deid0;
                loop {
                    deid = e2e[deid as usize];
                    if deid == INVALID {
                        break;
                    }
                    deid = deid / 3 * 3 + (deid + 1) % 3;
                    tv[deid as usize / 3][deid as usize % 3] = num_v;
                }
            }
            num_v += 1;
        }
    }
    loop {
        let num_v0 = num_v;
        let mut vert_to_dedge: Vec<Vec<usize>> = vec![Vec::new(); num_v as usize];
        for i in 0..nt {
            let pt = tv[i];
            if pt[0] == pt[1] || pt[1] == pt[2] || pt[2] == pt[0] {
                for j in 0..3 {
                    let t = e2e[i * 3 + j];
                    if t != INVALID {
                        e2e[t as usize] = INVALID;
                    }
                }
                for j in 0..3 {
                    e2e[i * 3 + j] = INVALID;
                }
            } else {
                for j in 0..3 {
                    vert_to_dedge[pt[j] as usize].push(i * 3 + j);
                }
            }
        }
        let mut colors = vec![-1i32; nt * 3];
        for i in 0..vert_to_dedge.len() {
            let mut num_color = 0i32;
            for jx in 0..vert_to_dedge[i].len() {
                let deid0 = vert_to_dedge[i][jx];
                if colors[deid0] != -1 {
                    continue;
                }
                let mut l: VecDeque<usize> = VecDeque::new();
                let mut deid = deid0 as i32;
                loop {
                    l.push_back(deid as usize);
                    deid = deid / 3 * 3 + (deid + 2) % 3;
                    deid = e2e[deid as usize];
                    if deid == INVALID || deid as usize == deid0 {
                        break;
                    }
                }
                if deid == INVALID {
                    deid = deid0 as i32;
                    loop {
                        deid = e2e[deid as usize];
                        if deid == INVALID {
                            break;
                        }
                        deid = deid / 3 * 3 + (deid + 1) % 3;
                        if deid as usize == deid0 {
                            break;
                        }
                        l.push_front(deid as usize);
                    }
                }
                let dedges: Vec<usize> = l.into_iter().collect();
                let mut loc: BTreeMap<(i32, i32), usize> = BTreeMap::new();
                let mut deid_colors = vec![num_color; dedges.len()];
                num_color += 1;
                for jj in 0..dedges.len() {
                    let de = dedges[jj];
                    colors[de] = 0;
                    let pt = (tv[de / 3][de % 3], tv[de / 3][(de + 1) % 3]);
                    if let Some(&s) = loc.get(&pt) {
                        for k in s..jj {
                            let d1 = dedges[k];
                            loc.remove(&(tv[d1 / 3][d1 % 3], tv[d1 / 3][(d1 + 1) % 3]));
                            deid_colors[k] = num_color;
                        }
                        num_color += 1;
                    }
                    loc.insert(pt, jj);
                }
                for j in 0..dedges.len() {
                    let de = dedges[j];
                    let color = deid_colors[j];
                    if color > 0 {
                        tv[de / 3][de % 3] = num_v + color - 1;
                    }
                }
            }
            if num_color > 1 {
                for _ in 0..num_color - 1 {
                    vs.push(vs[i].clone());
                    os.push(os[i]);
                    ns.push(ns[i]);
                    qs.push(qs[i]);
                }
                num_v += num_color - 1;
            }
        }
        if num_v == num_v0 {
            break;
        }
    }
    let mut tri: Vec<[i32; 3]> = Vec::new();
    let mut tri_edges: Vec<[i32; 3]> = Vec::new();
    for i in 0..nt {
        let pt = tv[i];
        if pt[0] == pt[1] || pt[1] == pt[2] || pt[2] == pt[0] {
            continue;
        }
        tri.push(pt);
        tri_edges.push(f2e[i]);
    }
    let _ = fq;
    let mut quads: BTreeMap<(i32, i32), ([i32; 3], [i32; 3])> = BTreeMap::new();
    for i in 0..tri.len() {
        for j in 0..3 {
            let e = tri_edges[i][j] as usize;
            let (v1, v2, v3) = (tri[i][j], tri[i][(j + 1) % 3], tri[i][(j + 2) % 3]);
            if edge_diff[e][0].abs() == 1 && edge_diff[e][1].abs() == 1 {
                let key = (v1.min(v2), v1.max(v2));
                match quads.get_mut(&key) {
                    Some(q) => q.1 = [v1, v2, v3],
                    None => {
                        quads.insert(key, ([v1, v2, v3], [-1, -1, -1]));
                    }
                }
            }
        }
    }
    let _ = e2f;
    c.f = quads
        .values()
        .filter(|(a, b)| b[0] != -1 && a[2] != b[2])
        .map(|(a, b)| [a[1], a[2], a[0], b[2]].map(|x| x as u32))
        .collect();
    c.vset = vs;
    c.o = os;
    c.n = ns;
    c.q = qs;
    c.graph();
    loop {
        let before = c.f.len();
        c.f.retain(|f| !(0..3).any(|j| (j + 1..4).any(|k| f[j] == f[k])));
        if c.f.len() == before {
            break;
        }
        c.graph();
    }
    fix_holes(&mut c);
    c.graph();
    Ok((c, tree))
}

/// `FixValence`.
fn fix_valence(c: &mut Compact) {
    // Valence two removed.
    loop {
        let mut update = false;
        let mut marks = vec![false; c.v2e.len()];
        let mut erased = vec![false; c.f.len()];
        for i in 0..c.v2e.len() {
            let deid0 = c.v2e[i];
            if marks[i] || deid0 == INVALID {
                continue;
            }
            let mut deid = deid0;
            let mut dedges = Vec::new();
            loop {
                dedges.push(deid as usize);
                let d1 = deid / 4 * 4 + (deid + 3) % 4;
                deid = c.e2e[d1 as usize];
                if deid == deid0 || deid == INVALID {
                    break;
                }
            }
            if dedges.len() == 2 {
                let at = |d: usize, k: usize| c.f[d / 4][(d + k) % 4] as usize;
                let (v1, v2, v3, v4) = (
                    at(dedges[0], 1),
                    at(dedges[0], 2),
                    at(dedges[1], 1),
                    at(dedges[1], 2),
                );
                if marks[v1] || marks[v2] || marks[v3] || marks[v4] {
                    continue;
                }
                marks[v1] = true;
                marks[v2] = true;
                marks[v3] = true;
                marks[v4] = true;
                if v1 == v2 || v1 == v3 || v1 == v4 || v2 == v3 || v2 == v4 || v3 == v4 {
                    erased[dedges[0] / 4] = true;
                } else {
                    c.f[dedges[0] / 4] = [v1, v2, v3, v4].map(|x| x as u32);
                }
                erased[dedges[1] / 4] = true;
                update = true;
            }
        }
        if !update {
            break;
        }
        let mut k = 0;
        c.f.retain(|_| {
            k += 1;
            !erased[k - 1]
        });
        c.graph();
    }
    // A point whose fan splits made one point per fan.
    let mut v_dedges: Vec<Vec<usize>> = vec![Vec::new(); c.v2e.len()];
    for i in 0..c.f.len() {
        for j in 0..4 {
            v_dedges[c.f[i][j] as usize].push(i * 4 + j);
        }
    }
    let mut top = c.v2e.len();
    for i in 0..v_dedges.len() {
        let mut groups: BTreeMap<usize, usize> = BTreeMap::new();
        let mut group_id = 0usize;
        for &d0 in &v_dedges[i] {
            if groups.contains_key(&d0) {
                continue;
            }
            let mut deid = d0 as i32;
            loop {
                groups.insert(deid as usize, group_id);
                deid = deid / 4 * 4 + (deid + 3) % 4;
                deid = c.e2e[deid as usize];
                if deid == d0 as i32 || deid == INVALID {
                    break;
                }
            }
            if deid == INVALID {
                deid = d0 as i32;
                while c.e2e[deid as usize] != INVALID {
                    deid = c.e2e[deid as usize];
                    deid = deid / 4 * 4 + (deid + 1) % 4;
                    groups.insert(deid as usize, group_id);
                }
            }
            group_id += 1;
        }
        if group_id > 1 {
            for (&d, &g) in &groups {
                if g >= 1 {
                    c.f[d / 4][d % 4] = (top - 1 + g) as u32;
                }
            }
            for _ in 1..group_id {
                c.push_copy(i);
            }
            top = c.o.len();
        }
    }
    c.graph();
    // Valence over five lowered.
    loop {
        let mut update = false;
        let mut marks = vec![false; c.v2e.len()];
        let mut valences = vec![0i32; c.v2e.len()];
        for i in 0..c.v2e.len() {
            let deid0 = c.v2e[i];
            if deid0 == INVALID {
                continue;
            }
            let mut deid = deid0;
            let mut count = 0;
            loop {
                count += 1;
                let d1 = c.e2e[deid as usize];
                if d1 == INVALID {
                    count += 1;
                    break;
                }
                deid = d1 / 4 * 4 + (d1 + 1) % 4;
                if deid == deid0 {
                    break;
                }
            }
            valences[i] = count;
        }
        let mut heap: std::collections::BinaryHeap<(i32, usize)> = valences
            .iter()
            .enumerate()
            .filter(|&(_, &v)| v > 5)
            .map(|(i, &v)| (v, i))
            .collect();
        while let Some((val, vi)) = heap.pop() {
            if marks[vi] {
                continue;
            }
            let deid0 = c.v2e[vi];
            if deid0 == INVALID {
                continue;
            }
            let mut deid = deid0;
            let (mut lv, mut ld) = (Vec::new(), Vec::new());
            let mut marked = false;
            loop {
                let v = c.f[deid as usize / 4][(deid as usize + 1) % 4] as usize;
                ld.push(deid as usize);
                lv.push(v);
                if marks.get(v).copied().unwrap_or(false) {
                    marked = true;
                }
                let d1 = c.e2e[deid as usize];
                if d1 == INVALID {
                    break;
                }
                deid = d1 / 4 * 4 + (d1 + 1) % 4;
                if deid == deid0 {
                    break;
                }
            }
            if marked {
                continue;
            }
            // (The reference's other branch cannot be reached: the walk
            // never leaves `deid` at no edge.)
            let step = ((val + 1) / 2) as usize;
            let mut min_val = (i32::MAX, i32::MAX);
            let mut split = usize::MAX;
            for i in 0..lv.len() {
                if i + step >= lv.len() {
                    continue;
                }
                let (mut a, mut b) = (
                    valences.get(lv[i]).copied().unwrap_or(0),
                    valences.get(lv[i + step]).copied().unwrap_or(0),
                );
                if a < b {
                    std::mem::swap(&mut a, &mut b);
                }
                if (a, b) < min_val {
                    min_val = (a, b);
                    split = i + 1;
                }
            }
            if split == usize::MAX || min_val.0 >= val {
                continue;
            }
            update = true;
            let new = c.o.len() as u32;
            for id in split..split + step {
                if let Some(&d) = ld.get(id) {
                    c.f[d / 4][d % 4] = new;
                }
            }
            let m = lv.len();
            c.f.push([
                new,
                lv[(split + m - 1) % m] as u32,
                vi as u32,
                lv[(split + step - 1 + m) % m] as u32,
            ]);
            marks[vi] = true;
            for &v in &lv {
                if v < marks.len() {
                    marks[v] = true;
                }
            }
            c.push_copy(vi);
        }
        if !update {
            break;
        }
        c.graph();
    }
    // Points no face uses dropped.
    let mut used = vec![false; c.o.len()];
    for f in &c.f {
        for &v in f {
            used[v as usize] = true;
        }
    }
    let mut new_of = vec![0u32; c.o.len()];
    let mut top = 0usize;
    for i in 0..c.o.len() {
        if !used[i] {
            continue;
        }
        c.n[top] = c.n[i];
        c.o[top] = c.o[i];
        c.q[top] = c.q[i];
        c.vset[top] = std::mem::take(&mut c.vset[i]);
        new_of[i] = top as u32;
        top += 1;
    }
    for f in &mut c.f {
        for v in f.iter_mut() {
            *v = new_of[*v as usize];
        }
    }
    c.n.truncate(top);
    c.o.truncate(top);
    c.q.truncate(top);
    c.vset.truncate(top);
    c.graph();
}

/// The ideal offsets of the quad edges from the grid (`ComputeIndexMap`
/// after `FixValence`), averaged; edges round turned-over grid faces left
/// unknown. Returns (offsets, how many seen, the directed-edge map).
#[allow(clippy::type_complexity)]
fn quad_edge_offsets(g: &Grid, c: &Compact) -> (Vec<DVec3>, Vec<u32>, BTreeMap<(u32, u32), usize>) {
    let mut o2e: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for (i, f) in c.f.iter().enumerate() {
        for j in 0..4 {
            o2e.insert((f[j], f[(j + 1) % 4]), i * 4 + j);
        }
    }
    let mut v2o: Vec<Vec<u32>> = vec![Vec::new(); g.v.len()];
    for (i, set) in c.vset.iter().enumerate() {
        for &v in set {
            v2o[v].push(i as u32);
        }
    }
    let mut diffs = vec![DVec3::ZERO; c.f.len() * 4];
    let mut count = vec![0u32; c.f.len() * 4];
    for i in 0..g.faces.len() {
        for j in 0..3 {
            let (v1, v2) = (g.faces[i][j] as usize, g.faces[i][(j + 1) % 3] as usize);
            let e = g.face_edge_ids[i][j] as usize;
            if v1 as u32 != g.edge_values[e][0] {
                continue;
            }
            let d = g.edge_diff[e];
            if d[0].abs() + d[1].abs() != 1 {
                continue;
            }
            if v2o[v1].len() > 1 || v2o[v2].len() > 1 {
                continue;
            }
            for &o1 in &v2o[v1] {
                for &o2 in &v2o[v2] {
                    if let Some(&de) = o2e.get(&(o1, o2)) {
                        let cv = ideal_offset(g, v1, v2, d);
                        count[de] += 1;
                        diffs[de] += cv;
                        if let Some(&re) = o2e.get(&(o2, o1)) {
                            count[re] += 1;
                            diffs[re] -= cv;
                        }
                    }
                }
            }
        }
    }
    for i in 0..g.faces.len() {
        let a = rshift90(
            g.edge_diff[g.face_edge_ids[i][0] as usize],
            g.face_edge_orients[i][0],
        );
        let b = rshift90(
            g.edge_diff[g.face_edge_ids[i][1] as usize],
            g.face_edge_orients[i][1],
        );
        if a[0] * b[1] - a[1] * b[0] < 0 {
            for j in 0..3 {
                let (v1, v2) = (g.faces[i][j] as usize, g.faces[i][(j + 1) % 3] as usize);
                for &o1 in &v2o[v1] {
                    for &o2 in &v2o[v2] {
                        if let Some(&de) = o2e.get(&(o1, o2)) {
                            count[de] = 0;
                            diffs[de] = DVec3::ZERO;
                        }
                    }
                }
            }
        }
    }
    for i in 0..count.len() {
        if count[i] != 0 {
            diffs[i] /= count[i] as f64;
            count[i] = 1;
        }
    }
    (diffs, count, o2e)
}

/// `optimize_positions_dynamic`, without creases.
fn optimize_positions_dynamic(
    g: &Grid,
    c: &mut Compact,
    mut diffs: Vec<DVec3>,
    mut count: Vec<u32>,
    o2e: &BTreeMap<(u32, u32), usize>,
    sharp: &BTreeMap<usize, (DVec3, DVec3)>,
) {
    let no = c.o.len();
    let mut uncertain: BTreeSet<u32> = BTreeSet::new();
    for (&(a, b), &de) in o2e {
        if count[de] == 0 {
            uncertain.insert(a);
            uncertain.insert(b);
        }
    }
    let mut vind = vec![usize::MAX; no];
    let mut links: Vec<VecDeque<u32>> = vec![VecDeque::new(); no];
    let mut dedges: Vec<VecDeque<usize>> = vec![VecDeque::new(); no];
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); g.v.len()];
    for t in &g.faces {
        for j in 0..3 {
            adj[t[j] as usize].push(t[(j + 1) % 3] as usize);
        }
    }
    // BuildConnection.
    for i in 0..no {
        let deid0 = c.v2e[i];
        if deid0 == INVALID {
            continue;
        }
        let mut deid = deid0;
        loop {
            links[i].push_back(c.f[deid as usize / 4][(deid as usize + 1) % 4]);
            dedges[i].push_back(deid as usize);
            deid = c.e2e[(deid / 4 * 4 + (deid + 3) % 4) as usize];
            if deid == INVALID || deid == deid0 {
                break;
            }
        }
        if deid == INVALID {
            deid = deid0;
            loop {
                deid = c.e2e[deid as usize];
                if deid == INVALID {
                    break;
                }
                deid = deid / 4 * 4 + (deid + 1) % 4;
                links[i].push_front(c.f[deid as usize / 4][(deid as usize + 1) % 4]);
                dedges[i].push_front(deid as usize);
            }
        }
    }
    let cos10 = (10.0f64 / 180.0 * REF_PI).cos();
    let max_iter = 10;
    for iter in 0..max_iter {
        // FindNearest.
        for i in 0..no {
            if vind[i] == usize::MAX {
                let (mut best, mut at) = (1e30f64, usize::MAX);
                for &v in &c.vset[i] {
                    let d = (g.v[v] - c.o[i]).length_squared();
                    if d < best {
                        best = d;
                        at = v;
                    }
                }
                if at != usize::MAX {
                    vind[i] = at;
                    let x = (c.o[i] - g.v[at]).dot(g.n[at]);
                    c.o[i] -= x * g.n[at];
                }
            } else {
                let mut cur = vind[i];
                let n = g.n[cur];
                let mut cur_d = (c.o[i] - g.v[cur]).length_squared();
                loop {
                    let mut next = usize::MAX;
                    for &v in &adj[cur] {
                        if g.n[v].dot(n) < cos10 {
                            continue;
                        }
                        let d = (c.o[i] - g.v[v]).length_squared();
                        if d < cur_d {
                            cur_d = d;
                            next = v;
                        }
                    }
                    if next == usize::MAX {
                        break;
                    }
                    let (n1, n2) = (g.n[cur], g.n[next]);
                    let axis = n1.cross(n2);
                    let angle = axis.length().atan2(n1.dot(n2));
                    for &e in &dedges[i] {
                        diffs[e] = angle_axis(angle, axis, diffs[e]);
                    }
                    cur = next;
                }
                vind[i] = cur;
            }
        }
        // ComputeDistance: unknown offsets filled round their point.
        let mut unobserved: BTreeSet<u32> = BTreeSet::new();
        for (&(a, _), &de) in o2e {
            if count[de] == 0 {
                unobserved.insert(a);
            }
        }
        loop {
            let mut update = false;
            let mut observed: BTreeSet<u32> = BTreeSet::new();
            for &p in &unobserved {
                let pu = p as usize;
                let edges: Vec<usize> = dedges[pu].iter().copied().collect();
                let mut obs: Vec<bool> = edges.iter().map(|&e| count[e] != 0).collect();
                if obs.iter().filter(|&&o| o).count() <= 1 {
                    continue;
                }
                update = true;
                observed.insert(p);
                let ne = edges.len();
                for i in 0..ne {
                    if obs[i] {
                        continue;
                    }
                    let mut interp: VecDeque<usize> = VecDeque::new();
                    let mut j = i as isize;
                    while !obs[j as usize] {
                        interp.push_front(j as usize);
                        j -= 1;
                        if j < 0 {
                            j = ne as isize - 1;
                        }
                    }
                    let mut j = (i + 1) % ne;
                    while !obs[j] {
                        interp.push_back(j);
                        j += 1;
                        if j == ne {
                            j = 0;
                        }
                    }
                    let front = *interp.front().expect("one");
                    let back = *interp.back().expect("one");
                    let mut dl = diffs[edges[(front + ne - 1) % ne]];
                    let lenl = dl.length();
                    let mut dr = diffs[edges[(back + 1) % ne]];
                    let lenr = dr.length();
                    if lenl <= 0.0 || lenr <= 0.0 {
                        for &q in &interp {
                            obs[q] = true;
                        }
                        continue;
                    }
                    dl /= lenl;
                    dr /= lenr;
                    let mut nrm = normalized(dl.cross(dr));
                    let mut angle = dl.cross(dr).length().atan2(dl.dot(dr));
                    if angle < 0.0 {
                        angle += 2.0 * REF_PI;
                    }
                    let nc = g.n[vind[pu]];
                    if nrm.dot(nc) < 0.0 {
                        nrm = -nrm;
                        angle = 2.0 * REF_PI - angle;
                    }
                    let _ = nrm;
                    let k = interp.len() as f64 + 1.0;
                    let step = (lenr - lenl) / k;
                    angle /= k;
                    let dlp = normalized(nc.cross(dl));
                    let mut t = 0.0;
                    for &q in &interp {
                        t += 1.0;
                        obs[q] = true;
                        let ad = angle * t;
                        let e = edges[q];
                        let re = c.e2e[e];
                        count[e] = 2;
                        diffs[e] = (ad.cos() * dl + ad.sin() * dlp) * (lenl + step * t);
                        if re != INVALID {
                            count[re as usize] = 2;
                            diffs[re as usize] = -diffs[e];
                        }
                    }
                }
            }
            if !update {
                break;
            }
            for p in &observed {
                unobserved.remove(p);
            }
        }
        // The solve.
        let mut qc: Vec<DVec3> = (0..no).map(|i| g.q[vind[i].min(g.q.len() - 1)]).collect();
        let nc: Vec<DVec3> = (0..no).map(|i| g.n[vind[i].min(g.n.len() - 1)]).collect();
        let mut vc: Vec<DVec3> = (0..no).map(|i| g.v[vind[i].min(g.v.len() - 1)]).collect();
        // Crease points are pinned across the line; non-corners move along it.
        let mut fixed_dim = vec![false; no * 2];
        for (&i, &(_, dir)) in sharp {
            fixed_dim[i * 2 + 1] = true;
            if dir.length() < 0.5 {
                fixed_dim[i * 2] = true;
            }
        }
        for i in 0..no {
            if fixed_dim[i * 2 + 1]
                && !fixed_dim[i * 2]
                && let Some(&(pos, dir)) = sharp.get(&i)
            {
                qc[i] = dir;
                vc[i] = pos;
            }
        }
        let mut x = vec![0.0f64; no * 2];
        for i in 0..no {
            let qy = nc[i].cross(qc[i]);
            x[i * 2] = (c.o[i] - vc[i]).dot(qc[i]);
            x[i * 2 + 1] = (c.o[i] - vc[i]).dot(qy);
        }
        let mut entries: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); no * 2];
        let mut b = vec![0.0f64; no * 2];
        for i in 0..no {
            let (qx, qy) = (qc[i], nc[i].cross(qc[i]));
            for &j in &links[i] {
                let j = j as usize;
                let (qx2, qy2) = (qc[j], nc[j].cross(qc[j]));
                let de = o2e.get(&(i as u32, j as u32)).copied().unwrap_or(0);
                let cc = diffs[de] - (vc[j] - vc[i]);
                let vid = [j * 2, j * 2 + 1, i * 2, i * 2 + 1];
                let w = [qx2, qy2, -qx, -qy];
                for ii in 0..4 {
                    for jj in 0..4 {
                        *entries[vid[ii]].entry(vid[jj]).or_insert(0.0) += w[ii].dot(w[jj]);
                    }
                    b[vid[ii]] += w[ii].dot(cc);
                }
            }
        }
        // Eliminate the pinned dimensions (Dirichlet conditions).
        for i in 0..no * 2 {
            if fixed_dim[i] {
                b[i] = x[i];
                entries[i].clear();
                entries[i].insert(i, 1.0);
            } else {
                let mut kept: BTreeMap<usize, f64> = BTreeMap::new();
                for (&col, &val) in &entries[i] {
                    if fixed_dim[col] {
                        b[i] -= val * x[col];
                    } else {
                        kept.insert(col, val);
                    }
                }
                entries[i] = kept;
            }
        }
        for i in 0..entries.len() {
            if entries[i].is_empty() {
                entries[i].insert(i, 1.0);
                b[i] = x[i];
            }
        }
        let solved = solve_symmetric(&rows_of(entries), &b, &x);
        for i in 0..no {
            let qy = nc[i].cross(qc[i]);
            let (a, bb) = (solved[i * 2], solved[i * 2 + 1]);
            if a.is_finite() && bb.is_finite() {
                c.o[i] = vc[i] + qc[i] * a + qy * bb;
            }
        }
        if iter + 1 == max_iter {
            for _ in 0..5 {
                for i in 0..no {
                    if dedges[i].len() != 4 || uncertain.contains(&(i as u32)) {
                        let (mut n, mut v) = (DVec3::ZERO, DVec3::ZERO);
                        let v0 = c.o[i];
                        for &e in &dedges[i] {
                            let v1 = c.o[c.f[e / 4][(e + 1) % 4] as usize];
                            let v2 = c.o[c.f[e / 4][(e + 3) % 4] as usize];
                            n += (v1 - v0).cross(v2 - v0);
                            v += v1;
                        }
                        if dedges[i].is_empty() {
                            continue;
                        }
                        let n = normalized(n);
                        let mut off = v / dedges[i].len() as f64 - v0;
                        off -= off.dot(n) * n;
                        c.o[i] += off;
                    }
                }
            }
        }
    }
}

/// QuadriFlow from the integer grid to quads: positions fixed, quads
/// extracted, valence fixed, positions solved (`ComputeIndexMap`'s end).
pub(crate) fn extract(g: &mut Grid, pins: &[(usize, usize)]) -> Result<Quads, &'static str> {
    let mut clock = super::StageClock::start();
    let sharp_vertices = sharp_vertex_set(g);
    let sharp_constraints = optimize_positions_sharp(g, &sharp_vertices);
    clock.lap(format_args!("sharp constraints"));
    optimize_positions_fixed(g, &sharp_vertices, &sharp_constraints);
    clock.lap(format_args!("fixed positions"));
    let (mut c, _tree) = advanced_extract_quad(g)?;
    clock.lap(format_args!("quad extraction"));
    fix_valence(&mut c);
    if c.f.is_empty() {
        return Err("QuadriFlow made no quads");
    }
    clock.lap(format_args!("valence repair"));
    // Each extracted point that covers a crease grid point snaps to it and
    // carries the crease constraint (`compact_sharp_constraints`); a corner
    // (zero direction) is not overwritten by a plain crease point.
    let mut compact_sharp: BTreeMap<usize, (DVec3, DVec3)> = BTreeMap::new();
    for i in 0..c.vset.len() {
        let vs = c.vset[i].clone();
        for p in vs {
            if let Some(&(_, dir)) = sharp_constraints.get(&p) {
                let replace = match compact_sharp.get(&i) {
                    None => true,
                    Some(&(_, d)) => d != DVec3::ZERO,
                };
                if replace {
                    c.o[i] = g.o[p];
                    compact_sharp.insert(i, (c.o[i], dir));
                }
            }
        }
    }
    let (diffs, count, o2e) = quad_edge_offsets(g, &c);
    clock.lap(format_args!("edge offsets and constraints"));
    optimize_positions_dynamic(g, &mut c, diffs, count, &o2e, &compact_sharp);
    clock.lap(format_args!("dynamic positions"));
    // Carry the actual grid membership through compaction. An unrelated
    // sheet may be closer in Euclidean space than the edited surface.
    let mut patches = Vec::new();
    for &(v, degree) in pins {
        let mut patch = BTreeSet::new();
        for (i, set) in c.vset.iter().enumerate() {
            if set.contains(&v) {
                patch.insert(i as u32);
            }
        }
        for _ in 0..if degree == 4 { 2 } else { 1 } {
            let seeds = patch.clone();
            for f in &c.f {
                if f.iter()
                    .any(|i| seeds.contains(i) && !compact_sharp.contains_key(&(*i as usize)))
                {
                    patch.extend(*f);
                }
            }
        }
        patches.push(Patch { v, degree, patch });
    }
    Ok(Quads {
        o: c.o,
        faces: c.f,
        patches,
        protected: if pins.is_empty() {
            BTreeSet::new()
        } else {
            compact_sharp.into_keys().map(|i| i as u32).collect()
        },
    })
}

/// Whether Remesh runs the reference's `-sat` pass. Off by default, as in the
/// reference. From 0.0.87 the pass is effective — the in-house CDCL solver
/// ([`super::flow::solve_local`]) clears the flips the coarse-to-fine pass
/// leaves, where the earlier arc-consistency search ran out of its budget —
/// but running it across every flip group at four thresholds is too slow on
/// scans (bumpy 361 s), so it stays off until the `fix_flip_sat` driver is
/// faster (§6.2).
pub(crate) const SAT: bool = false;

/// Sharp (crease) edges per directed edge `3f + i` (from `faces[f][i]` to
/// `faces[f][(i + 1) % 3]`): a manifold edge whose two faces meet at more than
/// `feature_angle` degrees by the normals' angle (0 holds none), as the
/// triangle remesh ([`crate::isotropic`]). Both half-edges of a crease are set.
fn sharp_edges(v: &[DVec3], faces: &[[u32; 3]], feature_angle: f64) -> Vec<bool> {
    let mut sharp = vec![false; faces.len() * 3];
    if feature_angle <= 0.0 {
        return sharp;
    }
    let limit = feature_angle.to_radians().cos();
    let normal = |f: usize| -> DVec3 {
        let [a, b, c] = faces[f].map(|x| v[x as usize]);
        (b - a).cross(c - a)
    };
    // Undirected edge → its (up to two) directed-edge indices.
    let mut edges: BTreeMap<(u32, u32), [i32; 2]> = BTreeMap::new();
    for (f, t) in faces.iter().enumerate() {
        for i in 0..3 {
            let (a, b) = (t[i], t[(i + 1) % 3]);
            let key = if a < b { (a, b) } else { (b, a) };
            let slot = edges.entry(key).or_insert([-1, -1]);
            if slot[0] == -1 {
                slot[0] = (3 * f + i) as i32;
            } else if slot[1] == -1 {
                slot[1] = (3 * f + i) as i32;
            }
        }
    }
    for &[e0, e1] in edges.values() {
        if e0 < 0 || e1 < 0 {
            // A border or non-manifold edge is not a crease here.
            continue;
        }
        let (n0, n1) = (normal(e0 as usize / 3), normal(e1 as usize / 3));
        if n0.length_squared() > 0.0
            && n1.length_squared() > 0.0
            && n0.normalize().dot(n1.normalize()) < limit
        {
            sharp[e0 as usize] = true;
            sharp[e1 as usize] = true;
        }
    }
    sharp
}

/// Marks as creases the half-edges whose both points lie on an enabled
/// symmetry plane through the origin (M15 feature 3). The clip
/// (`super::clip_region`) put exact points on each plane, so a plane edge's
/// two points read 0 on that axis.
fn mark_plane_creases(sharp: &mut [bool], v: &[DVec3], faces: &[[u32; 3]], symmetry: [bool; 3]) {
    let bbox = v.iter().fold(0.0f64, |m, p| {
        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
    });
    let eps = (1e-6 * bbox).max(1e-9);
    let on = |vi: u32, a: usize| v[vi as usize].to_array()[a].abs() < eps;
    for (f, t) in faces.iter().enumerate() {
        for i in 0..3 {
            let (va, vb) = (t[i], t[(i + 1) % 3]);
            if (0..3).any(|a| symmetry[a] && on(va, a) && on(vb, a)) {
                sharp[3 * f + i] = true;
            }
        }
    }
}

/// QuadriFlow on a field: the integer grid, the flow, the flip fix and the
/// extraction. `None` when a stage fails (Remesh then uses Instant Meshes'
/// extraction, as before 0.0.86).
#[allow(clippy::too_many_arguments)]
pub(crate) fn quadriflow(
    v: &[DVec3],
    n: &[DVec3],
    q: &[DVec3],
    o: &[DVec3],
    s: &[f64],
    faces: &[[u32; 3]],
    feature_angle: f64,
    variant: u64,
    symmetry: [bool; 3],
    group_creases: &HashSet<(u32, u32)>,
    pins: &[(usize, usize)],
) -> Option<Quads> {
    let mut clock = super::StageClock::start();
    let mut sharp = sharp_edges(v, faces, feature_angle);
    // Symmetry (M15 feature 3): hold the edges lying on an enabled plane
    // through the origin as creases, so the orientation runs along the seam.
    // (The position field is pinned to the plane separately — `field::Level`.)
    if symmetry.iter().any(|&b| b) {
        mark_plane_creases(&mut sharp, v, faces, symmetry);
    }
    // Keep Groups (M15): the vertex-group boundary edges carried in from the
    // subdivision are held as creases too, so quad loops follow them.
    if !group_creases.is_empty() {
        for (f, t) in faces.iter().enumerate() {
            for i in 0..3 {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                if group_creases.contains(&(a.min(b), a.max(b))) {
                    sharp[3 * f + i] = true;
                }
            }
        }
    }
    clock.lap(format_args!("crease detection"));
    let mut g = Grid::build(
        &super::flow::Input {
            v,
            n,
            q,
            o,
            s,
            faces,
            sharp: &sharp,
        },
        variant,
    );
    clock.lap(format_args!("grid build"));
    if let Err(reason) = g.index_map(SAT) {
        clock.lap(format_args!("index map failed: {reason}"));
        return None;
    }
    clock.lap(format_args!("index map"));
    // The seam is pinned to the plane after the reprojection onto the source
    // (`super::remesh`), since that reprojection would otherwise pull it off.
    extract(&mut g, pins).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quad::flow::tests::sphere_grid;

    fn fan(n: usize) -> (Vec<DVec3>, Vec<Vec<u32>>) {
        let mut p = vec![DVec3::ZERO];
        for i in 0..2 * n {
            let a = std::f64::consts::PI * i as f64 / n as f64;
            p.push(DVec3::new(a.cos(), a.sin(), 0.) * if i % 2 == 0 { 1. } else { 1.5 });
        }
        let faces = (0..n as u32)
            .map(|i| vec![0, 2 * i + 1, 2 * i + 2, (2 * i + 2) % (2 * n as u32) + 1])
            .collect();
        (p, faces)
    }

    #[test]
    fn draft_neighbour_check_includes_opposite_corners_and_excludes_open_fans() {
        for degree in [3, 4, 5] {
            let (_, mut faces) = fan(degree);
            // Vertex 1 shares an edge with the centre, vertex 2 only a face.
            for corner in [1, 2] {
                let expected = if degree == 4 {
                    BTreeMap::new()
                } else {
                    BTreeMap::from([(0, degree)])
                };
                assert_eq!(neighbouring_poles(&faces, corner), expected);
            }
            faces.pop();
            assert!(neighbouring_poles(&faces, 2).is_empty());
        }
    }

    #[test]
    fn draft_relocation_preserves_neighbouring_cube_poles() {
        let mut p = vec![
            DVec3::new(-1., -1., -1.),
            DVec3::new(1., -1., -1.),
            DVec3::new(1., 1., -1.),
            DVec3::new(-1., 1., -1.),
            DVec3::new(-1., -1., 1.),
            DVec3::new(1., -1., 1.),
            DVec3::new(1., 1., 1.),
            DVec3::new(-1., 1., 1.),
        ];
        let faces = vec![
            vec![0, 3, 2, 1],
            vec![4, 5, 6, 7],
            vec![0, 1, 5, 4],
            vec![1, 2, 6, 5],
            vec![2, 3, 7, 6],
            vec![3, 0, 4, 7],
        ];
        let original = p.clone();
        let patch = Patch {
            v: 0,
            degree: 3,
            patch: BTreeSet::from([0]),
        };
        let target = p[0] + 0.1 * DVec3::X;
        let checks =
            bind_poles(&[patch], BTreeSet::new(), &[target], &[1.], &mut p, &faces).unwrap();
        assert_eq!(p[0], target);
        assert_eq!(&p[1..], &original[1..]);
        assert_eq!(
            checks[0].neighbours,
            BTreeMap::from([(1, 3), (2, 3), (3, 3), (4, 3), (5, 3), (7, 3)])
        );
    }

    #[test]
    fn draft_refuses_to_create_neighbouring_poles() {
        for degree in [3, 5] {
            let mut p: Vec<_> = (0..36)
                .map(|i| DVec3::new((i % 6) as f64, (i / 6) as f64, 0.))
                .collect();
            p[14].y -= 0.2;
            p[20].y += 0.2;
            let f: Vec<_> = (0..30)
                .filter(|i| i % 6 != 5)
                .map(|i| vec![i, i + 1, i + 7, i + 6])
                .collect();
            let id = if degree == 3 { 14 } else { 13 };
            let patch = Patch {
                v: 0,
                degree,
                patch: BTreeSet::from([id]),
            };
            let original = p.clone();
            assert!(
                bind_poles(
                    &[patch],
                    BTreeSet::new(),
                    &[original[id as usize]],
                    &[1.],
                    &mut p,
                    &f
                )
                .is_err()
            );
            assert_eq!(p, original);
            assert!((0..36).all(|i| !closed_fan(&f, i, 3) && !closed_fan(&f, i, 5)));
        }
    }

    #[test]
    fn draft_rebinds_three_and_five_after_smoothing() {
        for degree in [3, 5] {
            let (mut p, faces) = fan(degree);
            let original = faces.clone();
            let target = DVec3::new(0.08, 0.03, 0.);
            let patch = Patch {
                v: 0,
                degree,
                patch: BTreeSet::from([0]),
            };
            bind_poles(&[patch], BTreeSet::new(), &[target], &[1.], &mut p, &faces).unwrap();
            assert_eq!(p[0], target);
            assert_eq!(faces, original);
            assert!(closed_fan(&faces, 0, degree));
        }
    }

    #[test]
    fn final_reflections_keep_three_and_five_poles_and_regular_fans() {
        for degree in [3, 4, 5] {
            let (mut points, mut faces) = fan(degree);
            let target = DVec3::new(3.08, 3.03, 0.);
            for v in &mut points {
                *v += DVec3::new(3., 3., 0.);
            }
            let patch = Patch {
                v: 0,
                degree,
                patch: BTreeSet::from([0]),
            };
            let mut bindings = bind_poles(
                &[patch],
                BTreeSet::new(),
                &[target],
                &[1.],
                &mut points,
                &faces,
            )
            .unwrap();
            super::super::mirror_weld(&mut points, &mut faces, &[0, 1], &mut bindings, true)
                .unwrap();
            assert_eq!(bindings.len(), 4);
            for b in &bindings {
                let p = points[b.vertex as usize].to_array().map(|x| x as f32);
                b.verify(&faces, p).unwrap();
                if degree != 4 {
                    assert!(b.verify(&faces, [0.; 3]).is_err());
                }
            }
            faces.pop();
            assert!(
                bindings
                    .last()
                    .unwrap()
                    .verify(
                        &faces,
                        points[bindings.last().unwrap().vertex as usize]
                            .to_array()
                            .map(|x| x as f32)
                    )
                    .is_err()
            );
        }
    }

    #[test]
    fn draft_rejects_open_split_and_non_quad_fans() {
        let (_, mut f) = fan(3);
        f[0][1] = 99;
        assert!(!closed_fan(&f, 0, 3));
        let (_, mut f) = fan(3);
        f[1].remove(2);
        assert!(!closed_fan(&f, 0, 3));
        let (_, mut f) = fan(3);
        let (_, g) = fan(3);
        f.extend(g.into_iter().map(|face| {
            face.into_iter()
                .map(|x| if x == 0 { 0 } else { x + 10 })
                .collect::<Vec<_>>()
        }));
        assert!(!closed_fan(&f, 0, 6));
    }

    #[test]
    fn draft_does_not_move_a_crease_or_fold_a_quad() {
        for (target, protected) in [
            (DVec3::X * 0.05, BTreeSet::from([0])),
            (DVec3::X, BTreeSet::new()),
        ] {
            let (mut p, f) = fan(3);
            let patch = Patch {
                v: 0,
                degree: 3,
                patch: BTreeSet::from([0]),
            };
            assert!(bind_poles(&[patch], protected, &[target], &[2.], &mut p, &f).is_err());
            assert_eq!(p[0], DVec3::ZERO);
        }
    }

    #[test]
    fn draft_cancellation_cannot_skip_a_nearer_pole() {
        for n in [3, 5] {
            let (mut p, mut f) = fan(n);
            let (other, faces) = fan(4);
            let start = p.len() as u32;
            p.extend(other.into_iter().map(|x| x + DVec3::X));
            f.extend(
                faces
                    .into_iter()
                    .map(|face| face.into_iter().map(|x| x + start).collect::<Vec<_>>()),
            );
            let patch = Patch {
                v: 0,
                degree: 4,
                patch: BTreeSet::from([0, start]),
            };
            assert!(
                bind_poles(&[patch], BTreeSet::new(), &[DVec3::ZERO], &[2.], &mut p, &f).is_err()
            );
        }
    }

    #[test]
    fn sharp_edges_find_a_bent_edge_and_skip_the_flat() {
        // Two triangles share edge 0–2; triangle 2 is folded up, so the
        // shared edge bends about 55°, past a 45° Feature Angle.
        let v = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(0.0, 1.0, 1.0),
        ];
        let faces = [[0u32, 1, 2], [0, 2, 3]];
        let s = sharp_edges(&v, &faces, 45.0);
        // The shared edge's two half-edges: f0 i=2 (2→0) and f1 i=0 (0→2).
        assert!(s[2] && s[3]);
        // Only those two; the border edges are not creases.
        assert_eq!(s.iter().filter(|&&x| x).count(), 2);
        // Feature Angle 0 holds none.
        assert!(sharp_edges(&v, &faces, 0.0).iter().all(|&x| !x));
    }

    /// Edges used other than twice, and points off the sphere.
    fn check(q: &Quads, radius: f64) -> (usize, f64, f64) {
        let mut uses: BTreeMap<(u32, u32), u32> = BTreeMap::new();
        for f in &q.faces {
            for j in 0..4 {
                let (a, b) = (f[j], f[(j + 1) % 4]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let bad = uses.values().filter(|&&u| u != 2).count();
        let off: Vec<f64> = q.o.iter().map(|p| (p.length() - radius).abs()).collect();
        let worst = off.iter().copied().fold(0.0, f64::max);
        let mean = off.iter().sum::<f64>() / off.len().max(1) as f64;
        (bad, mean, worst)
    }

    #[test]
    fn a_sphere_comes_out_closed_quads() {
        for (variant, depth, size, sat) in
            [(0, 3, 3.0, false), (1, 4, 1.2, false), (1, 4, 1.2, true)]
        {
            let mut g = sphere_grid(variant, depth, size);
            let (flow, flip) = g.index_map(sat).expect("the grid");
            let t = std::time::Instant::now();
            let q = extract(&mut g, &[]).expect("quads");
            let (bad, mean, worst) = check(&q, 10.0);
            eprintln!(
                "sphere {depth}/{size} sat {sat}: {} quads, {} points, {bad} edges not twice, off mean {mean:.4} worst {worst:.4}, {:?}; {flow:?} {flip:?}",
                q.faces.len(),
                q.o.len(),
                t.elapsed()
            );
            assert!(q.faces.len() > 20);
            assert!(worst < 0.25 * size, "{worst}");
        }
    }
}
