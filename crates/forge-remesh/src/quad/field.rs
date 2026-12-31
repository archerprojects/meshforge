//! # Quad fields
//!
//! MeshForge — quad remesh fields | v1.0.0 | Thursday 31 December 2026
//!
//! Instant Meshes' 4-RoSy orientation and 4-PoSy position fields (Jakob,
//! Panozzo, Tarini and Sorkine-Hornung, "Instant Field-Aligned Meshes",
//! SIGGRAPH Asia 2015), solved coarse to fine over a hierarchy built by
//! pairing neighbours, with a size per point. Held directions and positions
//! (a remeshed area's border) are Instant Meshes' `CQ`/`CO` constraints.
//! The starting directions come from the Variant, so the same Variant gives
//! the same field.
//!
//! **Symmetry planes** (M15 feature 3, 0.0.115): each point may be pinned to
//! one or more axis planes through the origin ([`Level::plane`]) — the
//! position field biases onto them before the lattice snap, so a lattice line
//! settles on the plane and no quad straddles it. A point on two planes is
//! pinned to their line of intersection; this is empty for every point unless
//! Symmetry is on.

use forge_geom::DVec3;

/// One level of the hierarchy.
pub(crate) struct Level {
    pub v: Vec<DVec3>,
    pub n: Vec<DVec3>,
    pub area: Vec<f64>,
    pub s: Vec<f64>,
    pub adj: Vec<Vec<u32>>,
    /// This level's point → its point one level coarser.
    pub parent: Vec<u32>,
    /// A held direction (zero for none).
    pub cq: Vec<DVec3>,
    /// A held position, on the line through it along `cq` (`None`: free).
    pub co: Vec<Option<DVec3>>,
    /// Symmetry: per axis (x, y, z), whether this point is pinned to that axis
    /// plane through the origin (its coordinate held at 0). `[false; 3]` for
    /// every point unless Symmetry is on.
    pub plane: Vec<[bool; 3]>,
}

fn hash(i: u64) -> f64 {
    let mut x = i.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0xD1B5_4A32_D192_ED03;
    x ^= x >> 31;
    x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= x >> 27;
    (x >> 11) as f64 / (1u64 << 53) as f64
}

/// The coarser level, pairing each point with its most alike neighbour;
/// `None` when it would hardly shrink.
fn coarsen(l: &mut Level) -> Option<Level> {
    let n = l.v.len();
    let mut edges: Vec<(f64, u32, u32)> = Vec::new();
    for i in 0..n {
        for &j in &l.adj[i] {
            if (i as u32) < j {
                let j = j as usize;
                let ratio = l.area[i].min(l.area[j]) / l.area[i].max(l.area[j]).max(1e-30);
                edges.push((l.n[i].dot(l.n[j]) * ratio, i as u32, j as u32));
            }
        }
    }
    edges.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
    let mut partner = vec![u32::MAX; n];
    for &(_, i, j) in &edges {
        if partner[i as usize] == u32::MAX && partner[j as usize] == u32::MAX {
            partner[i as usize] = j;
            partner[j as usize] = i;
        }
    }
    // An unpaired point joins its best neighbour's group.
    let mut joiners: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut joins = vec![false; n];
    for i in 0..n {
        if partner[i] != u32::MAX {
            continue;
        }
        let best = l.adj[i]
            .iter()
            .filter(|&&j| partner[j as usize] != u32::MAX)
            .max_by(|&&a, &&b| {
                l.n[i]
                    .dot(l.n[a as usize])
                    .total_cmp(&l.n[i].dot(l.n[b as usize]))
            });
        if let Some(&j) = best {
            joiners[j as usize].push(i);
            joins[i] = true;
        }
    }
    let mut parent = vec![u32::MAX; n];
    let mut c = Level {
        v: Vec::new(),
        n: Vec::new(),
        area: Vec::new(),
        s: Vec::new(),
        adj: Vec::new(),
        parent: Vec::new(),
        cq: Vec::new(),
        co: Vec::new(),
        plane: Vec::new(),
    };
    for i in 0..n {
        if parent[i] != u32::MAX || joins[i] {
            continue;
        }
        let id = c.v.len() as u32;
        let mut members = vec![i];
        if partner[i] != u32::MAX {
            members.push(partner[i] as usize);
        }
        let extra: Vec<usize> = members
            .iter()
            .flat_map(|&m| joiners[m].iter().copied())
            .collect();
        members.extend(extra);
        let a: f64 = members.iter().map(|&m| l.area[m]).sum::<f64>().max(1e-30);
        c.v.push(members.iter().map(|&m| l.v[m] * l.area[m]).sum::<DVec3>() / a);
        c.n.push(
            members
                .iter()
                .map(|&m| l.n[m] * l.area[m])
                .sum::<DVec3>()
                .try_normalize()
                .unwrap_or(l.n[i]),
        );
        c.area.push(a);
        c.s.push(members.iter().map(|&m| l.s[m] * l.area[m]).sum::<f64>() / a);
        // Held values, as Instant Meshes' propagateConstraints.
        let (mut cq, mut held) = (DVec3::ZERO, false);
        let (mut co, mut k) = (DVec3::ZERO, 0.0);
        for &m in &members {
            if l.cq[m] != DVec3::ZERO {
                cq = if held {
                    let (x, y) = compat_orient(cq, c.n[id as usize], l.cq[m], c.n[id as usize]);
                    x + y
                } else {
                    l.cq[m]
                };
                held = true;
            }
            if let Some(p) = l.co[m] {
                co += p;
                k += 1.0;
            }
        }
        let nn = c.n[id as usize];
        c.cq.push((cq - nn * nn.dot(cq)).normalize_or_zero());
        c.co.push((k > 0.0).then(|| {
            let p = co / k;
            p - nn * nn.dot(p - c.v[id as usize])
        }));
        // A coarse point carries every plane any member is pinned to.
        let mut con = [false; 3];
        for &m in &members {
            for (a, c) in con.iter_mut().enumerate() {
                *c |= l.plane[m][a];
            }
        }
        c.plane.push(con);
        for &m in &members {
            parent[m] = id;
        }
    }
    if c.v.len() as f64 > 0.98 * n as f64 {
        return None;
    }
    c.adj = vec![Vec::new(); c.v.len()];
    for i in 0..n {
        let p = parent[i];
        for &j in &l.adj[i] {
            let q = parent[j as usize];
            if p != q {
                c.adj[p as usize].push(q);
            }
        }
    }
    for a in &mut c.adj {
        a.sort_unstable();
        a.dedup();
    }
    l.parent = parent;
    Some(c)
}

/// Instant Meshes' `compat_orientation_extrinsic_4`.
pub(crate) fn compat_orient(q0: DVec3, n0: DVec3, q1: DVec3, n1: DVec3) -> (DVec3, DVec3) {
    let a = [q0, n0.cross(q0)];
    let b = [q1, n1.cross(q1)];
    let (mut best, mut bi, mut bj) = (f64::NEG_INFINITY, 0, 0);
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            let s = x.dot(*y).abs();
            if s > best {
                (best, bi, bj) = (s, i, j);
            }
        }
    }
    let dp = a[bi].dot(b[bj]);
    (a[bi], b[bj] * dp.signum())
}

/// Instant Meshes' `middle_point`.
pub(crate) fn middle_point(p0: DVec3, n0: DVec3, p1: DVec3, n1: DVec3) -> DVec3 {
    let (n0p0, n0p1, n1p0, n1p1, n0n1) =
        (n0.dot(p0), n0.dot(p1), n1.dot(p0), n1.dot(p1), n0.dot(n1));
    let denom = 1.0 / (1.0 - n0n1 * n0n1 + 1e-4);
    let l0 = 2.0 * (n0p1 - n0p0 - n0n1 * (n1p0 - n1p1)) * denom;
    let l1 = 2.0 * (n1p0 - n1p1 - n0n1 * (n0p1 - n0p0)) * denom;
    0.5 * (p0 + p1) - 0.25 * (n0 * l0 + n1 * l1)
}

fn lattice(o: DVec3, q: DVec3, n: DVec3, p: DVec3, s: f64, f: fn(f64) -> f64) -> DVec3 {
    let t = n.cross(q);
    let d = p - o;
    o + q * f(q.dot(d) / s) * s + t * f(t.dot(d) / s) * s
}

#[allow(clippy::too_many_arguments)]
fn compat_pos(
    p0: DVec3,
    n0: DVec3,
    q0: DVec3,
    o0: DVec3,
    s0: f64,
    p1: DVec3,
    n1: DVec3,
    q1: DVec3,
    o1: DVec3,
    s1: f64,
) -> (DVec3, DVec3) {
    let (t0, t1) = (n0.cross(q0), n1.cross(q1));
    let m = middle_point(p0, n0, p1, n1);
    let (a0, b0) = (
        lattice(o0, q0, n0, m, s0, f64::floor),
        lattice(o1, q1, n1, m, s1, f64::floor),
    );
    let mut best = (f64::INFINITY, a0, b0);
    for i in 0..4 {
        let a = a0 + (q0 * (i & 1) as f64 + t0 * ((i & 2) >> 1) as f64) * s0;
        for j in 0..4 {
            let b = b0 + (q1 * (j & 1) as f64 + t1 * ((j & 2) >> 1) as f64) * s1;
            let c = (a - b).length_squared();
            if c < best.0 {
                best = (c, a, b);
            }
        }
    }
    (best.1, best.2)
}

/// A level with fewer points than this is smoothed in index order (plain
/// Gauss-Seidel, as before threads), so smaller meshes keep their exact result
/// and their quality. Only scan-scale levels are smoothed phase by phase
/// across threads, which trades a little convergence per sweep for the
/// parallelism; that phased result still repeats exactly.
const PAR_MIN: usize = 200_000;

/// A deterministic greedy colouring of the adjacency graph: each point takes
/// the lowest colour none of its already-coloured neighbours use, so no two
/// points in a phase are adjacent and a phase can be updated all at once.
fn build_phases(adj: &[Vec<u32>]) -> Vec<Vec<u32>> {
    let mut colour = vec![u32::MAX; adj.len()];
    let mut phases: Vec<Vec<u32>> = Vec::new();
    for i in 0..adj.len() {
        let mut c = 0u32;
        while adj[i].iter().any(|&j| colour[j as usize] == c) {
            c += 1;
        }
        colour[i] = c;
        if c as usize == phases.len() {
            phases.push(Vec::new());
        }
        phases[c as usize].push(i as u32);
    }
    phases
}

/// Each point of `phase` set to `f(point)`, over several threads when the
/// phase is large. The points share no edge, so `f` reads only points outside
/// the phase: the result is the same however the work is split, and so repeats
/// exactly (§2 item 24). Returns the new values to write back.
fn update_phase(phase: &[u32], f: impl Fn(usize) -> DVec3 + Sync) -> Vec<(u32, DVec3)> {
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(phase.len().max(1));
    if threads <= 1 || phase.len() < 1024 {
        return phase.iter().map(|&i| (i, f(i as usize))).collect();
    }
    let chunk = phase.len().div_ceil(threads);
    std::thread::scope(|sc| {
        phase
            .chunks(chunk)
            .map(|ch| {
                let f = &f;
                sc.spawn(move || ch.iter().map(|&i| (i, f(i as usize))).collect::<Vec<_>>())
            })
            .collect::<Vec<_>>()
            .into_iter()
            .flat_map(|h| h.join().expect("field thread"))
            .collect()
    })
}

/// One point's orientation, averaged over its neighbours.
fn orient_update(l: &Level, q: &[DVec3], i: usize) -> DVec3 {
    orient_step(
        q[i],
        l.n[i],
        l.cq[i],
        l.adj[i].iter().map(|&j| (q[j as usize], l.n[j as usize])),
    )
}

// Identical four-way compatibility and hard constraints for the draft and solver.
fn orient_step(
    initial: DVec3,
    ni: DVec3,
    held: DVec3,
    neighbours: impl Iterator<Item = (DVec3, DVec3)>,
) -> DVec3 {
    let mut sum = initial;
    let mut w = 0.0;
    for (other, normal) in neighbours {
        let (a, b) = compat_orient(sum, ni, other, normal);
        sum = a * w + b;
        sum -= ni * ni.dot(sum);
        w += 1.0;
        sum = sum.try_normalize().unwrap_or(sum);
    }
    if held != DVec3::ZERO {
        sum = compat_orient(sum, ni, held, ni).1;
        sum = (sum - ni * ni.dot(sum)).try_normalize().unwrap_or(sum);
    }
    sum
}

fn blend_guide(x: &mut DVec3, n: DVec3, guide: DVec3) {
    if let Some(dir) = guide.try_normalize() {
        let (a, b) = compat_orient(*x, n, dir, n);
        *x = tangent_of(a.lerp(b, guide.length().min(1.)), n);
    }
}

/// Preview the orientation on the triangle adjacency graph, without solving
/// positions. Missing neighbours use u32::MAX. Guide lengths encode influence.
/// Blend after relaxation so guidance cannot diffuse beyond its reach.
pub fn preview_directions(
    normals: &[DVec3],
    adjacent: &[[u32; 3]],
    held: &[DVec3],
    guides: &[DVec3],
) -> Vec<DVec3> {
    let mut q: Vec<_> = normals
        .iter()
        .map(|&n| {
            if n == DVec3::ZERO {
                DVec3::ZERO
            } else {
                n.any_orthonormal_vector()
            }
        })
        .collect();
    let mut next = q.clone();
    for _ in 0..10 {
        for (i, &n) in normals.iter().enumerate() {
            if n == DVec3::ZERO {
                continue;
            }
            if held[i] != DVec3::ZERO {
                next[i] = held[i];
                continue;
            }
            let neighbours = adjacent[i].iter().filter_map(|&j| {
                let j = j as usize;
                (j < q.len() && normals[j] != DVec3::ZERO).then(|| (q[j], normals[j]))
            });
            next[i] = tangent_of(orient_step(q[i], n, DVec3::ZERO, neighbours), n);
        }
        std::mem::swap(&mut q, &mut next);
    }
    for (i, x) in q.iter_mut().enumerate() {
        if held[i] != DVec3::ZERO || normals[i] == DVec3::ZERO {
            continue;
        }
        blend_guide(x, normals[i], guides[i]);
    }
    q
}

/// Move a simple field singularity by changing the quarter-turn matching
/// across each directed edge of a vertex path. Rotations telescope around
/// each fan, leaving a net index change only at the two endpoints.
/// Project the local angle differences into their new matching intervals.
/// Held triangles cannot rotate. On failure the input remains untouched.
pub fn relocate_pole(
    q: &mut [DVec3],
    normals: &[DVec3],
    adjacent: &[[u32; 3]],
    held: &[DVec3],
    route: &[(u32, u32)],
    positive: bool,
    transport: impl Fn(DVec3, DVec3, DVec3) -> DVec3,
) -> bool {
    use std::{
        collections::{BTreeSet, HashMap},
        f64::consts::{FRAC_PI_2, FRAC_PI_4},
    };
    if route.is_empty() {
        return false;
    }
    let mut shifts = HashMap::new();
    let change = if positive { -FRAC_PI_2 } else { FRAC_PI_2 };
    let mut active = BTreeSet::new();
    for &(i, j) in route {
        if !adjacent.get(i as usize).is_some_and(|a| a.contains(&j)) || j as usize >= q.len() {
            return false;
        }
        shifts.insert((i, j), change);
        shifts.insert((j, i), -change);
        active.extend([i, j]);
    }
    let mut angles = vec![0_f64; q.len()];
    let mut constraints = HashMap::new();
    let limit = FRAC_PI_4 - 1e-4;
    for _ in 0..256 {
        let mut next = BTreeSet::new();
        for &a in &active {
            let i = a as usize;
            for &b in &adjacent[i] {
                if b == u32::MAX {
                    continue;
                }
                let j = b as usize;
                if normals[j] == DVec3::ZERO {
                    continue;
                }
                let initial = *constraints.entry((a, b)).or_insert_with(|| {
                    let x = transport(q[i], normals[i], normals[j]);
                    let theta = normals[j].dot(x.cross(q[j])).atan2(x.dot(q[j]));
                    theta - FRAC_PI_2 * (theta / FRAC_PI_2).round()
                        + shifts.get(&(a, b)).copied().unwrap_or_default()
                });
                let d = initial + angles[j] - angles[i];
                let excess = d - d.clamp(-limit, limit);
                if excess.abs() < 1e-8 {
                    continue;
                }
                let free_i = held[i] == DVec3::ZERO;
                let free_j = held[j] == DVec3::ZERO;
                let free = u8::from(free_i) + u8::from(free_j);
                if free == 0 {
                    return false;
                }
                let correction = excess / f64::from(free);
                if free_i {
                    angles[i] += correction;
                    next.insert(a);
                }
                if free_j {
                    angles[j] -= correction;
                    next.insert(b);
                }
            }
        }
        if next.is_empty() {
            for ((x, &n), angle) in q.iter_mut().zip(normals).zip(angles) {
                if angle != 0. {
                    let (sin, cos) = angle.sin_cos();
                    *x = (*x * cos + n.cross(*x) * sin).normalize_or_zero();
                }
            }
            return true;
        }
        active = next;
    }
    false
}

fn smooth_orient(l: &Level, phases: &[Vec<u32>], q: &mut [DVec3], iters: usize) {
    for _ in 0..iters {
        if l.v.len() < PAR_MIN {
            // Index-order Gauss-Seidel: best convergence per sweep, exact result.
            for i in 0..l.v.len() {
                let v = orient_update(l, q, i);
                q[i] = v;
            }
        } else {
            for phase in phases {
                let q_ro: &[DVec3] = q;
                let new = update_phase(phase, |i| orient_update(l, q_ro, i));
                for (i, v) in new {
                    q[i as usize] = v;
                }
            }
        }
    }
}

/// One point's position, averaged over its neighbours and snapped to the
/// lattice.
fn pos_update(l: &Level, q: &[DVec3], o: &[DVec3], i: usize) -> DVec3 {
    let (ni, vi, qi, si) = (l.n[i], l.v[i], q[i], l.s[i]);
    let mut sum = o[i];
    let mut w = 0.0;
    for &j in &l.adj[i] {
        let j = j as usize;
        let (a, b) = compat_pos(vi, ni, qi, sum, si, l.v[j], l.n[j], q[j], o[j], l.s[j]);
        sum = (a * w + b) / (w + 1.0);
        w += 1.0;
        sum -= ni * ni.dot(sum - vi);
    }
    if let Some(co) = l.co[i] {
        let mut d = co - sum;
        d -= l.cq[i] * l.cq[i].dot(d);
        sum += d;
        sum -= ni * ni.dot(sum - vi);
    }
    // Symmetry: bias onto each pinned axis plane before the lattice snap, so a
    // lattice line settles on the plane (and no quad straddles it).
    let con = l.plane[i];
    if con != [false; 3] {
        let mut s = sum.to_array();
        for (a, &on) in con.iter().enumerate() {
            if on {
                s[a] = 0.0;
            }
        }
        sum = DVec3::from_array(s);
    }
    lattice(sum, qi, ni, vi, si, f64::round)
}

fn smooth_pos(l: &Level, phases: &[Vec<u32>], q: &[DVec3], o: &mut [DVec3], iters: usize) {
    for _ in 0..iters {
        if l.v.len() < PAR_MIN {
            for i in 0..l.v.len() {
                let v = pos_update(l, q, o, i);
                o[i] = v;
            }
        } else {
            for phase in phases {
                let o_ro: &[DVec3] = o;
                let new = update_phase(phase, |i| pos_update(l, q, o_ro, i));
                for (i, v) in new {
                    o[i as usize] = v;
                }
            }
        }
    }
}

fn tangent_of(p: DVec3, n: DVec3) -> DVec3 {
    (p - n * n.dot(p))
        .try_normalize()
        .unwrap_or_else(|| n.any_orthonormal_vector())
}

/// Transfer the signed, edited triangle field to a subdivided vertex
/// field. Average in quadrupled angle space so swapping the two axes
/// or reversing the tangent leaves the cross unchanged. A balanced fan
/// at a singularity is left free for the orientation solve.
pub(super) fn transfer_constraints(
    level: &mut Level,
    tris: &[[u32; 3]],
    parents: &[u32],
    directions: &[DVec3],
    creases: &std::collections::HashSet<(u32, u32)>,
    soft: bool,
) -> Vec<DVec3> {
    let mut sums = vec![DVec3::ZERO; level.v.len()];
    for (tri, &parent) in tris.iter().zip(parents) {
        let q = directions[parent as usize];
        let weight = if soft { q.length().min(1.) } else { 1. };
        let [a, b, c] = tri.map(|v| level.v[v as usize]);
        let area = (b - a).cross(c - a).length();
        for &v in tri {
            let i = v as usize;
            let n = level.n[i];
            let x = n.any_orthonormal_vector();
            let u = q.dot(x);
            let w = q.dot(n.cross(x));
            let norm = u * u + w * w;
            if soft {
                sums[i].z += area;
            }
            if norm <= 1e-16 {
                continue;
            }
            let cos = (u * u - w * w) / norm;
            let sin = 2. * u * w / norm;
            sums[i] += DVec3::new(
                cos * cos - sin * sin,
                2. * cos * sin,
                if soft { 0. } else { 1. },
            ) * (area * weight);
        }
    }
    let mut influence = if soft {
        vec![DVec3::ZERO; level.v.len()]
    } else {
        Vec::new()
    };
    for (i, sum) in sums.into_iter().enumerate() {
        if level.cq[i] != DVec3::ZERO || sum.x.hypot(sum.y) <= 1e-8 * sum.z {
            continue;
        }
        let n = level.n[i];
        let x = n.any_orthonormal_vector();
        let (sin, cos) = (0.25 * sum.y.atan2(sum.x)).sin_cos();
        let axis = x * cos + n.cross(x) * sin;
        if soft {
            // Conflicting crosses cancel. Include unpainted incident area in
            // the denominator to retain falloff at the edge of path reach.
            influence[i] = axis * (sum.x.hypot(sum.y) / sum.z).min(1.);
        } else {
            level.cq[i] = axis;
        }
    }
    // Constrain both orientation and position on split feature segments.
    // Stable ordering resolves corners shared by multiple feature lines.
    let mut edges: Vec<_> = creases.iter().copied().collect();
    edges.sort_unstable();
    for (a, b) in edges {
        let d = level.v[b as usize] - level.v[a as usize];
        for i in [a as usize, b as usize] {
            level.cq[i] = tangent_of(d, level.n[i]);
            level.co[i] = Some(level.v[i]);
        }
    }
    if soft && !creases.is_empty() {
        // Protect a strip one target cell wide on either side of a crease.
        // Walk surface edges so a nearby disconnected sheet is unaffected.
        use std::cmp::Reverse;
        let mut distance = vec![f64::INFINITY; level.v.len()];
        let mut queue = std::collections::BinaryHeap::new();
        for &(a, b) in creases {
            for v in [a as usize, b as usize] {
                if distance[v] > 0. {
                    distance[v] = 0.;
                    queue.push(Reverse((0u64, v)));
                }
            }
        }
        while let Some(Reverse((bits, i))) = queue.pop() {
            let d = f64::from_bits(bits);
            if d > distance[i] {
                continue;
            }
            influence[i] = DVec3::ZERO;
            for &j in &level.adj[i] {
                let j = j as usize;
                let step = 2. * level.v[i].distance(level.v[j]) / (level.s[i] + level.s[j]);
                let next = d + step;
                if next < 1. && next < distance[j] {
                    distance[j] = next;
                    queue.push(Reverse((next.to_bits(), j)));
                }
            }
        }
    }
    influence
}

/// Solves both fields on `top` (the finest level), returning its
/// orientation and position per point.
pub(crate) fn solve(top: Level, variant: u64) -> (Vec<DVec3>, Vec<DVec3>) {
    solve_guided(top, variant, &[])
}

pub(super) fn solve_guided(
    top: Level,
    variant: u64,
    influence: &[DVec3],
) -> (Vec<DVec3>, Vec<DVec3>) {
    let mut levels = vec![top];
    while levels.last().is_some_and(|l| l.v.len() > 200) {
        match coarsen(levels.last_mut().expect("a level")) {
            Some(c) => levels.push(c),
            None => break,
        }
    }
    let top = levels.len() - 1;
    // A colouring per level, so each level's smoothing runs across threads
    // (§6.2 item 77); the colouring is fixed, so the field still repeats.
    let phases: Vec<Vec<Vec<u32>>> = levels.iter().map(|l| build_phases(&l.adj)).collect();
    let seed = variant.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    let mut q: Vec<DVec3> = (0..levels[top].v.len())
        .map(|i| {
            let nn = levels[top].n[i];
            let x = nn.any_orthonormal_vector();
            let ang = hash(i as u64 ^ seed) * std::f64::consts::TAU;
            x * ang.cos() + nn.cross(x) * ang.sin()
        })
        .collect();
    // Orientation at every level, kept for the position solve.
    let mut qk: Vec<Vec<DVec3>> = vec![Vec::new(); levels.len()];
    for k in (0..=top).rev() {
        if k < top {
            let l = &levels[k];
            q = (0..l.v.len())
                .map(|i| tangent_of(q[l.parent[i] as usize], l.n[i]))
                .collect();
        }
        smooth_orient(&levels[k], &phases[k], &mut q, if k == 0 { 10 } else { 20 });
        // Relax *only* the supported fine vertices. This keeps neighbouring
        // crosses consistent without spreading influence beyond path reach.
        if k == 0 && !influence.is_empty() {
            let level = &levels[0];
            let free: Vec<_> = influence
                .iter()
                .enumerate()
                .filter_map(|(i, &v)| {
                    (v != DVec3::ZERO
                        && level.cq[i] == DVec3::ZERO
                        && level.co[i].is_none()
                        && !level.plane[i].contains(&true))
                    .then_some(i)
                })
                .collect();
            let mut next = vec![DVec3::ZERO; free.len()];
            for _ in 0..5 {
                for (&i, v) in free.iter().zip(&mut next) {
                    *v = orient_update(level, &q, i);
                    blend_guide(v, level.n[i], influence[i]);
                }
                for (&i, &v) in free.iter().zip(&next) {
                    q[i] = v;
                }
            }
        }
        qk[k] = q.clone();
    }
    let mut o: Vec<DVec3> = levels[top].v.clone();
    for k in (0..=top).rev() {
        if k < top {
            let l = &levels[k];
            o = (0..l.v.len())
                .map(|i| {
                    let p = o[l.parent[i] as usize];
                    p - l.n[i] * l.n[i].dot(p - l.v[i])
                })
                .collect();
        }
        smooth_pos(
            &levels[k],
            &phases[k],
            &qk[k],
            &mut o,
            if k == 0 { 10 } else { 20 },
        );
    }
    (std::mem::take(&mut qk[0]), o)
}

#[cfg(test)]
mod preview_tests {
    use super::*;
    #[test]
    fn preview_crease_overrides_guide_and_preserves_automatic_outside_reach() {
        let n = [DVec3::Z; 3];
        let adj = [
            [1, u32::MAX, u32::MAX],
            [0, 2, u32::MAX],
            [1, u32::MAX, u32::MAX],
        ];
        let hard = [DVec3::X, DVec3::ZERO, DVec3::ZERO];
        let diag = (DVec3::X + DVec3::Y).normalize();
        let baseline = preview_directions(&n, &adj, &hard, &[DVec3::ZERO; 3]);
        let q = preview_directions(&n, &adj, &hard, &[diag, diag, DVec3::ZERO]);
        assert_eq!(q[0], DVec3::X);
        assert!(
            q[1].dot(diag)
                .abs()
                .max(q[1].dot(DVec3::Z.cross(diag)).abs())
                > 0.99999
        );
        assert_eq!(q[2], baseline[2]);
    }
}
