//! MeshForge — refining and fairing a hole's patch | v1.0.0 | Thursday 31 December 2026
//!
//! Faired fill (production notes §2 item 21, §4.6), after P. Liepa,
//! "Filling Holes in Meshes" (Symposium on Geometry Processing 2003): the
//! flat patch over a hole's ring ([`crate::fill`]) is refined, then faired.
//!
//! * **Refine:** each ring point's size is the mean length of its edges in
//!   the mesh. A patch triangle is split at its centre, which takes the
//!   mean size of its corners, while √2 times the centre's distance from
//!   every corner is more than both the centre's size and that corner's.
//!   After each round the patch's inner edges are turned where the two
//!   angles across them sum to more than half a turn (Delaunay), never onto
//!   an edge the patch or the mesh already has. So the patch's edges come
//!   to match the mesh round it.
//! * **Fair:** the new points move so the patch carries on the surface:
//!   the bi-Laplacian of every new point is zero (uniform weights), the ring
//!   and the mesh beyond it held where they are. Solved for x, y and z by
//!   conjugate gradients on the normal equations, in `f64`; no point of the
//!   mesh moves.
//!
//! The patch is small (one hole), so its edges are kept in a map; the mesh
//! itself is never mapped per element (§2 item 9).

use forge_geom::DVec3;
use std::collections::HashMap;

/// Liepa's density factor.
const ALPHA: f64 = std::f64::consts::SQRT_2;
/// Most points a patch gains.
pub const MAX_POINTS: usize = 20_000;
/// Most rounds of splitting.
const MAX_ROUNDS: usize = 64;

/// A hole's refined and faired patch: its new points, and its triangles by
/// index (ring points first, then the new points).
pub struct Patch {
    /// The new points, after fairing.
    pub points: Vec<DVec3>,
    /// The triangles, wound as the ring's fill.
    pub triangles: Vec<[usize; 3]>,
}

/// Refines and fairs the flat fill `triangles` of a ring whose points are
/// `ring`. `size[i]` is ring point `i`'s mean edge length in the mesh;
/// `beyond[i]` are its neighbours in the mesh outside the ring, as
/// positions (for fairing); `exists(i, k)` says the mesh already has an
/// edge between ring points `i` and `k`.
pub fn refine_and_fair(
    ring: &[DVec3],
    size: &[f64],
    beyond: &[Vec<DVec3>],
    triangles: Vec<[usize; 3]>,
    exists: impl Fn(usize, usize) -> bool,
) -> Patch {
    let n = ring.len();
    let mut p: Vec<DVec3> = ring.to_vec();
    let mut sigma: Vec<f64> = size.to_vec();
    let mut tris = triangles;
    let mut edges: HashMap<(usize, usize), usize> = HashMap::new();
    let index = |tris: &[[usize; 3]], edges: &mut HashMap<(usize, usize), usize>| {
        edges.clear();
        for (t, c) in tris.iter().enumerate() {
            for k in 0..3 {
                edges.insert((c[k], c[(k + 1) % 3]), t);
            }
        }
    };
    index(&tris, &mut edges);

    for _ in 0..MAX_ROUNDS {
        let mut split = false;
        for t in 0..tris.len() {
            if p.len() - n >= MAX_POINTS {
                break;
            }
            let [a, b, c] = tris[t];
            let centre = (p[a] + p[b] + p[c]) / 3.0;
            let s = (sigma[a] + sigma[b] + sigma[c]) / 3.0;
            let dense = [a, b, c].iter().all(|&m| {
                let d = ALPHA * (centre - p[m]).length();
                d > s && d > sigma[m]
            });
            if !dense {
                continue;
            }
            let v = p.len();
            p.push(centre);
            sigma.push(s);
            tris[t] = [a, b, v];
            tris.push([b, c, v]);
            tris.push([c, a, v]);
            let (t1, t2) = (tris.len() - 2, tris.len() - 1);
            for (e, tt) in [((a, b), t), ((b, v), t), ((v, a), t)] {
                edges.insert(e, tt);
            }
            for (e, tt) in [((b, c), t1), ((c, v), t1), ((v, b), t1)] {
                edges.insert(e, tt);
            }
            for (e, tt) in [((c, a), t2), ((a, v), t2), ((v, c), t2)] {
                edges.insert(e, tt);
            }
            for (x, y) in [(a, b), (b, c), (c, a)] {
                turn(&p, &mut tris, &mut edges, x, y, n, &exists);
            }
            split = true;
        }
        if !split {
            break;
        }
        // Relax every inner edge until none turns.
        for _ in 0..100 {
            let inner: Vec<(usize, usize)> = edges.keys().filter(|e| e.0 < e.1).copied().collect();
            let mut any = false;
            for (x, y) in inner {
                any |= turn(&p, &mut tris, &mut edges, x, y, n, &exists);
            }
            if !any {
                break;
            }
        }
        index(&tris, &mut edges);
    }

    let points = fair(&p, n, beyond, &tris);
    Patch {
        points,
        triangles: tris,
    }
}

/// Turns the patch edge between `x` and `y` to the other diagonal when the
/// two angles across it sum to more than half a turn. Returns whether it
/// turned.
fn turn(
    p: &[DVec3],
    tris: &mut [[usize; 3]],
    edges: &mut HashMap<(usize, usize), usize>,
    x: usize,
    y: usize,
    n: usize,
    exists: &impl Fn(usize, usize) -> bool,
) -> bool {
    let (Some(&t1), Some(&t2)) = (edges.get(&(x, y)), edges.get(&(y, x))) else {
        return false;
    };
    let third = |t: usize| tris[t].iter().copied().find(|&v| v != x && v != y);
    let (Some(c), Some(d)) = (third(t1), third(t2)) else {
        return false;
    };
    if c == d || edges.contains_key(&(c, d)) || edges.contains_key(&(d, c)) {
        return false;
    }
    if c < n && d < n && exists(c, d) {
        return false;
    }
    let angle = |at: usize| {
        (p[x] - p[at])
            .normalize_or_zero()
            .dot((p[y] - p[at]).normalize_or_zero())
            .clamp(-1.0, 1.0)
            .acos()
    };
    if angle(c) + angle(d) <= std::f64::consts::PI + 1e-9 {
        return false;
    }
    // t1 runs x → y → c, t2 runs y → x → d.
    for t in [t1, t2] {
        let k = tris[t];
        for i in 0..3 {
            edges.remove(&(k[i], k[(i + 1) % 3]));
        }
    }
    tris[t1] = [c, x, d];
    tris[t2] = [d, y, c];
    for t in [t1, t2] {
        let k = tris[t];
        for i in 0..3 {
            edges.insert((k[i], k[(i + 1) % 3]), t);
        }
    }
    true
}

/// The new points (from index `n` of `p`) placed so each has zero
/// bi-Laplacian, the ring (below `n`) and its mesh neighbours `beyond`
/// held.
fn fair(p: &[DVec3], n: usize, beyond: &[Vec<DVec3>], tris: &[[usize; 3]]) -> Vec<DVec3> {
    let m = p.len() - n;
    if m == 0 {
        return Vec::new();
    }
    // Neighbours in the patch.
    let mut near: Vec<Vec<usize>> = vec![Vec::new(); p.len()];
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            near[a].push(b);
            near[b].push(a);
        }
    }
    for list in &mut near {
        list.sort_unstable();
        list.dedup();
    }
    // A Laplacian as a sum over unknowns (new points, by index − n) and a
    // known part.
    type Lap = (Vec<(usize, f64)>, DVec3);
    let laplacian = |v: usize| -> Lap {
        let mut unknown = Vec::new();
        let mut known = DVec3::ZERO;
        let count = near[v].len() + if v < n { beyond[v].len() } else { 0 };
        let w = 1.0 / count.max(1) as f64;
        for &u in &near[v] {
            if u >= n {
                unknown.push((u - n, w));
            } else {
                known += p[u] * w;
            }
        }
        if v < n {
            for q in &beyond[v] {
                known += *q * w;
            }
            known -= p[v];
        } else {
            unknown.push((v - n, -1.0));
        }
        (unknown, known)
    };
    // Row i: the mean of the neighbours' Laplacians less its own.
    let mut rows: Vec<Vec<(usize, f64)>> = Vec::with_capacity(m);
    let mut rhs: Vec<DVec3> = Vec::with_capacity(m);
    for i in 0..m {
        let v = n + i;
        let mut row: HashMap<usize, f64> = HashMap::new();
        let mut known = DVec3::ZERO;
        let w = 1.0 / near[v].len().max(1) as f64;
        for &u in &near[v] {
            let (un, kn) = laplacian(u);
            for (j, c) in un {
                *row.entry(j).or_default() += c * w;
            }
            known += kn * w;
        }
        let (un, kn) = laplacian(v);
        for (j, c) in un {
            *row.entry(j).or_default() -= c;
        }
        known -= kn;
        rows.push(row.into_iter().collect());
        rhs.push(-known);
    }
    // Conjugate gradients on the normal equations, from the refined points.
    let mut x: Vec<DVec3> = p[n..].to_vec();
    let times = |rows: &[Vec<(usize, f64)>], v: &[DVec3]| -> Vec<DVec3> {
        rows.iter()
            .map(|r| r.iter().map(|&(j, c)| v[j] * c).sum())
            .collect()
    };
    let times_t = |rows: &[Vec<(usize, f64)>], v: &[DVec3]| -> Vec<DVec3> {
        let mut out = vec![DVec3::ZERO; m];
        for (i, r) in rows.iter().enumerate() {
            for &(j, c) in r {
                out[j] += v[i] * c;
            }
        }
        out
    };
    let ax = times(&rows, &x);
    let mut res: Vec<DVec3> = rhs.iter().zip(&ax).map(|(b, a)| *b - *a).collect();
    let mut r = times_t(&rows, &res);
    let mut d = r.clone();
    let norm = |v: &[DVec3]| v.iter().fold(DVec3::ZERO, |s, q| s + *q * *q);
    let mut rr = norm(&r);
    let start = rr.max_element().max(1e-300);
    for _ in 0..(20 * m + 100) {
        if rr.max_element() <= start * 1e-24 {
            break;
        }
        let q = times(&rows, &d);
        let qq = norm(&q);
        let step = DVec3::select(qq.cmpgt(DVec3::ZERO), rr / qq, DVec3::ZERO);
        for j in 0..m {
            x[j] += d[j] * step;
        }
        for (i, qi) in q.iter().enumerate() {
            res[i] -= *qi * step;
        }
        r = times_t(&rows, &res);
        let next = norm(&r);
        let beta = DVec3::select(rr.cmpgt(DVec3::ZERO), next / rr, DVec3::ZERO);
        for j in 0..m {
            d[j] = r[j] + d[j] * beta;
        }
        rr = next;
    }
    x
}
