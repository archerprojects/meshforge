//! # Quad extraction
//!
//! MeshForge — quad remesh extraction | v1.0.0 | Thursday 31 December 2026
//!
//! Instant Meshes' mesh extraction (`extract.cpp`) and input subdivision
//! (`subdivide.cpp`), ported with a size per point. Instant Meshes' licence
//! (BSD), kept with the ported code as it requires:
//!
//! > Copyright (c) 2015 Wenzel Jakob, Daniele Panozzo, Marco Tarini,
//! > and Olga Sorkine-Hornung. All rights reserved.
//! >
//! > Redistribution and use in source and binary forms, with or without
//! > modification, are permitted provided that the following conditions are met:
//! >
//! > 1. Redistributions of source code must retain the above copyright notice, this
//! >    list of conditions and the following disclaimer.
//! >
//! > 2. Redistributions in binary form must reproduce the above copyright notice,
//! >    this list of conditions and the following disclaimer in the documentation
//! >    and/or other materials provided with the distribution.
//! >
//! > 3. Neither the name of the copyright holder nor the names of its contributors
//! >    may be used to endorse or promote products derived from this software
//! >    without specific prior written permission.
//! >
//! > THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
//! > ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
//! > WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
//! > DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
//! > FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
//! > DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
//! > SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
//! > CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
//! > OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
//! > OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//! >
//! > You are under no obligation whatsoever to provide any bug fixes, patches, or
//! > upgrades to the features, functionality or performance of the source code
//! > ("Enhancements") to anyone; however, if you choose to make your Enhancements
//! > available either publicly, or directly to the authors of this software, without
//! > imposing a separate written license agreement for such Enhancements, then you
//! > hereby grant the following license: a non-exclusive, royalty-free perpetual
//! > license to install, use, modify, prepare derivative works, incorporate into
//! > other computer software, distribute, and sublicense such enhancements or
//! > derivative works thereof, in binary and source code form.

use super::field::{compat_orient, middle_point};
use forge_geom::DVec3;
use std::collections::{BinaryHeap, HashMap, HashSet};

/// Splits edges longer than `limit(a, b)`, longest first; new points take
/// the mean size.
pub(crate) fn subdivide(
    inp: &Tris,
    size: &[f64],
    creases: &HashSet<(u32, u32)>,
    mut parents: Option<&mut Vec<u32>>,
    limit: impl Fn(f64, f64) -> f64,
) -> (Tris, Vec<f64>, usize, HashSet<(u32, u32)>) {
    let mut v = inp.v.clone();
    let mut s = size.to_vec();
    let mut tris = inp.tris.clone();
    // Creased edges carried through each split: splitting a crease (a,b) at m
    // creases its halves (a,m) and (m,b); the triangle's other edges and the
    // new interior edges are untouched. So a feature line (a group boundary)
    // stays a continuous crease at the subdivided resolution.
    let mut cr = creases.clone();
    let mut alive = vec![true; tris.len()];
    let key = |a: u32, b: u32| if a < b { (a, b) } else { (b, a) };
    let mut emap: HashMap<(u32, u32), [u32; 2]> = HashMap::with_capacity(tris.len() * 2);
    let add = |emap: &mut HashMap<(u32, u32), [u32; 2]>, k: (u32, u32), t: u32| {
        let e = emap.entry(k).or_insert([u32::MAX; 2]);
        if e[0] == u32::MAX {
            e[0] = t;
        } else if e[1] == u32::MAX {
            e[1] = t;
        }
    };
    let remove = |emap: &mut HashMap<(u32, u32), [u32; 2]>, k: (u32, u32), t: u32| {
        if let Some(e) = emap.get_mut(&k) {
            if e[0] == t {
                e[0] = e[1];
                e[1] = u32::MAX;
            } else if e[1] == t {
                e[1] = u32::MAX;
            }
            if e[0] == u32::MAX {
                emap.remove(&k);
            }
        }
    };
    for (t, tri) in tris.iter().enumerate() {
        for k in 0..3 {
            add(&mut emap, key(tri[k], tri[(k + 1) % 3]), t as u32);
        }
    }
    let mut heap: BinaryHeap<(u64, u32, u32)> = BinaryHeap::new();
    let push = |heap: &mut BinaryHeap<(u64, u32, u32)>, v: &[DVec3], s: &[f64], a: u32, b: u32| {
        let l = (v[a as usize] - v[b as usize]).length();
        if l > limit(s[a as usize], s[b as usize]) {
            heap.push((l.to_bits(), a.min(b), a.max(b)));
        }
    };
    for &(a, b) in emap.keys() {
        push(&mut heap, &v, &s, a, b);
    }
    let mut splits = 0;
    while let Some((_, a, b)) = heap.pop() {
        let Some(&ts) = emap.get(&(a, b)) else {
            continue;
        };
        let m = v.len() as u32;
        v.push(0.5 * (v[a as usize] + v[b as usize]));
        s.push(0.5 * (s[a as usize] + s[b as usize]));
        splits += 1;
        if cr.remove(&(a, b)) {
            cr.insert(key(a, m));
            cr.insert(key(m, b));
        }
        for t in ts {
            if t == u32::MAX || !alive[t as usize] {
                continue;
            }
            let tri = tris[t as usize];
            alive[t as usize] = false;
            for k in 0..3 {
                remove(&mut emap, key(tri[k], tri[(k + 1) % 3]), t);
            }
            let t1 = tri.map(|x| if x == b { m } else { x });
            let t2 = tri.map(|x| if x == a { m } else { x });
            for nt in [t1, t2] {
                let id = tris.len() as u32;
                tris.push(nt);
                // The draft field lives on original display triangles.
                if let Some(ids) = parents.as_deref_mut() {
                    ids.push(ids[t as usize]);
                }
                alive.push(true);
                for k in 0..3 {
                    let (x, y) = (nt[k], nt[(k + 1) % 3]);
                    add(&mut emap, key(x, y), id);
                    push(&mut heap, &v, &s, x, y);
                }
            }
        }
    }
    if let Some(ids) = parents {
        let mut flags = alive.iter();
        ids.retain(|_| *flags.next().expect("one parent per triangle"));
    }
    let tris = tris
        .into_iter()
        .zip(alive)
        .filter(|(_, a)| *a)
        .map(|(t, _)| t)
        .collect();
    (Tris { v, tris }, s, splits, cr)
}

#[allow(clippy::too_many_arguments)]
fn compat_index(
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
) -> ([i64; 2], [i64; 2], f64) {
    let t0 = n0.cross(q0);
    let t1 = n1.cross(q1);
    let m = middle_point(p0, n0, p1, n1);
    let fl = |o: DVec3, q: DVec3, t: DVec3, s: f64| {
        let d = m - o;
        [(q.dot(d) / s).floor() as i64, (t.dot(d) / s).floor() as i64]
    };
    let a0 = fl(o0, q0, t0, s0);
    let a1 = fl(o1, q1, t1, s1);
    let mut best = (f64::INFINITY, [0i64; 2], [0i64; 2]);
    for i in 0..4i64 {
        let ia = [(i & 1) + a0[0], ((i & 2) >> 1) + a0[1]];
        let x = o0 + (q0 * ia[0] as f64 + t0 * ia[1] as f64) * s0;
        for j in 0..4i64 {
            let ja = [(j & 1) + a1[0], ((j & 2) >> 1) + a1[1]];
            let y = o1 + (q1 * ja[0] as f64 + t1 * ja[1] as f64) * s1;
            let c = (x - y).length_squared();
            if c < best.0 {
                best = (c, ia, ja);
            }
        }
    }
    (best.1, best.2, best.0)
}

fn find(uf: &mut [u32], mut x: u32) -> u32 {
    while uf[x as usize] != x {
        uf[x as usize] = uf[uf[x as usize] as usize];
        x = uf[x as usize];
    }
    x
}

/// Triangles by point.
pub(crate) struct Tris {
    pub v: Vec<DVec3>,
    pub tris: Vec<[u32; 3]>,
}

/// Captured only for an explicit face trace. A loop can emit several
/// polygons, so retain the full range rather than assuming a 1:1 mapping.
pub(super) struct LoopOrigin {
    pub polygons: std::ops::Range<usize>,
    pub hole: bool,
    pub linked_before_snap: bool,
    pub corners: Vec<u32>,
}

pub(super) struct Trace {
    pub loops: Vec<LoopOrigin>,
    pub centres: Vec<DVec3>,
    pub links: Vec<Vec<u32>>,
    pub sizes: Vec<f64>,
    pub radii: Vec<f64>,
    pub members: Vec<u32>,
}

/// The extracted mesh.
pub(crate) struct Extracted {
    /// Parent indices from this point onward were emitted by hole filling.
    pub(super) regular: usize,
    pub(super) trace: Option<Trace>,
    pub pos: Vec<DVec3>,
    pub faces: Vec<Vec<u32>>,
    /// Per extracted point: 0 none, 1 crease, 2 corner, 3 border (for
    /// the crease and flow stages to come).
    #[allow(dead_code)]
    pub flag: Vec<u8>,
}

type Support<'a> = &'a dyn Fn(DVec3, f64) -> bool;

/// A snap may transfer an entire neighbourhood. Check both the movement
/// and every resulting link before mutating positions or adjacency.
struct SnapGuard<'a> {
    positions: &'a [DVec3],
    sizes: &'a [f64],
    neighbours: &'a [Vec<u32>],
    supported: Support<'a>,
}

impl SnapGuard<'_> {
    fn allows(&self, i: u32, j: u32, k: u32, merge: Option<u32>) -> bool {
        let at = |v: u32| self.positions[v as usize];
        let size = |v: u32| self.sizes[v as usize];
        let next = match merge {
            Some(m) => (at(i) + at(m)) * 0.5,
            None => (at(j) + at(k)) * 0.5,
        };
        // Use the same 30% radius as candidate selection. A small altitude
        // alone does not bound displacement along a long edge.
        let scale = size(i).min(size(j)).min(size(k));
        if at(i).distance(next) > 0.3 * scale || !(self.supported)(next, 0.25 * scale) {
            return false;
        }
        let check = |&v: &u32| {
            if v == i || Some(v) == merge {
                return true;
            }
            // A quarter field step is half a final quad edge.
            let tolerance = 0.25 * size(i).min(size(v));
            [0.25, 0.5, 0.75]
                .into_iter()
                .all(|t| (self.supported)(next.lerp(at(v), t), tolerance))
        };
        self.neighbours[i as usize].iter().all(check)
            && match merge {
                Some(m) => self.neighbours[m as usize].iter().all(check),
                None => check(&k),
            }
    }
}

/// SketchSmith smith-model/faces.rs loop_is_existing_face compares edge
/// sets. Here edges have no handles, so use ordered pairs of vertex IDs.
/// Equal coordinates alone cannot identify a patch on a different sheet.
fn patch_key(f: &[u32]) -> Option<[(u32, u32); 5]> {
    if !(3..=5).contains(&f.len()) {
        return None;
    }
    let mut key = [(u32::MAX, u32::MAX); 5];
    for (i, &a) in f.iter().enumerate() {
        if f[..i].contains(&a) {
            return None;
        }
        let b = f[(i + 1) % f.len()];
        key[i] = (a.min(b), a.max(b));
    }
    key[..f.len()].sort_unstable();
    Some(key)
}

/// At this point each quad stands alone. A triangle or pentagon was
/// emitted as consecutive triangles with a unique centre in slot two.
/// Recover the rim so two opposite fans compare equal even though their
/// centres have different IDs. Return the first child of each redundant
/// polygon in split_faces order, leaving the seam topology intact.
pub(super) fn duplicate_children(
    faces: &[Vec<u32>],
    mut fans: impl FnMut(usize, usize),
) -> Vec<usize> {
    let mut seen = HashSet::new();
    let mut duplicates = Vec::new();
    let mut counts = [0usize; 3];
    let mut i = 0;
    let mut child = 0;
    while i < faces.len() {
        let f = &faces[i];
        let mut rim = [0; 5];
        let mut end = i + 1;
        let corners = if f.len() == 3 {
            while end < faces.len() && faces[end].len() == 3 && faces[end][2] == f[2] {
                end += 1;
            }
            let fan = &faces[i..end];
            if matches!(fan.len(), 3 | 5)
                && fan
                    .iter()
                    .enumerate()
                    .all(|(j, t)| t[1] == fan[(j + 1) % fan.len()][0])
            {
                for (v, t) in rim.iter_mut().zip(fan) {
                    *v = t[0];
                }
                &rim[..fan.len()]
            } else {
                &[]
            }
        } else {
            f.as_slice()
        };
        let duplicate = patch_key(corners).is_some_and(|key| !seen.insert(key));
        if duplicate {
            counts[corners.len() - 3] += 1;
        }
        let start = child;
        for face in &faces[i..end] {
            if !duplicate && matches!(corners.len(), 3 | 5) {
                fans(child, start);
            }
            if duplicate {
                duplicates.push(child);
            }
            child += face.len();
        }
        i = end;
    }
    if super::topology_enabled() {
        eprintln!(
            "[topology] duplicate patches triangles={} quads={} pentagons={}",
            counts[0], counts[1], counts[2]
        );
    }
    duplicates
}

/// Like Fuse Fill, protect existing edges before scoring a new chord.
/// The graph includes rims yet to be emitted. Every inserted diagonal
/// is used on both sides by this loop, so it is unavailable thereafter.
#[derive(Default)]
struct Diagonals<'a> {
    graph: &'a [Vec<u32>],
    inserted: HashSet<(u32, u32)>,
    blocked: usize,
    fans: usize,
}

fn fill_loop(
    mut f: Vec<u32>,
    cp: &mut Vec<DVec3>,
    cn: &mut Vec<DVec3>,
    faces: &mut Vec<Vec<u32>>,
    guard: &mut Option<Diagonals<'_>>,
) {
    // A pinched walk is two rings. Splitting at the repeated point
    // preserves the directed rim edges without duplicating fan spokes.
    if guard.is_some() {
        for i in 1..f.len() {
            if let Some(j) = f[..i].iter().position(|&x| x == f[i]) {
                let inner = f.drain(j..i).collect();
                fill_loop(inner, cp, cn, faces, guard);
                fill_loop(f, cp, cn, faces, guard);
                return;
            }
        }
    }
    while f.len() > 2 {
        if f.len() == 4 {
            faces.push(f);
            return;
        }
        if f.len() > 5 {
            let mut best = None;
            for i in 0..f.len() {
                let (x, y) = (f[i], f[(i + 3) % f.len()]);
                let edge = (x.min(y), x.max(y));
                if let Some(g) = guard.as_mut()
                    && (g.graph[x as usize].contains(&y)
                        || g.graph[y as usize].contains(&x)
                        || g.inserted.contains(&edge))
                {
                    g.blocked += 1;
                    continue;
                }
                let mut score = 0.0;
                for k in 0..4 {
                    let a = cp[f[(i + k) % f.len()] as usize];
                    let b = cp[f[(i + k + 1) % f.len()] as usize];
                    let c = cp[f[(i + k + 2) % f.len()] as usize];
                    let d0 = (a - b).normalize_or_zero();
                    let d1 = (c - b).normalize_or_zero();
                    score += (d0.dot(d1).clamp(-1.0, 1.0).acos().to_degrees() - 90.0).abs();
                }

                if best
                    .as_ref()
                    .is_none_or(|&(previous, _, _)| score < previous)
                {
                    best = Some((score, i, edge));
                }
            }
            if let Some((_, i, edge)) = best {
                if let Some(g) = guard.as_mut() {
                    g.inserted.insert(edge);
                }
                let quad: Vec<_> = (0..4).map(|k| f[(i + k) % f.len()]).collect();
                f.retain(|&v| v != quad[1] && v != quad[2]);
                faces.push(quad);
                continue;
            }
            if let Some(g) = guard.as_mut() {
                g.fans += 1;
            }
        }
        // Reuse the triangle/pentagon fan when every chord is occupied.
        let c = cp.len() as u32;
        let mid = f.iter().map(|&x| cp[x as usize]).sum::<DVec3>() / f.len() as f64;
        let nm = f
            .iter()
            .map(|&x| cn[x as usize])
            .sum::<DVec3>()
            .normalize_or_zero();
        cp.push(mid);
        cn.push(nm);
        for i in 0..f.len() {
            faces.push(vec![f[i], f[(i + 1) % f.len()], c]);
        }

        return;
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn extract(
    v: &[DVec3],
    n: &[DVec3],
    q: &[DVec3],
    o: &[DVec3],
    s: &[f64],
    adj: &[Vec<u32>],
    flag: &[u8],
    tracing: bool,
    support: Option<Support<'_>>,
) -> Extracted {
    let nv = v.len();
    let mut report = String::new();
    // Step 1: classify.
    let mut links: Vec<Vec<u32>> = vec![Vec::new(); nv];
    let mut collapse: Vec<(f64, u32, u32)> = Vec::new();
    let mut skipped = 0usize;
    for i in 0..nv {
        for &j in &adj[i] {
            let j = j as usize;
            if j < i {
                continue;
            }
            let (qi, qj) = compat_orient(q[i], n[i], q[j], n[j]);
            let (a, b, err) = compat_index(v[i], n[i], qi, o[i], s[i], v[j], n[j], qj, o[j], s[j]);
            let d = [(a[0] - b[0]).abs(), (a[1] - b[1]).abs()];
            if d[0].max(d[1]) > 1 || (d[0] == 1 && d[1] == 1) {
                skipped += 1;
                continue;
            }
            if d[0] + d[1] == 0 {
                collapse.push((err, i as u32, j as u32));
            } else {
                links[i].push(j as u32);
                links[j].push(i as u32);
            }
        }
    }
    // Step 2: collapse, least error first, never two linked sets.
    collapse.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
    let mut uf: Vec<u32> = (0..nv as u32).collect();
    let mut ncoll = vec![0u32; nv];
    let mut conflicts = 0usize;
    for &(_, a, b) in &collapse {
        let (ra, rb) = (find(&mut uf, a), find(&mut uf, b));
        if ra == rb {
            continue;
        }
        let linked = links[ra as usize]
            .clone()
            .into_iter()
            .any(|x| find(&mut uf, x) == rb);
        if linked {
            conflicts += 1;
            continue;
        }
        let mut temp: Vec<u32> = links[ra as usize]
            .clone()
            .into_iter()
            .chain(links[rb as usize].clone())
            .map(|x| find(&mut uf, x))
            .collect();
        let (root, other) = (ra.min(rb), ra.max(rb));
        uf[other as usize] = root;
        temp.retain(|&x| x != ra && x != rb);
        temp.sort_unstable();
        temp.dedup();
        links[other as usize] = Vec::new();
        links[root as usize] = temp;
        ncoll[root as usize] = ncoll[ra as usize] + ncoll[rb as usize] + 1;
    }
    // Step 3: number the clusters.
    let mut map = vec![u32::MAX; nv];
    let mut nc = 0u32;
    let mut cnc: Vec<u32> = Vec::new();
    for i in 0..nv {
        if !links[i].is_empty() {
            map[i] = nc;
            cnc.push(ncoll[i]);
            nc += 1;
        }
    }
    let nc = nc as usize;
    let avg = cnc.iter().map(|&x| x as f64).sum::<f64>() / nc.max(1) as f64;
    let mut cadj: Vec<Vec<u32>> = vec![Vec::new(); nc];
    for i in 0..nv {
        if map[i] == u32::MAX {
            continue;
        }
        let me = map[i];
        let mut t: Vec<u32> = links[i]
            .clone()
            .into_iter()
            .filter_map(|k| {
                let r = find(&mut uf, k);
                let m = map[r as usize];
                (m != u32::MAX && m != me).then_some(m)
            })
            .collect();
        t.sort_unstable();
        t.dedup();
        cadj[me as usize] = t;
    }
    // Make links two-way.
    for i in 0..nc {
        for k in 0..cadj[i].len() {
            let j = cadj[i][k] as usize;
            if !cadj[j].contains(&(i as u32)) {
                cadj[j].push(i as u32);
            }
        }
    }
    // Step 3a: spurious points.
    let mut spurious = 0;
    for i in 0..nc {
        if cnc[i] as f64 > avg / 10.0 {
            continue;
        }
        for k in std::mem::take(&mut cadj[i]) {
            cadj[k as usize].retain(|&x| x != i as u32);
        }
        spurious += 1;
    }
    // Step 4: positions.
    let mut cp = vec![DVec3::ZERO; nc];
    let mut cn = vec![DVec3::ZERO; nc];
    let mut cs = vec![0.0f64; nc];
    let mut cw = vec![0.0f64; nc];
    let mut cflag = vec![0u8; nc];
    for i in 0..nv {
        let r = find(&mut uf, i as u32);
        let m = map[r as usize];
        if m == u32::MAX {
            continue;
        }
        let m = m as usize;
        cflag[m] = cflag[m].max(flag[i]);
        let w = (-(o[i] - v[i]).length_squared() / (s[i] * s[i]) * 9.0).exp();
        cp[m] += o[i] * w;
        cn[m] += n[i] * w;
        cs[m] += s[i] * w;
        cw[m] += w;
    }
    for m in 0..nc {
        if cw[m] > 0.0 {
            cp[m] /= cw[m];
            cs[m] /= cw[m];
        }
        cn[m] = cn[m].try_normalize().unwrap_or(DVec3::Z);
    }
    let mut trace = tracing.then(|| {
        let mut radii = vec![0.0_f64; nc];
        for (i, &pt) in v.iter().enumerate() {
            let m = map[find(&mut uf, i as u32) as usize] as usize;
            if m < nc {
                radii[m] = radii[m].max(pt.distance(cp[m]));
            }
        }
        Trace {
            loops: Vec::new(),
            centres: cp.clone(),
            links: cadj.clone(),
            sizes: cs.clone(),
            radii,
            members: cnc.iter().map(|n| n + 1).collect(),
        }
    });
    // Step 5: snap, and take out unneeded diagonals.
    let has = |a: &Vec<Vec<u32>>, i: u32, j: u32| a[i as usize].contains(&j);
    let mut rejected = 0usize;
    let (mut snapped, mut removed) = (0usize, 0usize);
    loop {
        let mut changed = false;
        loop {
            let mut inner = false;
            let mut cand: Vec<(f64, u32, u32, u32)> = Vec::new();
            for i in 0..nc as u32 {
                let pi = cp[i as usize];
                let thresh = 0.3 * cs[i as usize];
                for &j in &cadj[i as usize] {
                    let pj = cp[j as usize];
                    for &k in &cadj[j as usize] {
                        if k == i {
                            continue;
                        }
                        let pk = cp[k as usize];
                        let (a, b, c) =
                            ((pj - pk).length(), (pi - pj).length(), (pi - pk).length());
                        if a > b.max(c) {
                            let sp = 0.5 * (a + b + c);
                            let h = 2.0 * (sp * (sp - a) * (sp - b) * (sp - c)).max(0.0).sqrt() / a;
                            if h < thresh {
                                cand.push((h, i, j, k));
                            }
                        }
                    }
                }
            }
            cand.sort_by(|x, y| {
                x.0.total_cmp(&y.0)
                    .then((x.1, x.2, x.3).cmp(&(y.1, y.2, y.3)))
            });
            for (h0, i, j, k) in cand {
                if !has(&cadj, i, j) || !has(&cadj, j, k) {
                    continue;
                }
                let edge3 = has(&cadj, k, i);
                let (pi, pj, pk) = (cp[i as usize], cp[j as usize], cp[k as usize]);
                let (a, b, c) = ((pj - pk).length(), (pi - pj).length(), (pi - pk).length());
                let sp = 0.5 * (a + b + c);
                let h = 2.0 * (sp * (sp - a) * (sp - b) * (sp - c)).max(0.0).sqrt() / a;
                if h != h0 {
                    continue;
                }
                let thresh = 0.3 * cs[i as usize];
                let merge = if b < thresh {
                    Some(j)
                } else if c < thresh {
                    Some(k)
                } else {
                    None
                };
                if let Some(supported) = support {
                    let guard = SnapGuard {
                        positions: &cp,
                        sizes: &cs,
                        neighbours: &cadj,
                        supported,
                    };
                    if !guard.allows(i, j, k, merge) {
                        rejected += 1;
                        continue;
                    }
                }
                if let Some(mid) = merge {
                    cflag[i as usize] = cflag[i as usize].max(cflag[mid as usize]);
                    cp[i as usize] = (cp[i as usize] + cp[mid as usize]) * 0.5;
                    cn[i as usize] = (cn[i as usize] + cn[mid as usize]) * 0.5;
                    let mut upd: Vec<u32> = Vec::new();
                    for x in std::mem::take(&mut cadj[mid as usize]) {
                        if x == i {
                            continue;
                        }
                        upd.push(x);
                        for y in cadj[x as usize].iter_mut() {
                            if *y == mid {
                                *y = i;
                            }
                        }
                    }
                    upd.extend(std::mem::take(&mut cadj[i as usize]));
                    upd.retain(|&x| x != i && x != mid);
                    upd.sort_unstable();
                    upd.dedup();
                    for &x in &upd {
                        let l = &mut cadj[x as usize];
                        l.sort_unstable();
                        l.dedup();
                    }
                    cadj[i as usize] = upd;
                } else {
                    cp[i as usize] = (pj + pk) * 0.5;
                    cn[i as usize] = (cn[j as usize] + cn[k as usize])
                        .try_normalize()
                        .unwrap_or(DVec3::Z);
                    cadj[j as usize].retain(|&x| x != k);
                    cadj[k as usize].retain(|&x| x != j);
                    if !edge3 {
                        cadj[i as usize].push(k);
                        cadj[k as usize].push(i);
                    }
                }
                changed = true;
                inner = true;
                snapped += 1;
            }
            if !inner {
                break;
            }
        }
        // Diagonals across two triangles.
        let mut cand: Vec<(f64, u32, u32)> = Vec::new();
        for i in 0..nc as u32 {
            let pi = cp[i as usize];
            for &j in &cadj[i as usize] {
                let pj = cp[j as usize];
                let (mut ntris, mut length) = (0, 0.0);
                for &k in &cadj[i as usize] {
                    if k == j || !has(&cadj, j, k) {
                        continue;
                    }
                    ntris += 1;
                    let pk = cp[k as usize];
                    length += (pk - pi).length() + (pk - pj).length();
                }
                if ntris == 2 {
                    let exp_diag = length / 4.0 * 2f64.sqrt();
                    let diag = (pi - pj).length();
                    cand.push((((diag - exp_diag) / diag.min(exp_diag)).abs(), i, j));
                }
            }
        }
        cand.sort_by(|x, y| x.0.total_cmp(&y.0).then((x.1, x.2).cmp(&(y.1, y.2))));
        for (_, i, j) in cand {
            let ntris = cadj[i as usize]
                .iter()
                .filter(|&&k| has(&cadj, j, k))
                .count();
            if ntris == 2 && has(&cadj, i, j) {
                cadj[i as usize].retain(|&x| x != j);
                cadj[j as usize].retain(|&x| x != i);
                changed = true;
                removed += 1;
            }
        }
        if !changed {
            break;
        }
    }
    if support.is_some() && super::StageClock::start().0.is_some() {
        eprintln!("[quad] accepted snaps={snapped} rejected candidates={rejected}");
    }
    // Step 6: orient each point's links, clockwise as Instant Meshes.
    for i in 0..nc {
        let x = cn[i].any_orthonormal_vector();
        let y = cn[i].cross(x);
        let p = cp[i];
        let key = |j: &u32| {
            let d = cp[*j as usize] - p;
            d.dot(y).atan2(d.dot(x))
        };
        cadj[i].sort_by(|a, b| key(b).total_cmp(&key(a)));
    }
    // Step 7: faces.
    let mut used: Vec<Vec<u8>> = cadj.iter().map(|l| vec![0u8; l.len()]).collect();
    let extract_face = |cadj: &Vec<Vec<u32>>,
                        used: &mut Vec<Vec<u8>>,
                        cur0: u32,
                        idx0: usize,
                        target: usize|
     -> Option<Vec<u32>> {
        let (mut cur, mut idx) = (cur0, idx0);
        let mut result: Vec<(u32, usize)> = Vec::new();
        loop {
            if used[cur as usize][idx] & 1 != 0 || (target > 0 && result.len() + 1 > target) {
                return None;
            }
            result.push((cur, idx));
            let next = cadj[cur as usize][idx];
            let rank = cadj[next as usize].len();
            let back = cadj[next as usize].iter().position(|&x| x == cur)?;
            if rank == 1 {
                return None;
            }
            cur = next;
            idx = (back + 1) % rank;
            if cur == cur0 {
                if target == 0 || result.len() == target {
                    for &(c, k) in &result {
                        used[c as usize][k] |= 1;
                    }
                    return Some(result.iter().map(|r| r.0).collect());
                }
                return None;
            }
        }
    };
    let mut faces: Vec<Vec<u32>> = Vec::new();
    let mut stats = [0usize; 12];
    let mut guard = support.map(|_| Diagonals {
        graph: &cadj,
        inserted: HashSet::new(),
        blocked: 0,
        fans: 0,
    });
    let mut regular = 0;
    let mut emit = |f: Vec<u32>, hole: bool| {
        let first = faces.len();
        let corners = trace.as_ref().map(|_| f.clone());
        fill_loop(f, &mut cp, &mut cn, &mut faces, &mut guard);
        if !hole {
            regular = faces.len();
        }
        if let (Some(t), Some(corners)) = (&mut trace, corners) {
            t.loops.push(LoopOrigin {
                linked_before_snap: corners
                    .iter()
                    .enumerate()
                    .all(|(i, &v)| t.links[v as usize].contains(&corners[(i + 1) % corners.len()])),
                polygons: first..faces.len(),
                hole,
                corners,
            });
        }
    };
    for deg in 3..=8usize {
        for i in 0..nc as u32 {
            for j in 0..cadj[i as usize].len() {
                if let Some(f) = extract_face(&cadj, &mut used, i, j, deg) {
                    stats[f.len()] += 1;
                    emit(f, false);
                }
            }
        }
    }
    // Step 8: fill holes: keep only links used one way.
    let mut keep: Vec<Vec<u32>> = vec![Vec::new(); nc];
    let mut hused: Vec<Vec<u8>> = vec![Vec::new(); nc];
    for i in 0..nc {
        for (k, &j) in cadj[i].iter().enumerate() {
            let here = used[i][k] & 1 != 0;
            let back = cadj[j as usize].iter().position(|&x| x == i as u32);
            if let Some(b) = back {
                let there = used[j as usize][b] & 1 != 0;
                if here != there {
                    keep[i].push(j);
                    hused[i].push(used[i][k]);
                }
            }
        }
    }
    let (mut holes, mut big_holes) = (0usize, 0usize);
    for i in 0..nc as u32 {
        for j in 0..keep[i as usize].len() {
            if let Some(f) = extract_face(&keep, &mut hused, i, j, 0) {
                if f.len() >= 7 {
                    big_holes += 1;
                    continue;
                }
                stats[f.len().min(11)] += 1;
                emit(f, true);
                holes += 1;
            }
        }
    }
    report += &format!(
        "extraction: {nc} points ({spurious} spurious taken out), {} collapses, {conflicts} conflicts, {skipped} links skipped; snapped {snapped}, diagonals removed {removed}; faces by sides {:?}; holes filled {holes}, left {big_holes}",
        collapse.len(),
        &stats[3..9]
    );
    if super::topology_enabled() {
        if let Some(g) = guard {
            eprintln!(
                "[topology] blocked diagonal candidates={} fan fallbacks={}",
                g.blocked, g.fans
            );
        }
        super::audit_edges("regular", &faces[..regular]);
        super::audit_edges("after_fill", &faces);
    }
    let _ = report;
    Extracted {
        regular,
        trace,
        pos: cp,
        faces,
        flag: cflag,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn guarded_hexagon(graph: &[Vec<u32>], reserved: &[(u32, u32)]) -> Vec<Vec<u32>> {
        let mut cp = (0..6)
            .map(|i| {
                let a = i as f64 * std::f64::consts::TAU / 6.;
                DVec3::new(a.cos(), a.sin(), 0.)
            })
            .collect();
        let mut faces = Vec::new();
        let mut guard = Some(Diagonals {
            graph,
            inserted: reserved.iter().copied().collect(),
            ..Default::default()
        });
        fill_loop(
            (0..6).collect(),
            &mut cp,
            &mut vec![DVec3::Z; 6],
            &mut faces,
            &mut guard,
        );
        faces
    }

    #[test]
    fn skips_graph_edges_and_previously_inserted_diagonals() {
        let mut graph = vec![vec![]; 6];
        graph[3].push(0);
        let faces = guarded_hexagon(&graph, &[(1, 4)]);
        assert_eq!(faces.len(), 2);
        assert!(faces.iter().all(|f| f.contains(&2) && f.contains(&5)));
    }

    #[test]
    fn fully_occupied_hexagon_preserves_rim_with_private_spokes() {
        let faces = guarded_hexagon(&vec![vec![]; 6], &[(0, 3), (1, 4), (2, 5)]);
        assert_eq!(faces.len(), 6);
        for (i, f) in faces.iter().enumerate() {
            assert_eq!(*f, vec![i as u32, (i as u32 + 1) % 6, 6]);
        }
    }

    #[test]
    fn pinched_walk_does_not_share_a_fan_spoke() {
        let mut faces = vec![];
        fill_loop(
            vec![0, 1, 2, 0, 3, 4],
            &mut vec![DVec3::ZERO; 5],
            &mut vec![DVec3::Z; 5],
            &mut faces,
            &mut Some(Diagonals::default()),
        );
        assert_eq!(faces.len(), 6);
        assert!(
            super::super::audit_edges("pinch", &faces)
                .values()
                .all(|&n| n == 1)
        );
    }

    #[test]
    fn duplicate_fans_match_by_rim_not_centre() {
        let faces = [
            vec![0, 1, 3],
            vec![1, 2, 3],
            vec![2, 0, 3],
            vec![1, 0, 4],
            vec![0, 2, 4],
            vec![2, 1, 4],
            vec![5, 6, 8],
            vec![6, 7, 8],
            vec![7, 5, 8],
        ];
        assert_eq!(duplicate_children(&faces, |_, _| {}), [9, 12, 15]);
    }

    #[test]
    fn adjacent_and_reordered_quads_keep_distinct_edge_sets() {
        assert!(patch_key(&[0, 1, 0, 3]).is_none());
        let faces = [
            vec![0, 1, 2, 3],
            vec![1, 4, 5, 2],
            vec![0, 2, 1, 3],
            vec![2, 1, 0, 3],
        ];
        assert_eq!(duplicate_children(&faces, |_, _| {}), [12]);
    }

    #[test]
    fn guard_checks_motion_and_the_new_link() {
        let positions = [DVec3::new(0., 0.1, 0.), -DVec3::X, DVec3::X];
        let neighbours = [vec![1], vec![0, 2], vec![1]];
        let mut guard = SnapGuard {
            positions: &positions,
            sizes: &[1.; 3],
            neighbours: &neighbours,
            supported: &|_, _| true,
        };
        assert!(guard.allows(0, 1, 2, None));
        guard.supported = &|q, _| q.x != 0.5;
        assert!(!guard.allows(0, 1, 2, None));
        guard.supported = &|_, _| true;
        let displaced = [DVec3::new(0.8, 0.01, 0.), -DVec3::X, DVec3::X];
        guard.positions = &displaced;
        assert!(!guard.allows(0, 1, 2, None));
    }

    #[test]
    fn merge_checks_inherited_neighbours() {
        let positions = [DVec3::ZERO, DVec3::X * 0.1, -DVec3::X, DVec3::Y];
        let neighbours = [vec![1], vec![0, 2, 3], vec![1], vec![1]];
        let guard = SnapGuard {
            positions: &positions,
            sizes: &[1.; 4],
            neighbours: &neighbours,
            supported: &|q, _| q.y < 0.4,
        };
        assert!(!guard.allows(0, 1, 2, Some(1)));
    }
}
