//! # Quad seams
//!
//! MeshForge — quad remesh seams | v1.0.0 | Thursday 31 December 2026
//!
//! Joins the quads to the kept mesh without touching a kept face or point
//! (§4.21, settled Saturday 14 November 2026): a quad border point within
//! 0.3 of the size of the kept border takes the nearest kept border point; a
//! quad edge lying along the border between two such points takes the kept
//! points between and is cut into triangles (zipped against its far
//! corners; a face with two such edges, a fan round a new middle point); a
//! real gap is zipped with triangles, never a diagonal between two kept
//! points while another way is open.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;

/// A corner: a kept place, or a new point (an index into the new points).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub(crate) enum Corner {
    Kept(u32),
    New(u32),
}

/// Closed loops of the directed edges used once; a pinched point is passed
/// through, each outgoing edge used once.
fn loops<T: Copy + Eq + std::hash::Hash + Ord>(faces: &[Vec<T>]) -> Vec<Vec<T>> {
    let mut und = HashMap::new();
    boundary_walks(faces, &mut und)
}

fn boundary_walks<T: Copy + Eq + std::hash::Hash + Ord>(
    faces: &[Vec<T>],
    und: &mut HashMap<(T, T), u32>,
) -> Vec<Vec<T>> {
    let k = |x: T, y: T| if x < y { (x, y) } else { (y, x) };
    for f in faces {
        for i in 0..f.len() {
            *und.entry(k(f[i], f[(i + 1) % f.len()])).or_default() += 1;
        }
    }
    let mut next: HashMap<T, Vec<T>> = HashMap::new();
    for f in faces {
        for i in 0..f.len() {
            let (x, y) = (f[i], f[(i + 1) % f.len()]);
            if und[&k(x, y)] == 1 {
                next.entry(x).or_default().push(y);
            }
        }
    }
    directed_walks(next)
}

fn directed_walks<T: Copy + Eq + std::hash::Hash + Ord>(
    mut next: HashMap<T, Vec<T>>,
) -> Vec<Vec<T>> {
    let mut keys: Vec<T> = next.keys().copied().collect();
    keys.sort_unstable();
    let mut out = Vec::new();
    for s0 in keys {
        while next.get(&s0).is_some_and(|l| !l.is_empty()) {
            let mut l = vec![s0];
            let mut c = s0;
            while let Some(nx) = next.get_mut(&c).and_then(|v| v.pop()) {
                if nx == s0 {
                    break;
                }
                l.push(nx);
                c = nx;
            }
            if l.len() > 2 {
                out.push(l);
            }
        }
    }
    out
}

/// Zips the strip left of `a` (the kept border) and right of `b` (the
/// quads' border), both running the same way from a shared start to a
/// shared end. Triangles with a repeated corner are dropped.
fn zip(a: &[Corner], b: &[Corner], at: &dyn Fn(Corner) -> DVec3, out: &mut Vec<Vec<Corner>>) {
    let both =
        |x: Corner, y: Corner| matches!((x, y), (Corner::Kept(p), Corner::Kept(q)) if p != q);
    let (mut i, mut k) = (0usize, 0usize);
    while i + 1 < a.len() || k + 1 < b.len() {
        let adv_a = if i + 1 >= a.len() {
            false
        } else if k + 1 >= b.len() {
            true
        } else {
            let ca =
                (at(a[i + 1]) - at(b[k])).length() + if both(a[i + 1], b[k]) { 1e9 } else { 0.0 };
            let cb =
                (at(a[i]) - at(b[k + 1])).length() + if both(a[i], b[k + 1]) { 1e9 } else { 0.0 };
            ca <= cb
        };
        let t = if adv_a {
            i += 1;
            [a[i - 1], a[i], b[k]]
        } else {
            k += 1;
            [b[k], b[k - 1], a[i]]
        };
        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
            out.push(t.to_vec());
        }
    }
}

/// Joins `faces` (corners into `new`) to the kept border of `region` (the
/// remeshed triangles, by place, at `place_at`). Returns every face by
/// [`Corner`]; `new` grows by any middle points made.
pub(crate) fn stitch(
    region: &[[u32; 3]],
    place_at: &dyn Fn(u32) -> DVec3,
    new: &mut Vec<DVec3>,
    faces: &[Vec<u32>],
    size: f64,
) -> Vec<Vec<Corner>> {
    let ptris: Vec<Vec<u32>> = region.iter().map(|t| t.to_vec()).collect();
    let plo = loops(&ptris);
    let qlo = loops(faces);
    let mut pidx: HashMap<u32, (usize, usize)> = HashMap::new();
    for (li, l) in plo.iter().enumerate() {
        for (k, &p) in l.iter().enumerate() {
            pidx.insert(p, (li, k));
        }
    }
    // A grid of the kept border points.
    let cell = size.max(1e-9);
    let key = |p: DVec3| (p / cell).floor().as_i64vec3().to_array();
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    for &p in pidx.keys() {
        grid.entry(key(place_at(p))).or_default().push(p);
    }
    let nearest = |p: DVec3, r: f64| -> Option<(f64, u32)> {
        let (lo, hi) = (key(p - DVec3::splat(r)), key(p + DVec3::splat(r)));
        let mut best: Option<(f64, u32)> = None;
        for x in lo[0]..=hi[0] {
            for y in lo[1]..=hi[1] {
                for z in lo[2]..=hi[2] {
                    for &j in grid.get(&[x, y, z]).into_iter().flatten() {
                        let d = (place_at(j) - p).length();
                        if d <= r && best.is_none_or(|b| d < b.0 || (d == b.0 && j < b.1)) {
                            best = Some((d, j));
                        }
                    }
                }
            }
        }
        best
    };
    let mut gid: Vec<Corner> = (0..new.len() as u32).map(Corner::New).collect();
    let mut taken: HashSet<u32> = HashSet::new();
    let mut inserts: HashMap<(Corner, Corner), Vec<Corner>> = HashMap::new();
    let mut strip: Vec<Vec<Corner>> = Vec::new();
    let at = |c: Corner, new: &[DVec3]| match c {
        Corner::Kept(p) => place_at(p),
        Corner::New(i) => new[i as usize],
    };
    for ql in &qlo {
        // Which kept border this loop faces, if any.
        let mut votes: HashMap<usize, usize> = HashMap::new();
        let mut close = 0usize;
        for &q in ql {
            if let Some((_, b)) = nearest(new[q as usize], size) {
                *votes.entry(pidx[&b].0).or_default() += 1;
                close += 1;
            }
        }
        let Some(li) = votes
            .iter()
            .max_by_key(|e| (*e.1, std::cmp::Reverse(*e.0)))
            .map(|e| *e.0)
        else {
            continue;
        };
        if 2 * close < ql.len() {
            continue;
        }
        let pl = &plo[li];
        let np = pl.len();
        // Snaps, kept only while they run forward along the border.
        let mut shared: Vec<(usize, usize)> = Vec::new();
        for (qi, &q) in ql.iter().enumerate() {
            let Some((_, b)) = nearest(new[q as usize], 0.3 * size) else {
                continue;
            };
            let (bl, bk) = pidx[&b];
            if bl != li || taken.contains(&b) {
                continue;
            }
            if let Some(&(_, last)) = shared.last() {
                let ahead = (bk + np - last) % np;
                if ahead == 0 || ahead > np / 2 {
                    continue;
                }
            }
            taken.insert(b);
            shared.push((qi, bk));
        }
        while shared.len() > 1 {
            let (f0, l0) = (shared[0].1, shared[shared.len() - 1].1);
            let ahead = (f0 + np - l0) % np;
            if ahead == 0 || ahead > np / 2 {
                let (_, bk) = shared.pop().expect("a snap");
                taken.remove(&pl[bk]);
            } else {
                break;
            }
        }
        for &(qi, bk) in &shared {
            gid[ql[qi] as usize] = Corner::Kept(pl[bk]);
        }
        let g: Vec<Corner> = ql.iter().map(|&q| gid[q as usize]).collect();
        let nq = g.len();
        let pc = |k: usize| Corner::Kept(pl[k % np]);
        let atn = |c: Corner| at(c, new);
        if shared.is_empty() {
            let j0 = (0..np)
                .min_by(|&x, &y| {
                    (place_at(pl[x]) - atn(g[0]))
                        .length()
                        .total_cmp(&(place_at(pl[y]) - atn(g[0])).length())
                })
                .unwrap_or(0);
            let a: Vec<Corner> = (0..=np).map(|k| pc(j0 + k)).collect();
            let b: Vec<Corner> = (0..=nq).map(|k| g[k % nq]).collect();
            zip(&a, &b, &atn, &mut strip);
            continue;
        }
        for s in 0..shared.len() {
            let (qa, pa) = shared[s];
            let (qb, pb) = shared[(s + 1) % shared.len()];
            let la = if shared.len() == 1 {
                np
            } else {
                (pb + np - pa) % np
            };
            let lb = if shared.len() == 1 {
                nq
            } else {
                (qb + nq - qa) % nq
            };
            let a: Vec<Corner> = (0..=la).map(|k| pc(pa + k)).collect();
            let b: Vec<Corner> = (0..=lb).map(|k| g[(qa + k) % nq]).collect();
            if lb == 1 && shared.len() > 1 {
                if la > 1 {
                    inserts.insert((b[0], b[1]), a[1..la].to_vec());
                }
            } else {
                zip(&a, &b, &atn, &mut strip);
            }
        }
    }
    // The quads by corner; those given kept points on an edge are cut.
    let mut out: Vec<Vec<Corner>> = Vec::new();
    for f in faces {
        let f: Vec<Corner> = f.iter().map(|&x| gid[x as usize]).collect();
        let edges: Vec<usize> = (0..f.len())
            .filter(|&i| inserts.contains_key(&(f[i], f[(i + 1) % f.len()])))
            .collect();
        if edges.is_empty() {
            out.push(f);
            continue;
        }
        if edges.len() == 1 {
            let i = edges[0];
            let (u, v) = (f[i], f[(i + 1) % f.len()]);
            let mut a = vec![u];
            a.extend_from_slice(&inserts[&(u, v)]);
            a.push(v);
            let b: Vec<Corner> = (2..f.len()).rev().map(|k| f[(i + k) % f.len()]).collect();
            zip(&a, &b, &|c| at(c, new), &mut out);
            continue;
        }
        let mut poly: Vec<Corner> = Vec::new();
        for i in 0..f.len() {
            poly.push(f[i]);
            if let Some(ins) = inserts.get(&(f[i], f[(i + 1) % f.len()])) {
                poly.extend_from_slice(ins);
            }
        }
        let mid = poly.iter().map(|&c| at(c, new)).sum::<DVec3>() / poly.len() as f64;
        new.push(mid);
        let c = Corner::New(new.len() as u32 - 1);
        for i in 0..poly.len() {
            out.push(vec![poly[i], poly[(i + 1) % poly.len()], c]);
        }
    }
    out.extend(strip);
    out
}

/// Check intersections beyond the vertices or the edge the triangles share.
fn overlap(a: [u32; 3], b: [u32; 3], pos: &[DVec3]) -> bool {
    use forge_geom::predicates::{coplanar, same_side, segment_meets_triangle, triangles_cross};
    let at = |i: u32| pos[i as usize];
    let shared: Vec<_> = a.into_iter().filter(|v| b.contains(v)).collect();
    match shared.as_slice() {
        [] => triangles_cross(a.map(at), b.map(at)),
        [v] => {
            let opposite = |t: [u32; 3], u: [u32; 3]| {
                let i = t.iter().position(|x| x == v).unwrap();
                segment_meets_triangle(at(t[(i + 1) % 3]), at(t[(i + 2) % 3]), u.map(at))
            };
            opposite(a, b) || opposite(b, a)
        }
        &[i, j] => {
            let other = |t: [u32; 3]| at(t.into_iter().find(|&k| k != i && k != j).unwrap());
            let (u, v, x, y) = (at(i), at(j), other(a), other(b));
            coplanar(u, v, x, y) && same_side(u, v, x, y)
        }
        _ => true,
    }
}

fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

/// Boundary vertices alternate between corners and shared midpoints after
/// split_faces. Try each phase, keeping all rim points fixed. A coarse
/// quadrangulation or a single polygon can then use the normal split path.
fn subdivided_patch(
    ring: &[u32],
    pos: &mut Vec<DVec3>,
    normals: &[DVec3],
    onto: &dyn Fn(DVec3) -> DVec3,
    phase: usize,
    layout: usize,
) -> Vec<[u32; 4]> {
    if ring.len() < 6 {
        return vec![];
    }
    let mut mids = HashMap::new();
    let mut coarse = Vec::new();
    for i in (phase..ring.len()).step_by(2) {
        let a = ring[i];
        let b = ring[(i + 2) % ring.len()];
        coarse.push(a);
        mids.insert(key(a, b), ring[(i + 1) % ring.len()]);
    }
    let faces = if layout >= 2 {
        // Split a concave rim from each possible root. The triangles
        // are construction geometry only, each becomes three quads.
        coarse.rotate_left(layout - 2);
        (2..coarse.len())
            .map(|i| vec![coarse[0], coarse[i], coarse[i - 1]])
            .collect()
    } else if layout == 1 {
        coarse.reverse();
        vec![coarse]
    } else {
        let points = coarse.iter().map(|&v| pos[v as usize]).collect();
        let ns = coarse
            .iter()
            .map(|&v| normals[v as usize].normalize_or_zero())
            .collect();
        super::flow_extract::rim_quads(points, ns, |_| true)
            .into_iter()
            .map(|q| q.map(|i| coarse[i as usize]).to_vec())
            .collect()
    };
    super::split_with_mids(&faces, pos, onto, mids)
        .into_iter()
        .map(|q| q.try_into().expect("split emits quads"))
        .collect()
}

#[derive(Default)]
pub(super) struct PatchOrigins {
    /// Split child centre to the first child of the original fan.
    pub(super) fans: HashMap<u32, usize>,
    pub(super) exposed: HashSet<(Corner, Corner)>,
}

/// Repair only closed, unbranched walks, as in SketchSmith's manifold
/// check. Use the exact stored coordinates, so a weld cannot hide a fork.
/// Validate the entire patch before appending any of its faces.
pub(super) fn repair_gaps(
    joined: &mut Vec<Vec<Corner>>,
    new: &mut Vec<DVec3>,
    kept: &dyn Fn(u32) -> DVec3,
    border: &[(DVec3, DVec3)],
    patches: &PatchOrigins,
    onto: &dyn Fn(DVec3) -> DVec3,
    supported: impl Fn(DVec3, f64) -> bool,
) {
    let mut points = Vec::new();
    let mut ids = HashMap::new();
    let mut owners = Vec::new();
    let mut pinned = HashSet::new();
    let faces: Vec<Vec<u32>> = joined
        .iter()
        .map(|face| {
            face.iter()
                .map(|&c| {
                    let p = match c {
                        Corner::New(i) => new[i as usize],
                        Corner::Kept(i) => kept(i),
                    }
                    .as_vec3()
                    .to_array();
                    let id = *ids
                        .entry(p.map(|x| if x == 0. { 0 } else { x.to_bits() }))
                        .or_insert_with(|| {
                            points.push(p);
                            owners.push(c);
                            (points.len() - 1) as u32
                        });
                    if owners[id as usize] != c || matches!(c, Corner::Kept(_)) {
                        pinned.insert(id);
                    }
                    id
                })
                .collect()
        })
        .collect();

    let mut uses = HashMap::new();
    // Connect faces through shared edges only. A vertex contact between
    // sheets must not divert a boundary walk onto the other sheet.
    let mut shells = super::flow::DisjointTree::new(faces.len());
    let mut first = HashMap::new();
    for (i, f) in joined.iter().enumerate() {
        for (&x, &y) in f.iter().zip(f.iter().cycle().skip(1)) {
            if let Some(j) = first.insert((x.min(y), x.max(y)), i) {
                shells.merge(i, j);
            }
        }
        let f = &faces[i];
        for (&x, &y) in f.iter().zip(f.iter().cycle().skip(1)) {
            *uses.entry(key(x, y)).or_insert(0u32) += 1;
        }
    }
    drop(first);
    if !uses.values().any(|&n| n == 1) {
        return;
    }
    shells.build_compact_parent();
    let mut counts = vec![0usize; shells.compact_num];
    let mut single_fan = vec![None; shells.compact_num];
    let mut next = HashMap::<(usize, u32), Vec<(usize, u32)>>::new();
    let mut local_degree = HashMap::new();
    let mut degree = vec![0usize; points.len()];
    for (&(a, b), &count) in &uses {
        if count == 1 {
            degree[a as usize] += 1;
            degree[b as usize] += 1;
        }
        if count > 2 || a == b {
            pinned.extend([a, b]);
        }
    }
    let mut pos: Vec<_> = points
        .iter()
        .map(|p| DVec3::from_array(p.map(f64::from)))
        .collect();

    let mut normals = vec![DVec3::ZERO; pos.len()];
    let mut tris = Vec::new();
    let mut directed = HashSet::new();
    let mut branch_normals = HashMap::new();
    for (row, f) in faces.iter().enumerate() {
        let shell = shells.index(row);
        let fan = match joined[row].as_slice() {
            [_, _, _, Corner::New(center)] => patches.fans.get(center).copied(),
            _ => None,
        };
        if counts[shell] == 0 {
            single_fan[shell] = fan;
        } else if single_fan[shell] != fan {
            single_fan[shell] = None;
        }
        counts[shell] += 1;
        let n = super::newell(f, &pos);
        for (i, &a) in f.iter().enumerate() {
            let b = f[(i + 1) % f.len()];
            if uses[&key(a, b)] == 1 {
                directed.insert((a, b));
                next.entry((shell, a)).or_default().push((shell, b));
                for v in [a, b] {
                    *local_degree.entry((shell, v)).or_insert(0usize) += 1;
                }
            }
            if degree[a as usize] > 0 {
                if degree[a as usize] > 2 {
                    *branch_normals.entry((shell, a)).or_insert(DVec3::ZERO) += n;
                } else {
                    normals[a as usize] += n;
                }
            }
        }
        for i in 2..f.len() {
            tris.extend([f[0], f[i - 1], f[i]]);
        }
    }
    let mut tree = None;
    let mut added = Vec::new();
    let profile = super::topology_enabled();
    for walk in directed_walks(next) {
        let shell = walk[0].0;
        let ring: Vec<_> = walk.into_iter().map(|(_, v)| v).collect();
        let len = ring.len();
        for &v in &ring {
            if degree[v as usize] > 2 {
                normals[v as usize] = branch_normals[&(shell, v)];
            }
        }
        if profile {
            let ids: Vec<_> = ring.iter().map(|&v| owners[v as usize]).collect();
            if counts[shell] == 9 && len == 6 {
                let rows: Vec<_> = (0..joined.len())
                    .filter(|&i| shells.index(i) == shell)
                    .collect();
                eprintln!(
                    "[patch] shell={shell} pre_fill_rows={rows:?} fan={:?} rim_start={:?}",
                    single_fan[shell], pos[ring[0] as usize]
                );
            }
            let branches = ring.iter().filter(|&&v| degree[v as usize] > 2).count();
            eprintln!(
                "[boundary] rim={len} shell={shell} faces={} branches={branches} owners={ids:?}",
                counts[shell]
            );
        }
        let edges = || {
            ring.iter()
                .copied()
                .zip(ring.iter().copied().cycle().skip(1))
        };
        if !(4..=24).contains(&len)
            || !len.is_multiple_of(2)
            || ring.iter().collect::<HashSet<_>>().len() != len
            || edges().any(|(a, b)| {
                local_degree[&(shell, a)] != 2 || pinned.contains(&a) || !directed.contains(&(a, b))
            })
        {
            if profile {
                eprintln!("[topology] skip rim={len} reason=irregular");
            }
            continue;
        }
        let at = |v: u32| pos[v as usize];
        let step = edges().map(|(a, b)| at(a).distance(at(b))).sum::<f64>() / len as f64;
        let rim: Vec<_> = ring.iter().copied().map(at).collect();
        let lo = rim
            .iter()
            .copied()
            .fold(DVec3::splat(f64::INFINITY), DVec3::min)
            - DVec3::splat(step);
        let hi = rim
            .iter()
            .copied()
            .fold(DVec3::splat(f64::NEG_INFINITY), DVec3::max)
            + DVec3::splat(step);
        // Protect source openings, including a small one inside a larger rim.
        if border
            .iter()
            .any(|&(a, b)| a.min(b).cmple(hi).all() && a.max(b).cmpge(lo).all())
        {
            if profile {
                eprintln!("[topology] skip rim={len} reason=source_border");
            }
            continue;
        }
        // Projection can fold a fan and reverse some normals. An entire
        // perimeter uncovered by duplicate removal already has a skin.
        if single_fan[shell].is_some()
            || edges().all(|(a, b)| {
                let (u, v) = (owners[a as usize], owners[b as usize]);
                patches.exposed.contains(&(u.min(v), u.max(v)))
            })
        {
            if profile {
                eprintln!("[topology] skip rim={len} reason=retained_patch");
            }
            continue;
        }
        // A consistently outward wound perimeter surrounds existing
        // material. Filling it would create a second skin on the patch.
        let winding = super::newell(&ring, &pos);
        if ring.iter().all(|&v| normals[v as usize].dot(winding) > 0.) {
            if profile {
                eprintln!("[topology] skip rim={len} reason=exterior");
            }
            continue;
        }
        let base = pos.len();
        'candidate: for pass in 0..(5 + if len > 6 { len } else { 0 }) {
            pos.truncate(base);
            let quads: Vec<_> = if pass == 0 {
                let ns = ring
                    .iter()
                    .map(|&v| normals[v as usize].normalize_or_zero())
                    .collect();
                super::flow_extract::rim_quads(rim.clone(), ns, |q| {
                    let face = q.map(|i| ring[i as usize]);
                    let n = super::newell(&face, &pos);
                    let [a, b, c, d] = q.map(|i| rim[i as usize]);
                    (0..4).all(|i| {
                        let (x, y, z) = (face[i], face[(i + 1) % 4], face[(i + 2) % 4]);
                        let (u, v, w) = (pos[x as usize], pos[y as usize], pos[z as usize]);
                        normals[x as usize].dot(n) > 0.
                            && (v - u).cross(w - v).dot(n) > 0.
                            && (!uses.contains_key(&key(x, y)) || directed.contains(&(y, x)))
                    }) && [(a + b + c) / 3., (a + c + d) / 3., (a + c) * 0.5]
                        .into_iter()
                        .all(|x| supported(x, step * 0.25))
                })
                .into_iter()
                .map(|q| q.map(|i| ring[i as usize]))
                .collect()
            } else {
                subdivided_patch(
                    &ring,
                    &mut pos,
                    &normals,
                    onto,
                    (pass - 1) % 2,
                    (pass - 1) / 2,
                )
            };
            if quads.is_empty() {
                continue;
            }
            for v in &mut pos[base..] {
                *v = v.as_vec3().as_dvec3();
            }
            if pos[base..].iter().enumerate().any(|(i, v)| {
                !v.is_finite()
                    || !v.cmpge(lo).all()
                    || !v.cmple(hi).all()
                    || ids.contains_key(
                        &v.as_vec3()
                            .to_array()
                            .map(|x| if x == 0. { 0 } else { x.to_bits() }),
                    )
                    || pos[points.len()..base + i].contains(v)
            }) {
                continue;
            }
            let at = |v: u32| pos[v as usize];
            if profile {
                eprintln!(
                    "[topology] candidate rim={len} pass={pass} quads={}",
                    quads.len()
                );
            }
            let mut internal = HashSet::new();
            let mut pending = Vec::new();
            for &q in &quads {
                let n = super::newell(&q, &pos);
                for i in 0..4 {
                    let (a, b, c) = (q[i], q[(i + 1) % 4], q[(i + 2) % 4]);
                    if (at(b) - at(a)).cross(at(c) - at(b)).dot(n) <= 0.
                        || ((a as usize) < base && normals[a as usize].dot(n) <= 0.)
                    {
                        if profile {
                            eprintln!("[topology] skip rim={len} reason=shape");
                        }
                        continue 'candidate;
                    }
                    if uses.contains_key(&key(a, b)) {
                        if !directed.contains(&(b, a)) {
                            if profile {
                                eprintln!("[topology] skip rim={len} reason=occupied_edge");
                            }
                            continue 'candidate;
                        }
                    } else if !internal.insert((a, b)) {
                        if profile {
                            eprintln!("[topology] skip rim={len} reason=repeated_edge");
                        }
                        continue 'candidate;
                    }
                }
                for tri in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
                    let [a, b, c] = tri.map(at);
                    for sample in [
                        (a + b + c) / 3.,
                        (a + b) * 0.5,
                        (b + c) * 0.5,
                        (c + a) * 0.5,
                    ] {
                        if !supported(sample, step * 0.25) {
                            if profile {
                                eprintln!("[topology] skip rim={len} reason=unsupported");
                            }
                            continue 'candidate;
                        }
                    }
                    let bvh = tree
                        .get_or_insert_with(|| forge_geom::bvh::TriangleBvh::build(&points, &tris));
                    let mut conflict = false;
                    bvh.overlapping(
                        &points,
                        &tris,
                        a.min(b).min(c).as_vec3().to_array(),
                        a.max(b).max(c).as_vec3().to_array(),
                        |t| {
                            let i = t as usize * 3;
                            conflict |= overlap(tri, [tris[i], tris[i + 1], tris[i + 2]], &pos);
                        },
                    );
                    if conflict || added.iter().chain(&pending).any(|&t| overlap(tri, t, &pos)) {
                        if profile {
                            eprintln!("[topology] skip rim={len} reason=intersection");
                        }
                        continue 'candidate;
                    }
                    pending.push(tri);
                }
            }
            if internal.iter().any(|&(a, b)| !internal.contains(&(b, a))) {
                if profile {
                    eprintln!("[topology] skip rim={len} reason=incomplete");
                }
                continue;
            }
            if profile {
                eprintln!("[topology] filled rim={len} quads={}", quads.len());
            }
            for &v in &pos[base..] {
                owners.push(Corner::New(new.len() as u32));
                new.push(v);
                normals.push(DVec3::ZERO);
            }
            added.extend(pending);
            joined.extend(
                quads
                    .into_iter()
                    .map(|q| q.map(|i| owners[i as usize]).to_vec()),
            );
            break;
        }
        pos.truncate(owners.len());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn plate() -> (Vec<DVec3>, Vec<Vec<Corner>>) {
        let points = (0..16)
            .map(|i| DVec3::new((i % 4) as f64, (i / 4) as f64, 0.))
            .collect();
        let faces = [0, 1, 2, 4, 6, 8, 9, 10]
            .map(|i| [i, i + 1, i + 5, i + 4].map(Corner::New).to_vec())
            .to_vec();
        (points, faces)
    }
    #[test]
    fn fills_supported_inside_only() {
        let (mut p, mut f) = plate();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|q| q,
            |_, _| true,
        );
        assert_eq!(f.len(), 9);
        assert_eq!(loops(&f).iter().map(Vec::len).collect::<Vec<_>>(), [12]);
    }
    #[test]
    fn a_vertex_contact_does_not_join_two_shells() {
        let (mut p, mut f) = plate();
        let v = p[5];
        p.extend([
            v + DVec3::Z,
            v + DVec3::Z + DVec3::X,
            v + DVec3::X + DVec3::Z * 0.5,
        ]);
        f.push([5, 16, 17, 18].map(Corner::New).to_vec());
        let before = f.clone();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|q| q,
            |_, _| true,
        );
        assert_eq!(&f[..9], before);
        assert_eq!(f.len(), 10);
        assert!(
            f[9].iter()
                .all(|c| matches!(c, Corner::New(5 | 6 | 9 | 10)))
        );
    }

    #[test]
    fn same_shell_pinched_holes_are_not_capped() {
        let mut p: Vec<_> = (0..25)
            .map(|i| DVec3::new((i % 5) as f64, (i / 5) as f64, 0.))
            .collect();
        let mut f: Vec<_> = (0..20)
            .filter(|&i| i % 5 < 4 && i != 6 && i != 12)
            .map(|i| [i, i + 1, i + 6, i + 5].map(Corner::New).to_vec())
            .collect();
        let before = f.clone();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|q| q,
            |_, _| true,
        );
        assert_eq!(f, before);
    }

    #[test]
    fn isolated_patch_is_never_sent_to_the_fill_solver() {
        let (mut p, mut f) = plate();
        f.truncate(2);
        let before = f.clone();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|_| panic!("exterior projection"),
            |_, _| panic!("exterior support"),
        );
        assert_eq!(f, before);
    }

    #[test]
    fn duplicate_perimeter_overrides_apparent_hole_winding() {
        let (mut p, mut f) = plate();
        let exposed = HashSet::from(
            [(5, 6), (6, 10), (9, 10), (5, 9)].map(|(x, y)| (Corner::New(x), Corner::New(y))),
        );
        let before = f.clone();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins {
                exposed,
                ..Default::default()
            },
            &|q| q,
            |_, _| true,
        );
        assert_eq!(f, before);
    }
    #[test]
    fn preserves_source_opening_and_unsupported_gap() {
        let (mut p, f) = plate();
        for supported in [false, true] {
            let mut out = f.clone();
            let border = if supported {
                vec![(p[5], p[6])]
            } else {
                vec![]
            };
            repair_gaps(
                &mut out,
                &mut p,
                &|_| unreachable!(),
                &border,
                &PatchOrigins::default(),
                &|q| q,
                |_, _| supported,
            );
            assert_eq!(out, f);
        }
    }
    #[test]
    fn subdivided_rim_reuses_every_midpoint_and_commits_only_on_success() {
        let mut p: Vec<_> = (0..25)
            .map(|i| DVec3::new((i % 5) as f64, (i / 5) as f64, 0.))
            .collect();
        let mut f: Vec<_> = (0..20)
            .filter(|&i| i % 5 < 4 && (i % 5 == 0 || i % 5 == 3 || i / 5 == 0 || i / 5 == 3))
            .map(|i| [i, i + 1, i + 6, i + 5].map(Corner::New).to_vec())
            .collect();
        let before = f.clone();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|q| q,
            |_, _| false,
        );
        assert_eq!(p.len(), 25);
        assert_eq!(f, before);
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|q| q,
            |_, _| true,
        );
        assert_eq!(loops(&f).iter().map(Vec::len).collect::<Vec<_>>(), [16]);
        assert_eq!(f.len(), 16);
        assert_eq!(p.len(), 26);
    }
    #[test]
    fn constrained_search_replaces_an_unavailable_diagonal() {
        let points: Vec<_> = (0..6)
            .map(|i| {
                let t = i as f64 * std::f64::consts::TAU / 6.;
                DVec3::new(t.cos(), t.sin(), 0.)
            })
            .collect();
        let solve = |blocked: Option<[u32; 4]>| {
            super::super::flow_extract::rim_quads(points.clone(), vec![-DVec3::Z; 6], |q| {
                Some(q) != blocked
            })
        };
        let initial = solve(None);
        assert_eq!(initial.len(), 2);
        let alternate = solve(Some(initial[0]));
        assert_eq!(alternate.len(), 2);
        assert!(!alternate.contains(&initial[0]));
    }

    #[test]
    fn refuses_crossing_surface() {
        let (mut p, mut f) = plate();
        p.extend([
            DVec3::new(1.5, 1.5, -1.),
            DVec3::new(1.5, 1.5, 1.),
            DVec3::new(1.7, 1.7, 0.),
        ]);
        f.push(vec![Corner::New(16), Corner::New(17), Corner::New(18)]);
        let before = f.clone();
        repair_gaps(
            &mut f,
            &mut p,
            &|_| unreachable!(),
            &[],
            &PatchOrigins::default(),
            &|q| q,
            |_, _| true,
        );
        assert_eq!(f, before);
    }
}
