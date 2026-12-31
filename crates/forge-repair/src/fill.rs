//! MeshForge — Fill, Fuse's hole filling | v1.0.0 | Thursday 31 December 2026
//!
//! Closes holes (production notes §2 item 21, §4.6), over the whole mesh or
//! only those whose ring lies inside given boxes (the selected faults'
//! areas). **Flat** fill: each hole is closed with triangles over its own
//! ring of points; no point is added. **Faired** fill (0.0.25) then
//! refines that patch until its edges match the mesh round it and moves
//! the new points so the patch carries on the surface ([`crate::fair`],
//! Liepa's refining and fairing); no point of the mesh moves.
//!
//! **Rings:** the open edges, at welded places as the Inspector finds them
//! ([`RawMesh::coincident_groups`]), are walked into rings, each the way
//! new faces must be wound to match the faces round the hole. A ring that
//! passes through one point twice is cut there into simple rings.
//!
//! **Triangulation:** Liepa's method (P. Liepa, "Filling Holes in Meshes",
//! Symposium on Geometry Processing 2003), in 3D, by dynamic programming
//! over the ring: of every way to triangulate it, the one whose worst bend
//! between neighbouring faces (the new ones and those round the hole) is
//! smallest, then whose area is smallest. A triangle that would repeat an
//! edge the mesh already has is never used, so filling cannot make an
//! over-shared edge. Cost grows with the cube of the ring's length; rings
//! over [`MAX_RING`] points are left open, as are rings no triangulation
//! fits.
//!
//! **Opening the rim** (0.0.21, production notes §6.2 item 40): where a
//! face round the hole turns back over it, every fill folds against that
//! face. Such a rim face is removed, its other points join the ring, and
//! the larger ring is filled again (a rim triangle on two sides of the
//! ring, an ear, takes its middle point out of the ring instead), for at
//! most [`MAX_ROUNDS`] rounds, until
//! no new face folds against the rim (past
//! [`FOLD_DEGREES`](crate::inspect::FOLD_DEGREES)). A rim face opens only
//! when every other side of it has one other face and none of its other
//! points is on a hole, so opening cannot make a bowtie, an open edge or a
//! loose piece. A hole whose rim cannot be opened, or that has not settled
//! by the last round, keeps its first fill and is counted. Which holes are
//! filled is judged on the hole as found, before any rim is opened.
//!
//! Sides are found by sorting, not by a map per edge (§2 item 9); geometry
//! in `f64`. The result is an [`Edit`] for the undo history: rim faces
//! removed, new faces added at the end.

use crate::inspect::FOLD_DEGREES;
use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Most points in a ring filled.
pub const MAX_RING: usize = 1000;
/// Most rounds of opening the rim per hole.
pub const MAX_ROUNDS: usize = 8;
/// The Max Hole Size by default, in mm (Overwatch, Monday 2 November 2026):
/// Select All takes holes no bigger than this.
pub const DEFAULT_MAX_HOLE: f64 = 0.1;

/// What [`fill`] did.
#[derive(Debug, Default)]
pub struct Filled {
    /// The edit: rim faces removed, new faces added.
    pub edit: Edit,
    /// Rings left open: too long, or no triangulation fits.
    pub left: usize,
    /// Rim faces removed so the fill would not fold.
    pub opened: usize,
    /// Holes filled that still fold against their rim: it could not be
    /// opened, or had not settled by the last round.
    pub folded: usize,
    /// Points added inside the patches (Faired only).
    pub points: usize,
}

/// Fills `mesh`'s holes: all of them with `None`, else only those whose
/// ring lies inside a box of `regions`; `faired` refines and fairs each
/// patch.
pub fn fill(mesh: &RawMesh, regions: Option<&[(DVec3, DVec3)]>, faired: bool) -> Filled {
    let (place, places) = mesh.coincident_groups();
    let mut at = vec![0u32; places];
    for (i, &g) in place.iter().enumerate().rev() {
        at[g as usize] = i as u32;
    }
    let pos = |g: u32| {
        let q = mesh.positions()[at[g as usize] as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let key = |a: u32, b: u32| (u64::from(a.min(b)) << 32) | u64::from(a.max(b));
    let corners = |f: u32| -> Vec<u32> {
        mesh.face(f as usize)
            .iter()
            .map(|&v| place[v as usize])
            .collect()
    };

    // Every live face's area vector, and every side of every live face: its
    // key, its ends in the face's winding, and the face.
    let mut normal = vec![DVec3::ZERO; mesh.face_count()];
    let mut sides: Vec<(u64, u32, u32, u32)> = Vec::new();
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c = corners(f as u32);
        normal[f] = (1..c.len() - 1)
            .map(|i| (pos(c[i]) - pos(c[0])).cross(pos(c[i + 1]) - pos(c[0])))
            .sum();
        for k in 0..c.len() {
            let (a, b) = (c[k], c[(k + 1) % c.len()]);
            if a != b {
                sides.push((key(a, b), a, b, f as u32));
            }
        }
    }
    sides.sort_unstable_by_key(|s| s.0);
    let run = |k: u64| {
        let first = sides.partition_point(|s| s.0 < k);
        sides[first..].iter().take_while(move |s| s.0 == k)
    };

    // For Faired: every side by its higher place too, so a point's edges
    // can be found from either end.
    let by_high: Vec<(u32, u32, u32)> = if faired {
        let mut v: Vec<(u32, u32, u32)> = sides
            .iter()
            .map(|s| (s.0 as u32, (s.0 >> 32) as u32, s.3))
            .collect();
        v.sort_unstable();
        v
    } else {
        Vec::new()
    };
    // The places joined to `g` by an edge of a face still there.
    let neighbours = |g: u32, gone: &[bool]| -> Vec<u32> {
        let low = u64::from(g) << 32;
        let first = sides.partition_point(|s| s.0 < low);
        let mut near: Vec<u32> = sides[first..]
            .iter()
            .take_while(|s| s.0 >> 32 == u64::from(g))
            .filter(|s| !gone[s.3 as usize])
            .map(|s| s.0 as u32)
            .collect();
        let first = by_high.partition_point(|h| h.0 < g);
        near.extend(
            by_high[first..]
                .iter()
                .take_while(|h| h.0 == g)
                .filter(|h| !gone[h.2 as usize])
                .map(|h| h.1),
        );
        near.sort_unstable();
        near.dedup();
        near
    };

    // The hole's sides, wound the way new faces go: against the face's.
    let mut hole: Vec<(u32, u32, u32)> = sides
        .chunk_by(|x, y| x.0 == y.0)
        .filter(|run| run.len() == 1)
        .map(|run| (run[0].2, run[0].1, run[0].3))
        .collect();
    hole.sort_unstable_by_key(|h| h.0);
    // Points on a hole: a rim face opens only away from them.
    let mut on_hole = vec![false; places];
    for h in &hole {
        on_hole[h.0 as usize] = true;
    }

    // Walk the hole's sides into rings of (point, face beyond the side to
    // the next point), cutting out a loop wherever the walk comes back to a
    // point already on it.
    let mut used = vec![false; hole.len()];
    let mut rings: Vec<Vec<(u32, u32)>> = Vec::new();
    for start in 0..hole.len() {
        if used[start] {
            continue;
        }
        let mut path: Vec<(u32, u32)> = Vec::new();
        let mut e = start;
        loop {
            used[e] = true;
            let (from, to, f) = hole[e];
            path.push((from, f));
            if let Some(k) = path.iter().position(|p| p.0 == to) {
                rings.push(path.split_off(k));
                if path.is_empty() {
                    break;
                }
            }
            // The next unused side from `to`.
            let first = hole.partition_point(|h| h.0 < to);
            match (first..hole.len())
                .take_while(|&i| hole[i].0 == to)
                .find(|&i| !used[i])
            {
                Some(next) => e = next,
                None => break,
            }
        }
    }
    drop(hole);

    let inside = |q: DVec3| {
        regions.is_none_or(|boxes| {
            boxes.iter().any(|(lo, hi)| {
                let slack = DVec3::splat(1e-6 * (1.0 + (*hi - *lo).length()));
                q.cmpge(*lo - slack).all() && q.cmple(*hi + slack).all()
            })
        })
    };
    // A chord repeating an edge of a face still there would over-share it;
    // the edges of faces opened are free.
    let fill_ring = |ring: &[(u32, u32)], gone: &[bool], opened: &[u32]| {
        let points: Vec<DVec3> = ring.iter().map(|r| pos(r.0)).collect();
        let outside: Vec<DVec3> = ring.iter().map(|r| normal[r.1 as usize]).collect();
        let exists = |i: usize, k: usize| {
            run(key(ring[i].0, ring[k].0)).any(|s| !gone[s.3 as usize] && !opened.contains(&s.3))
        };
        (ring.len() <= MAX_RING)
            .then(|| triangulate(&points, &outside, exists))
            .flatten()
    };
    let fold = FOLD_DEGREES.to_radians();
    let mut gone = vec![false; mesh.face_count()];
    let mut out = Filled::default();
    for ring in rings {
        if ring.len() < 3 || !ring.iter().all(|r| inside(pos(r.0))) {
            continue;
        }
        let Some(first) = fill_ring(&ring, &gone, &[]) else {
            out.left += 1;
            continue;
        };
        let (mut cur, mut tris) = (ring.clone(), first.clone());
        let mut opened: Vec<u32> = Vec::new();
        let mut settled = false;
        for round in 0..=MAX_ROUNDS {
            let points: Vec<DVec3> = cur.iter().map(|r| pos(r.0)).collect();
            let rim = folding_sides(&points, &tris, |i| normal[cur[i].1 as usize], fold);
            if rim.is_empty() {
                settled = true;
                break;
            }
            if round == MAX_ROUNDS {
                break;
            }
            // Open from the end of the ring back, so earlier indices hold.
            let mut opens = true;
            for &i in rim.iter().rev() {
                let f = cur[i].1;
                if opened.contains(&f) {
                    continue;
                }
                let (a, b) = (cur[i].0, cur[(i + 1) % cur.len()].0);
                // The rim face's points from `a` on, in its winding, end at
                // `b`; the others go into the ring between them.
                let c = corners(f);
                let Some(s) = c.iter().position(|&x| x == a) else {
                    opens = false;
                    break;
                };
                let others: Vec<u32> = (1..c.len() - 1).map(|k| c[(s + k) % c.len()]).collect();
                if c[(s + c.len() - 1) % c.len()] != b {
                    opens = false;
                    break;
                }
                // The one other face on the side from `x` to `y`.
                let beyond = |x: u32, y: u32| {
                    let mut others = run(key(x, y))
                        .map(|s| s.3)
                        .filter(|&g| g != f && !gone[g as usize] && !opened.contains(&g));
                    match (others.next(), others.next()) {
                        (Some(g), None) => Some(g),
                        _ => None,
                    }
                };
                // An ear: a rim triangle on two sides of the ring. Opening it
                // takes its middle point out of the ring; the ring is walked
                // again before anything else opens, as indices shift.
                let n = cur.len();
                let (after, before) = (cur[(i + 2) % n].0, cur[(i + n - 1) % n].0);
                if let [x] = others[..]
                    && n > 3
                    && (x == after || x == before)
                {
                    let ear = if x == after {
                        beyond(a, x).map(|g| (i, (i + 1) % n, g))
                    } else {
                        beyond(x, b).map(|g| ((i + n - 1) % n, i, g))
                    };
                    let Some((keep, drop, g)) = ear else {
                        opens = false;
                        break;
                    };
                    opened.push(f);
                    cur[keep].1 = g;
                    cur.remove(drop);
                    break;
                }
                let fresh = |x: &u32| {
                    !on_hole[*x as usize] && !cur.iter().any(|r| r.0 == *x) && *x != a && *x != b
                };
                if !others.iter().all(fresh) {
                    opens = false;
                    break;
                }
                // Each other side must have exactly one other face.
                let chain: Vec<u32> = std::iter::once(a)
                    .chain(others.iter().copied())
                    .chain([b])
                    .collect();
                let beyond: Vec<Option<u32>> =
                    chain.windows(2).map(|w| beyond(w[0], w[1])).collect();
                if beyond.iter().any(Option::is_none) {
                    opens = false;
                    break;
                }
                opened.push(f);
                let new: Vec<(u32, u32)> = chain[..chain.len() - 1]
                    .iter()
                    .zip(beyond.into_iter().flatten())
                    .map(|(&x, g)| (x, g))
                    .collect();
                cur.splice(i..=i, new);
            }
            match opens.then(|| fill_ring(&cur, &gone, &opened)).flatten() {
                Some(t) => tris = t,
                None => break,
            }
        }
        if settled {
            for &f in &opened {
                gone[f as usize] = true;
            }
            for r in &cur {
                on_hole[r.0 as usize] = true;
            }
            out.opened += opened.len();
            out.edit.removed.extend(opened);
        } else {
            (cur, tris) = (ring, first);
            out.folded += 1;
        }
        if !faired {
            out.edit.added_faces.extend(
                tris.into_iter()
                    .map(|t| t.iter().map(|&i| at[cur[i].0 as usize]).collect()),
            );
            continue;
        }
        // Faired: each ring point's size and its neighbours beyond the ring.
        let n = cur.len();
        let ring: Vec<DVec3> = cur.iter().map(|r| pos(r.0)).collect();
        let mut size = Vec::with_capacity(n);
        let mut beyond = Vec::with_capacity(n);
        for i in 0..n {
            let g = cur[i].0;
            let near = neighbours(g, &gone);
            let mean = if near.is_empty() {
                ((ring[(i + 1) % n] - ring[i]).length()
                    + (ring[(i + n - 1) % n] - ring[i]).length())
                    / 2.0
            } else {
                near.iter()
                    .map(|&u| (pos(u) - ring[i]).length())
                    .sum::<f64>()
                    / near.len() as f64
            };
            size.push(mean);
            // The ring's own neighbours are the patch's; the rest are fixed.
            let (before, after) = (cur[(i + n - 1) % n].0, cur[(i + 1) % n].0);
            beyond.push(
                near.into_iter()
                    .filter(|&u| u != before && u != after)
                    .map(&pos)
                    .collect::<Vec<_>>(),
            );
        }
        let exists = |i: usize, k: usize| run(key(cur[i].0, cur[k].0)).any(|s| !gone[s.3 as usize]);
        let patch = crate::fair::refine_and_fair(&ring, &size, &beyond, tris, exists);
        let base = (mesh.vertex_count() + out.edit.added_points.len()) as u32;
        out.points += patch.points.len();
        out.edit.added_points.extend(
            patch
                .points
                .iter()
                .map(|q| [q.x as f32, q.y as f32, q.z as f32]),
        );
        out.edit
            .added_faces
            .extend(patch.triangles.into_iter().map(|t| {
                t.iter()
                    .map(|&i| {
                        if i < n {
                            at[cur[i].0 as usize]
                        } else {
                            base + (i - n) as u32
                        }
                    })
                    .collect()
            }));
    }
    out
}

/// The ring sides (by the index of the point they start at) where the fill
/// `tris` of the ring `p` folds past `fold` radians against the face
/// beyond, whose area vector `outside` gives.
fn folding_sides(
    p: &[DVec3],
    tris: &[[usize; 3]],
    outside: impl Fn(usize) -> DVec3,
    fold: f64,
) -> Vec<usize> {
    let n = p.len();
    let mut rim: Vec<usize> = tris
        .iter()
        .flat_map(|&[i, m, k]| {
            let t = (p[m] - p[i]).cross(p[k] - p[i]);
            [(i, m), (m, k), (k, i)]
                .into_iter()
                .filter(move |&(a, b)| b == (a + 1) % n)
                .map(move |(a, _)| (a, t))
        })
        .filter(|&(a, t)| bend(t, outside(a)) > fold)
        .map(|(a, _)| a)
        .collect();
    rim.sort_unstable();
    rim.dedup();
    rim
}

/// A triangulation's cost: its worst bend (radians), then its area.
type Cost = (f64, f64);

/// Whether `a` is cheaper than `b`.
fn cheaper(a: Cost, b: Cost) -> bool {
    if (a.0 - b.0).abs() > 1e-9 {
        a.0 < b.0
    } else {
        a.1 < b.1
    }
}

/// The angle between two faces' normals; a degenerate face is the worst.
pub(crate) fn bend(a: DVec3, b: DVec3) -> f64 {
    let (a, b) = (a.normalize_or_zero(), b.normalize_or_zero());
    if a == DVec3::ZERO || b == DVec3::ZERO {
        std::f64::consts::PI
    } else {
        a.dot(b).clamp(-1.0, 1.0).acos()
    }
}

/// Liepa's triangulation of the ring `p` (wound as the new faces go), where
/// `outside[i]` is the normal of the face beyond the side from point `i` to
/// the next, and `exists(i, k)` says the mesh already has an edge between
/// points `i` and `k`. Returns triangles by ring index, or `None` if none
/// fits.
pub(crate) fn triangulate(
    p: &[DVec3],
    outside: &[DVec3],
    exists: impl Fn(usize, usize) -> bool,
) -> Option<Vec<[usize; 3]>> {
    let n = p.len();
    let at = |i: usize, k: usize| i * n + k;
    let normal = |i: usize, m: usize, k: usize| (p[m] - p[i]).cross(p[k] - p[i]);
    let mut cost: Vec<Option<Cost>> = vec![None; n * n];
    let mut apex = vec![usize::MAX; n * n];
    for i in 0..n - 1 {
        cost[at(i, i + 1)] = Some((0.0, 0.0));
    }
    for span in 2..n {
        for i in 0..n - span {
            let k = i + span;
            // A chord repeating a mesh edge would over-share it.
            let closing = i == 0 && k == n - 1;
            if !closing && exists(i, k) {
                continue;
            }
            let mut best: Option<Cost> = None;
            for m in i + 1..k {
                let (Some(left), Some(right)) = (cost[at(i, m)], cost[at(m, k)]) else {
                    continue;
                };
                let t = normal(i, m, k);
                let beyond = |a: usize, b: usize| {
                    if b == a + 1 {
                        outside[a]
                    } else {
                        normal(a, apex[at(a, b)], b)
                    }
                };
                let mut worst = left.0.max(right.0);
                worst = worst.max(bend(t, beyond(i, m))).max(bend(t, beyond(m, k)));
                if closing {
                    worst = worst.max(bend(t, outside[n - 1]));
                }
                let c = (worst, left.1 + right.1 + 0.5 * t.length());
                if best.is_none_or(|b| cheaper(c, b)) {
                    best = Some(c);
                    apex[at(i, k)] = m;
                }
            }
            cost[at(i, k)] = best;
        }
    }
    cost[at(0, n - 1)]?;
    let mut out = Vec::with_capacity(n - 2);
    let mut stack = vec![(0, n - 1)];
    while let Some((i, k)) = stack.pop() {
        if k < i + 2 {
            continue;
        }
        let m = apex[at(i, k)];
        out.push([i, m, k]);
        stack.push((i, m));
        stack.push((m, k));
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspect::{Kind, Values, inspect};
    use forge_mesh::history::History;

    fn closed(m: &RawMesh) -> bool {
        let r = inspect(m, &Values::default());
        [
            Kind::OpenEdges,
            Kind::OverSharedEdges,
            Kind::NonManifoldPoints,
            Kind::FlippedNormals,
        ]
        .iter()
        .all(|&k| r.count(k).0 == 0)
    }

    #[test]
    fn a_square_hole_closes_wound_with_its_neighbours() {
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        assert!(closed(&m));
        m.set_removed(0, true);
        assert!(!closed(&m));
        let original = m.clone();
        let filled = fill(&m, None, false);
        assert_eq!((filled.edit.added_faces.len(), filled.left), (2, 0));
        let mut h = History::default();
        h.apply(&mut m, filled.edit);
        assert!(closed(&m));
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    /// An octahedron round the Z axis, its top at point 0.
    fn octahedron() -> RawMesh {
        let mut m = RawMesh::new("octahedron");
        for p in [
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, -1.0],
        ] {
            m.add_vertex(p);
        }
        for f in [
            [0, 1, 2],
            [0, 2, 3],
            [0, 3, 4],
            [0, 4, 1],
            [5, 2, 1],
            [5, 3, 2],
            [5, 4, 3],
            [5, 1, 4],
        ] {
            m.add_face(&f);
        }
        m
    }

    #[test]
    fn a_ring_through_one_point_twice_is_cut_in_two() {
        let mut m = octahedron();
        assert!(closed(&m));
        // Two faces meeting only at the top.
        m.set_removed(0, true);
        m.set_removed(2, true);
        let filled = fill(&m, None, false);
        assert_eq!((filled.edit.added_faces.len(), filled.left), (2, 0));
        History::default().apply(&mut m, filled.edit);
        assert!(closed(&m));
    }

    #[test]
    fn only_holes_inside_the_regions_fill() {
        let mut m = octahedron();
        m.set_removed(4, true);
        m.set_removed(2, true);
        let low = (DVec3::new(-2.0, -2.0, -1.5), DVec3::new(2.0, 2.0, 0.5));
        let filled = fill(&m, Some(&[low]), false);
        assert_eq!(filled.edit.added_faces.len(), 1, "the bottom hole only");
        assert!(
            fill(&forge_mesh::test_meshes::quad_box(1.0), None, false)
                .edit
                .is_empty()
        );
    }

    #[test]
    fn a_long_hole_takes_the_flattest_triangles() {
        // A bent ring of six points: the fill follows the bend rather than
        // cutting across it.
        let p: Vec<DVec3> = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.5],
            [2.0, 1.0, 0.5],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]
        .iter()
        .map(|q| DVec3::from_array(*q))
        .collect();
        let up = vec![DVec3::Z; 6];
        let t = triangulate(&p, &up, |_, _| false).unwrap();
        assert_eq!(t.len(), 4);
        // The fold line 1–4 is used: no triangle spans from x = 0 to x = 2.
        assert!(t.iter().all(|t| {
            let xs: Vec<f64> = t.iter().map(|&i| p[i].x).collect();
            xs.iter().cloned().fold(f64::MIN, f64::max)
                - xs.iter().cloned().fold(f64::MAX, f64::min)
                < 1.5
        }));
        // A chord the mesh already has is never used.
        assert!(
            triangulate(&p[..4], &up[..4], |i, k| (i, k) == (0, 2)
                || (i, k) == (1, 3))
            .is_none()
        );
    }

    #[test]
    fn a_rim_face_turned_back_over_the_hole_is_opened() {
        // A square hole in a flat sheet; the face beyond its first side is a
        // flap turned back over the hole, so any flat fill folds against it.
        let mut m = RawMesh::new("flap");
        for p in [
            [0.0, 0.0, 0.0],  // 0 a
            [1.0, 0.0, 0.0],  // 1 b
            [1.0, 1.0, 0.0],  // 2 c
            [0.0, 1.0, 0.0],  // 3 d
            [0.5, 0.6, 0.01], // 4 the flap's tip, over the hole
            [0.5, -1.0, 0.0], // 5
            [2.0, 0.5, 0.0],  // 6
            [0.5, 2.0, 0.0],  // 7
            [-1.0, 0.5, 0.0], // 8
        ] {
            m.add_vertex(p);
        }
        for f in [
            [1, 0, 4], // the flap
            [4, 0, 5],
            [1, 4, 5],
            [2, 1, 6],
            [3, 2, 7],
            [0, 3, 8],
            [6, 1, 5],
            [5, 0, 8],
            [2, 6, 7],
            [3, 7, 8],
        ] {
            m.add_face(&f);
        }
        let values = Values::default();
        let before = inspect(&m, &values);
        assert_eq!(before.count(Kind::NonManifoldPoints).0, 0);
        assert!(before.count(Kind::FoldedFaces).0 > 0);
        let square = (DVec3::new(-0.1, -0.1, -1.0), DVec3::new(1.1, 1.1, 1.0));
        let filled = fill(&m, Some(&[square]), false);
        assert_eq!((filled.opened, filled.folded, filled.left), (1, 0, 0));
        assert_eq!(filled.edit.removed, vec![0]);
        History::default().apply(&mut m, filled.edit);
        let after = inspect(&m, &values);
        assert_eq!(after.count(Kind::FoldedFaces).0, 0);
        assert_eq!(after.count(Kind::NonManifoldPoints).0, 0);
        // Only the sheet's outer edge is open.
        assert_eq!(after.count(Kind::OpenEdges), (1, 4));
    }

    #[test]
    fn a_faired_patch_brings_back_the_sphere() {
        let mut m = forge_mesh::test_meshes::holed_sphere(20.0);
        let flat = fill(&m, None, false);
        let faired = fill(&m, None, true);
        assert_eq!((flat.left, faired.left), (0, 0));
        assert!(faired.points > 10, "{}", faired.points);
        // How far the patch strays from the sphere: flat, by its triangles'
        // middles; faired, by its points and its triangles' middles.
        let at = |e: &Edit, v: u32| {
            let n = m.vertex_count();
            let q = if (v as usize) < n {
                m.positions()[v as usize]
            } else {
                e.added_points[v as usize - n]
            };
            DVec3::from_array(q.map(f64::from))
        };
        let stray = |e: &Edit| {
            e.added_faces
                .iter()
                .flat_map(|f| {
                    let p: Vec<DVec3> = f.iter().map(|&v| at(e, v)).collect();
                    let mid = (p[0] + p[1] + p[2]) / 3.0;
                    p.into_iter().chain([mid])
                })
                .map(|q| (q.length() - 10.0).abs())
                .fold(0.0, f64::max)
        };
        let (s_flat, s_faired) = (stray(&flat.edit), stray(&faired.edit));
        // A bi-Laplacian patch falls short of a sphere over so large a cap
        // (a sixth of the sphere, 5 mm high): about 0.38 of flat's stray.
        assert!(s_faired < 0.45 * s_flat, "flat {s_flat}, faired {s_faired}");
        // The patch's edges match the mesh round it (about 1.3 mm here).
        let longest = faired
            .edit
            .added_faces
            .iter()
            .flat_map(|f| {
                (0..3).map(|k| (at(&faired.edit, f[k]) - at(&faired.edit, f[(k + 1) % 3])).length())
            })
            .fold(0.0, f64::max);
        assert!(longest < 3.0, "{longest}");
        let original = m.clone();
        let mut h = History::default();
        h.apply(&mut m, faired.edit);
        assert!(closed(&m));
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn a_faired_patch_in_a_flat_sheet_stays_flat() {
        // A flat grid, 1 mm squares, with a 4 × 4 block cut from its middle.
        let mut m = RawMesh::new("sheet");
        let n = 12;
        for y in 0..=n {
            for x in 0..=n {
                m.add_vertex([x as f32, y as f32, 0.0]);
            }
        }
        let v = |x: usize, y: usize| (y * (n + 1) + x) as u32;
        for y in 0..n {
            for x in 0..n {
                if (4..8).contains(&x) && (4..8).contains(&y) {
                    continue;
                }
                m.add_face(&[v(x, y), v(x + 1, y), v(x + 1, y + 1)]);
                m.add_face(&[v(x, y), v(x + 1, y + 1), v(x, y + 1)]);
            }
        }
        let hole = (DVec3::new(3.5, 3.5, -1.0), DVec3::new(8.5, 8.5, 1.0));
        let faired = fill(&m, Some(&[hole]), true);
        assert!(faired.points > 0);
        assert!(faired.edit.added_points.iter().all(|q| q[2].abs() < 1e-6));
        History::default().apply(&mut m, faired.edit);
        let r = inspect(&m, &Values::default());
        assert_eq!(r.count(Kind::OverSharedEdges).0, 0);
        assert_eq!(r.count(Kind::NonManifoldPoints).0, 0);
        assert_eq!(r.count(Kind::FlippedNormals).0, 0);
        // Only the sheet's own edge is open.
        assert_eq!(r.count(Kind::OpenEdges).0, 1);
    }
}
