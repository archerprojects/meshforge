//! MeshForge — Improve Triangles, Folded Faces and Needles | v1.0.0 | Thursday 31 December 2026
//!
//! Unfolds Folded Faces (production notes §2 item 21, §4.12, §4.20): two
//! faces on an edge whose normals are more than
//! [`FOLD_DEGREES`](crate::inspect::FOLD_DEGREES) apart. It comes after
//! Fill and before Resolve Self-Intersections in the order of the fixes
//! (Overwatch, Tuesday 3 November 2026), as most self-intersections left
//! after Fill are folds. Needle Triangles too (0.0.26); Make Planar Faces
//! comes later.
//!
//! * **Turn:** a folded edge between two triangles is turned to the quad's
//!   other diagonal, when that leaves fewer folds on the five edges round
//!   it and the surface moves no further than the Fold Distance. No point
//!   moves.
//! * **Move:** then a point of a folded face moves to the middle of its
//!   neighbours, when that leaves fewer folds on the faces round it and the
//!   point stays within the Fold Distance of where it was before the step
//!   (0.0.27: measured from there, so passes cannot add up past it). Spikes
//!   folded back on themselves go this way.
//!
//! * **Needles** (0.0.26, Overwatch): a triangle whose longest edge is more
//!   than the Needle Ratio times its shortest is found as the Inspector
//!   finds it; its shortest edge collapses to its middle only where half
//!   that edge is within the **Needle Distance**, so the surface moves no
//!   further. The ratio only finds; the distance decides what changes, so
//!   a scan's tiny needles go and a design's long thin strips stay. The
//!   collapse is Degenerate's (`crate::degenerate`, with its guards), and
//!   must not add a fold round the edge.
//!
//! Nothing is done that would repeat an edge; edges with more or fewer than
//! two faces, or faces wound the same way (Flipped Normals), are left. Each
//! part repeats on its own result (at most [`MAX_PASSES`] passes each) until
//! nothing changes; each face or point takes part in one change per pass.
//!
//! Points at exactly one place count as one, as the Inspector takes them
//! ([`RawMesh::coincident_groups`]), and move together; edges and faces
//! round a point are found by sorting, not by a map per element (§2 item
//! 9); geometry in `f64`.
//!
//! The result is one [`Edit`] for the undo history: points moved, faces
//! removed, faces added.

use crate::inspect::FOLD_DEGREES;
use forge_geom::DVec3;
use forge_mesh::history::{Edit, History};
use forge_mesh::raw::RawMesh;

/// The Fold Distance offered first, in mm (Overwatch, Tuesday 3 November
/// 2026): every move on the scan test models is within it.
pub const DEFAULT_DISTANCE: f64 = 0.05;
/// The Needle Distance offered first, in mm (Overwatch, Tuesday 3 November
/// 2026).
pub const DEFAULT_NEEDLE_DISTANCE: f64 = 0.01;
/// Most passes of each part.
pub const MAX_PASSES: usize = 8;

/// What [`improve`] did.
#[derive(Debug, Default)]
pub struct Improved {
    /// The edit: points moved, faces removed, faces added.
    pub edit: Edit,
    /// Edges turned.
    pub turned: usize,
    /// Points moved (each place counted once per move).
    pub moved: usize,
    /// Folded edges left inside the regions.
    pub left: usize,
    /// Needles collapsed.
    pub collapsed: usize,
    /// Needles left inside the regions.
    pub needles_left: usize,
}

/// How far Improve Triangles may go.
#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// The Fold Distance, mm.
    pub fold: f64,
    /// The Needle Distance, mm.
    pub needle: f64,
    /// The Needle Ratio that finds needles.
    pub ratio: f64,
}

/// Unfolds `mesh`'s Folded Faces and collapses its needles within the
/// `limits`: everywhere with `None`, else only faults whose points lie
/// inside a box of `regions`.
pub fn improve(mesh: &RawMesh, limits: Limits, regions: Option<&[(DVec3, DVec3)]>) -> Improved {
    let distance = limits.fold;
    let mut work = mesh.clone();
    let mut out = Improved::default();
    for _ in 0..MAX_PASSES {
        let (edit, count) = turn_pass(&work, distance, regions);
        if count == 0 {
            break;
        }
        out.turned += count;
        History::default().apply(&mut work, edit);
    }
    for _ in 0..MAX_PASSES {
        let (moves, count) = move_pass(&work, mesh, distance, regions);
        if count == 0 {
            break;
        }
        out.moved += count;
        for (i, p) in moves {
            work.set_position(i as usize, p);
        }
    }
    for _ in 0..MAX_PASSES {
        let (edit, count) = needle_pass(&work, mesh, limits, regions);
        if count == 0 {
            break;
        }
        out.collapsed += count;
        History::default().apply(&mut work, edit);
    }
    let view = View::new(&work);
    out.left = view.folds(regions).len();
    out.needles_left = needles(&work, limits.ratio, regions).len();
    out.edit = difference(mesh, &work);
    out
}

/// The one edit that takes `before` to `after` (an edited copy of it).
fn difference(before: &RawMesh, after: &RawMesh) -> Edit {
    let mut edit = Edit::default();
    for (i, (b, a)) in before.positions().iter().zip(after.positions()).enumerate() {
        if b != a {
            edit.moved.push((i as u32, *b, *a));
        }
    }
    edit.removed = (0..before.face_count())
        .filter(|&f| before.is_live(f) && !after.is_live(f))
        .map(|f| f as u32)
        .collect();
    edit.added_faces = (before.face_count()..after.face_count())
        .filter(|&f| after.is_live(f))
        .map(|f| after.face(f).to_vec())
        .collect();
    edit
}

fn key(a: u32, b: u32) -> u64 {
    (u64::from(a.min(b)) << 32) | u64::from(a.max(b))
}

/// The angle between two faces' normals; a degenerate face is the worst.
fn bend(a: DVec3, b: DVec3) -> f64 {
    let (a, b) = (a.normalize_or_zero(), b.normalize_or_zero());
    if a == DVec3::ZERO || b == DVec3::ZERO {
        std::f64::consts::PI
    } else {
        a.dot(b).clamp(-1.0, 1.0).acos()
    }
}

/// Whether `q` lies inside a box of `regions` (all of space with `None`).
fn inside(q: DVec3, regions: Option<&[(DVec3, DVec3)]>) -> bool {
    regions.is_none_or(|boxes| {
        boxes.iter().any(|(lo, hi)| {
            let slack = DVec3::splat(1e-6 * (1.0 + (*hi - *lo).length()));
            q.cmpge(*lo - slack).all() && q.cmple(*hi + slack).all()
        })
    })
}

/// The distance from `p` to the triangle `a`, `b`, `c` (Ericson, "Real-Time
/// Collision Detection", 5.1.5).
fn to_triangle(p: DVec3, a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length();
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (p - (a + ab * (d1 / (d1 - d3)))).length();
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (p - (a + ac * (d2 / (d2 - d6)))).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        return (p - (b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))))).length();
    }
    let denom = 1.0 / (va + vb + vc);
    (p - (a + ab * (vb * denom) + ac * (vc * denom))).length()
}

/// The mesh as one pass sees it: places, their positions, and what meets
/// at each edge and each place.
struct View<'m> {
    mesh: &'m RawMesh,
    place: Vec<u32>,
    at: Vec<u32>,
    /// Every side of every live face by its two places (lower first), with
    /// the face.
    edges: Vec<(u64, u32)>,
    /// Every live face at every place it has.
    around: Vec<(u32, u32)>,
}

impl<'m> View<'m> {
    fn new(mesh: &'m RawMesh) -> Self {
        let (place, places) = mesh.coincident_groups();
        let mut at = vec![0u32; places];
        for (i, &g) in place.iter().enumerate().rev() {
            at[g as usize] = i as u32;
        }
        let mut edges = Vec::new();
        let mut around = Vec::new();
        for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
            let c = mesh.face(f);
            for k in 0..c.len() {
                let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
                if a != b {
                    edges.push((key(a, b), f as u32));
                }
                around.push((a, f as u32));
            }
        }
        edges.sort_unstable();
        around.sort_unstable();
        around.dedup();
        Self {
            mesh,
            place,
            at,
            edges,
            around,
        }
    }

    fn pos(&self, g: u32) -> DVec3 {
        let q = self.mesh.positions()[self.at[g as usize] as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    }

    fn places(&self, f: u32) -> Vec<u32> {
        self.mesh
            .face(f as usize)
            .iter()
            .map(|&v| self.place[v as usize])
            .collect()
    }

    /// The faces on the edge between places `a` and `b`.
    fn on_edge(&self, a: u32, b: u32) -> impl Iterator<Item = u32> + '_ {
        let k = key(a, b);
        let first = self.edges.partition_point(|e| e.0 < k);
        self.edges[first..]
            .iter()
            .take_while(move |e| e.0 == k)
            .map(|e| e.1)
    }

    /// The faces at place `g`.
    fn at_place(&self, g: u32) -> impl Iterator<Item = u32> + '_ {
        let first = self.around.partition_point(|e| e.0 < g);
        self.around[first..]
            .iter()
            .take_while(move |e| e.0 == g)
            .map(|e| e.1)
    }

    /// Face `f`'s area vector, with each place's position from `pos`.
    fn normal(&self, f: u32, pos: impl Fn(u32) -> DVec3) -> DVec3 {
        let p: Vec<DVec3> = self.places(f).into_iter().map(pos).collect();
        (1..p.len() - 1)
            .map(|i| (p[i] - p[0]).cross(p[i + 1] - p[0]))
            .sum()
    }

    /// Whether face `f` runs from `a` to `b`.
    fn runs(&self, f: u32, a: u32, b: u32) -> bool {
        let c = self.places(f);
        (0..c.len()).any(|k| c[k] == a && c[(k + 1) % c.len()] == b)
    }

    /// The edge between `a` and `b` as a pair of faces wound against each
    /// other, the first running from `a` to `b`; `None` for any other edge.
    fn pair(&self, a: u32, b: u32) -> Option<(u32, u32)> {
        let mut faces = self.on_edge(a, b);
        let (f, g) = (faces.next()?, faces.next()?);
        if faces.next().is_some() {
            return None;
        }
        if self.runs(f, a, b) && self.runs(g, b, a) {
            Some((f, g))
        } else if self.runs(g, a, b) && self.runs(f, b, a) {
            Some((g, f))
        } else {
            None
        }
    }

    /// Every folded edge, by its two places, whose ends lie inside the
    /// regions.
    fn folds(&self, regions: Option<&[(DVec3, DVec3)]>) -> Vec<(u32, u32)> {
        let fold = FOLD_DEGREES.to_radians();
        let mut out = Vec::new();
        for run in self.edges.chunk_by(|x, y| x.0 == y.0) {
            let (a, b) = ((run[0].0 >> 32) as u32, run[0].0 as u32);
            if !inside(self.pos(a), regions) || !inside(self.pos(b), regions) {
                continue;
            }
            if let Some((f, g)) = self.pair(a, b)
                && bend(
                    self.normal(f, |x| self.pos(x)),
                    self.normal(g, |x| self.pos(x)),
                ) > fold
            {
                out.push((a, b));
            }
        }
        out
    }
}

/// One pass of turning folded edges. Returns the edit and how many turned.
fn turn_pass(mesh: &RawMesh, distance: f64, regions: Option<&[(DVec3, DVec3)]>) -> (Edit, usize) {
    let view = View::new(mesh);
    let fold = FOLD_DEGREES.to_radians();
    let pos = |g: u32| view.pos(g);
    let tri = |a: u32, b: u32, c: u32| (pos(b) - pos(a)).cross(pos(c) - pos(a));
    let mut touched = vec![false; mesh.face_count()];
    // Edges made by this pass's turns, so none is made twice.
    let mut made: Vec<u64> = Vec::new();
    let mut edit = Edit::default();
    let mut turned = 0;
    for (a, b) in view.folds(regions) {
        let Some((f, g)) = view.pair(a, b) else {
            continue;
        };
        let (cf, cg) = (view.places(f), view.places(g));
        if touched[f as usize] || touched[g as usize] || cf.len() != 3 || cg.len() != 3 {
            continue;
        }
        // f runs a → b → c, g runs b → a → d.
        let third = |c: &[u32]| c.iter().copied().find(|&x| x != a && x != b);
        let (Some(c), Some(d)) = (third(&cf), third(&cg)) else {
            continue;
        };
        if c == d || view.on_edge(c, d).next().is_some() || made.contains(&key(c, d)) {
            continue;
        }
        // The four edges round the quad, each with the face it belongs to
        // now and after the turn, and the face beyond.
        let (f1, g1) = (tri(a, b, c), tri(b, a, d));
        let (f2, g2) = (tri(c, a, d), tri(d, b, c));
        let mut before = 1;
        let mut after = usize::from(bend(f2, g2) > fold);
        let mut whole = true;
        let mut round: Vec<u32> = Vec::new();
        for (x, y, now, then, own) in [
            (c, a, f1, f2, f),
            (a, d, g1, f2, g),
            (d, b, g1, g2, g),
            (b, c, f1, g2, f),
        ] {
            let mut beyond = view.on_edge(x, y).filter(|&h| h != own);
            match (beyond.next(), beyond.next()) {
                (Some(h), None) if !touched[h as usize] => {
                    round.push(h);
                    let n = view.normal(h, pos);
                    before += usize::from(bend(now, n) > fold);
                    after += usize::from(bend(then, n) > fold);
                }
                _ => whole = false,
            }
        }
        // How far the surface moves: each diagonal's middle from the other
        // pair of triangles.
        let (pa, pb, pc, pd) = (pos(a), pos(b), pos(c), pos(d));
        let old_mid = (pa + pb) * 0.5;
        let new_mid = (pc + pd) * 0.5;
        let moves = to_triangle(old_mid, pc, pa, pd)
            .min(to_triangle(old_mid, pd, pb, pc))
            .max(to_triangle(new_mid, pa, pb, pc).min(to_triangle(new_mid, pb, pa, pd)));
        if !whole || after >= before || moves > distance {
            continue;
        }
        // Each face takes part in one change per pass.
        for h in [f, g].into_iter().chain(round) {
            touched[h as usize] = true;
        }
        made.push(key(c, d));
        edit.removed.extend([f, g]);
        let v = |x: u32| view.at[x as usize];
        edit.added_faces.push(vec![v(c), v(a), v(d)]);
        edit.added_faces.push(vec![v(d), v(b), v(c)]);
        turned += 1;
    }
    (edit, turned)
}

/// One pass of moving folded points to the middle of their neighbours,
/// each kept within `distance` of where it was in `original` (the mesh
/// before the step). Returns each point to move with its new position, and
/// how many places moved.
fn move_pass(
    mesh: &RawMesh,
    original: &RawMesh,
    distance: f64,
    regions: Option<&[(DVec3, DVec3)]>,
) -> (Vec<(u32, [f32; 3])>, usize) {
    let view = View::new(mesh);
    let fold = FOLD_DEGREES.to_radians();
    // Folds on every edge of the faces round `v`, with `v` at `at`.
    let folds_round = |v: u32, at: DVec3| {
        let pos = |g: u32| if g == v { at } else { view.pos(g) };
        let faces: Vec<u32> = view.at_place(v).collect();
        let mut count = 0;
        for &f in &faces {
            let c = view.places(f);
            for k in 0..c.len() {
                let (a, b) = (c[k], c[(k + 1) % c.len()]);
                let Some((p, q)) = view.pair(a, b) else {
                    continue;
                };
                let other = if p == f { q } else { p };
                // A pair inside the fan is counted once.
                if faces.contains(&other) && other < f {
                    continue;
                }
                count += usize::from(bend(view.normal(f, pos), view.normal(other, pos)) > fold);
            }
        }
        count
    };
    let mut points: Vec<u32> = view
        .folds(regions)
        .into_iter()
        .filter_map(|(a, b)| view.pair(a, b))
        .flat_map(|(f, g)| view.places(f).into_iter().chain(view.places(g)))
        .filter(|&g| inside(view.pos(g), regions))
        .collect();
    points.sort_unstable();
    points.dedup();
    let mut near = vec![false; view.at.len()];
    let mut targets: Vec<(u32, DVec3)> = Vec::new();
    for v in points {
        if near[v as usize] {
            continue;
        }
        let mut ring: Vec<u32> = view
            .at_place(v)
            .flat_map(|f| view.places(f))
            .filter(|&g| g != v)
            .collect();
        ring.sort_unstable();
        ring.dedup();
        if ring.is_empty() {
            continue;
        }
        let middle = ring.iter().map(|&g| view.pos(g)).sum::<DVec3>() / ring.len() as f64;
        let old = view.pos(v);
        // Measured from where the point was before the step, not where an
        // earlier pass left it.
        let i = view.at[v as usize] as usize;
        let was = original
            .positions()
            .get(i)
            .map_or(old, |q| DVec3::from_array(q.map(f64::from)));
        if (middle - was).length() > distance || folds_round(v, middle) >= folds_round(v, old) {
            continue;
        }
        near[v as usize] = true;
        for &g in &ring {
            near[g as usize] = true;
        }
        targets.push((v, middle));
    }
    let count = targets.len();
    targets.sort_unstable_by_key(|t| t.0);
    let moves = view
        .place
        .iter()
        .enumerate()
        .filter_map(|(i, &g)| {
            let k = targets.binary_search_by_key(&g, |t| t.0).ok()?;
            let m = targets[k].1;
            Some((i as u32, [m.x as f32, m.y as f32, m.z as f32]))
        })
        .collect();
    (moves, count)
}

/// Every needle inside the regions: its face and its shortest edge's
/// ends, by place, with that edge's length.
fn needles(
    mesh: &RawMesh,
    ratio: f64,
    regions: Option<&[(DVec3, DVec3)]>,
) -> Vec<(u32, u32, u32, f64)> {
    let view = crate::degenerate::View::new(mesh);
    let mut out = Vec::new();
    for f in (0..mesh.face_count() as u32).filter(|&f| mesh.is_live(f as usize)) {
        let c = view.places(f);
        if c.len() != 3 {
            continue;
        }
        let len = |k: usize| (view.pos(c[(k + 1) % 3]) - view.pos(c[k])).length();
        let l = [len(0), len(1), len(2)];
        let k = (0..3).min_by(|&a, &b| l[a].total_cmp(&l[b])).unwrap_or(0);
        let longest = l[0].max(l[1]).max(l[2]);
        let (p, q) = (c[k], c[(k + 1) % 3]);
        if l[k] > 0.0
            && longest / l[k] > ratio
            && inside(view.pos(p), regions)
            && inside(view.pos(q), regions)
        {
            out.push((f, p, q, l[k]));
        }
    }
    out
}

/// One pass of collapsing needles' short edges, each point kept within
/// the Needle Distance of where it was in `original` (the mesh before the
/// step), so passes cannot add up past it. Returns the edit and how many
/// collapsed.
fn needle_pass(
    mesh: &RawMesh,
    original: &RawMesh,
    limits: Limits,
    regions: Option<&[(DVec3, DVec3)]>,
) -> (Edit, usize) {
    let found = needles(mesh, limits.ratio, regions);
    let view = crate::degenerate::View::new(mesh);
    let mut touched = vec![false; mesh.face_count()];
    let mut locked = vec![false; view.at.len()];
    let mut edit = Edit::default();
    let mut count = 0;
    let was = |g: u32| {
        let i = view.at[g as usize] as usize;
        let q = original
            .positions()
            .get(i)
            .copied()
            .unwrap_or(mesh.positions()[i]);
        DVec3::from_array(q.map(f64::from))
    };
    for (_, p, q, length) in found {
        let mid = (view.pos(p) + view.pos(q)) * 0.5;
        if length / 2.0 > limits.needle
            || (mid - was(p)).length() > limits.needle
            || (mid - was(q)).length() > limits.needle
            || adds_fold(&view, p, q)
        {
            continue;
        }
        let before = edit.removed.len();
        crate::degenerate::needle(&view, p, q, &mut touched, &mut locked, &mut edit);
        if edit.removed.len() > before {
            count += 1;
        }
    }
    (edit, count)
}

/// Whether collapsing the edge between places `p` and `q` to its middle
/// would leave more folds on the edges of the faces round it than now.
fn adds_fold(view: &crate::degenerate::View<'_>, p: u32, q: u32) -> bool {
    let fold = FOLD_DEGREES.to_radians();
    let mid = (view.pos(p) + view.pos(q)) * 0.5;
    let on: Vec<u32> = view.on_edge(p, q).collect();
    let mut near: Vec<u32> = view.at_place(p).chain(view.at_place(q)).collect();
    near.sort_unstable();
    near.dedup();
    // Folds now: every edge of the faces round the collapse.
    let count = |collapsed: bool| {
        let map = |g: u32| if collapsed && g == q { p } else { g };
        let pos = |g: u32| {
            if collapsed && (g == p || g == q) {
                mid
            } else {
                view.pos(g)
            }
        };
        let live = |f: &u32| !(collapsed && on.contains(f));
        let mut folds = 0;
        for &f in near.iter().filter(|f| live(f)) {
            let c: Vec<u32> = view.places(f).into_iter().map(map).collect();
            let nf = view.normal(f, pos);
            for k in 0..c.len() {
                let (a, b) = (c[k], c[(k + 1) % c.len()]);
                if a == b {
                    continue;
                }
                // The faces on this edge once collapsed: those on it now,
                // and those on it through `q` when `p` stands for it.
                let mut across: Vec<u32> = view.on_edge(a, b).collect();
                if collapsed {
                    for (x, y) in [(a, b), (b, a)] {
                        if x == p {
                            across.extend(view.on_edge(q, y));
                        }
                    }
                }
                across.sort_unstable();
                across.dedup();
                across.retain(|g| *g != f && live(g));
                if let [g] = across[..]
                    && (!near.contains(&g) || g > f)
                    && bend(nf, view.normal(g, pos)) > fold
                {
                    folds += 1;
                }
            }
        }
        folds
    };
    count(true) > count(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspect::{Kind, Values, inspect};

    /// Limits for folds only: no needle is collapsed.
    fn folds_only(fold: f64) -> Limits {
        Limits {
            fold,
            needle: 0.0,
            ratio: 50.0,
        }
    }

    fn counts(m: &RawMesh) -> (usize, usize, usize, usize) {
        let r = inspect(m, &Values::default());
        (
            r.count(Kind::FoldedFaces).0,
            r.count(Kind::OpenEdges).0,
            r.count(Kind::OverSharedEdges).0,
            r.count(Kind::NonManifoldPoints).0,
        )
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
    fn a_spike_folded_back_moves_within_the_distance() {
        // The top pushed down through the middle: its four faces fold back
        // against the ones below.
        let mut m = octahedron();
        m.set_position(0, [0.05, 0.0, -0.9]);
        assert!(counts(&m).0 > 0);
        let original = m.clone();
        // Too small a distance: nothing moves.
        let none = improve(&m, folds_only(0.01), None);
        assert!(none.edit.moved.is_empty() && none.left > 0);
        let done = improve(&m, folds_only(2.0), None);
        assert!(done.moved > 0 && done.left == 0);
        let mut h = History::default();
        h.apply(&mut m, done.edit);
        assert_eq!(counts(&m), (0, 0, 0, 0));
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn a_folded_edge_turns_to_the_other_diagonal() {
        // A closed pyramid whose top is two triangles on the diagonal B–D,
        // with C inside A, B, D: the triangle B, C, D lies folded back on
        // A, B, D. Turned to A–C, the top lies flat.
        let mut m = RawMesh::new("folded top");
        for p in [
            [0.0, 0.0, 0.0],  // A
            [2.0, 0.0, 0.0],  // B
            [0.5, 0.5, 0.0],  // C
            [0.0, 2.0, 0.0],  // D
            [0.7, 0.7, -1.0], // E, below
        ] {
            m.add_vertex(p);
        }
        for f in [
            [0, 1, 3],
            [1, 2, 3],
            [1, 0, 4],
            [2, 1, 4],
            [3, 2, 4],
            [0, 3, 4],
        ] {
            m.add_face(&f);
        }
        assert_eq!(counts(&m), (1, 0, 0, 0));
        // The turn would move the surface 0.71 mm.
        assert!(improve(&m, folds_only(0.5), None).turned == 0);
        let done = improve(&m, folds_only(1.0), None);
        assert_eq!((done.turned, done.left), (1, 0));
        History::default().apply(&mut m, done.edit);
        assert_eq!(counts(&m), (0, 0, 0, 0));
    }

    #[test]
    fn a_closed_box_is_left_alone() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        let done = improve(&m, folds_only(1.0), None);
        assert!(done.edit.is_empty());
        assert_eq!((done.turned, done.moved, done.left), (0, 0, 0));
    }

    /// A flat strip of triangles 1 mm wide with one needle at its middle:
    /// its two near points `gap` mm apart, on a line across the strip.
    fn needle_strip(gap: f32) -> RawMesh {
        let mut m = RawMesh::new("needle strip");
        // Two rows of points along x; at x = 5 the lower row has a second
        // point `gap` further on.
        let xs_low = [0.0, 2.0, 4.0, 5.0, 5.0 + gap, 6.0, 8.0, 10.0];
        let xs_high = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0];
        let low: Vec<u32> = xs_low
            .iter()
            .map(|&x| m.add_vertex([x, 0.0, 0.0]))
            .collect();
        let high: Vec<u32> = xs_high
            .iter()
            .map(|&x| m.add_vertex([x, 1.0, 0.0]))
            .collect();
        // A strip between the rows, wound up out of the page.
        let (mut i, mut j) = (0, 0);
        while i + 1 < low.len() || j + 1 < high.len() {
            let advance_low =
                j + 1 >= high.len() || (i + 1 < low.len() && xs_low[i + 1] <= xs_high[j + 1]);
            if advance_low {
                m.add_face(&[low[i], low[i + 1], high[j]]);
                i += 1;
            } else {
                m.add_face(&[low[i], high[j + 1], high[j]]);
                j += 1;
            }
        }
        m
    }

    #[test]
    fn a_tiny_needle_collapses_and_a_long_one_stays() {
        let limits = Limits {
            fold: 0.05,
            needle: DEFAULT_NEEDLE_DISTANCE,
            ratio: 50.0,
        };
        let mut m = needle_strip(0.005);
        assert_eq!(needles(&m, 50.0, None).len(), 1);
        let original = m.clone();
        let done = improve(&m, limits, None);
        assert_eq!((done.collapsed, done.needles_left), (1, 0), "{done:?}");
        let mut h = History::default();
        h.apply(&mut m, done.edit);
        assert_eq!(needles(&m, 50.0, None).len(), 0);
        let (folds, _, over, bowties) = counts(&m);
        assert_eq!((folds, over, bowties), (0, 0, 0));
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
        // A needle 0.1 mm across moves the surface 0.05 mm: beyond 0.01.
        let long = needle_strip(0.1);
        let ratio_10 = Limits {
            ratio: 10.0,
            ..limits
        };
        assert_eq!(needles(&long, 10.0, None).len(), 1);
        let kept = improve(&long, ratio_10, None);
        assert_eq!((kept.collapsed, kept.needles_left), (0, 1));
        assert!(kept.edit.is_empty());
    }

    #[test]
    fn no_point_moves_further_than_the_fold_distance_over_all_passes() {
        // A wavy surface with points pushed sideways past their neighbours
        // here and there, so the triangles round them turn over: folds sit
        // next to each other and points can move more than once.
        let mut m = forge_mesh::test_meshes::wavy_surface(4000);
        for i in (0..m.vertex_count()).step_by(5) {
            let mut q = m.positions()[i];
            q[0] += if i % 2 == 0 { 7.0 } else { -7.0 };
            m.set_position(i, q);
        }
        assert!(View::new(&m).folds(None).len() > 10);
        let limit = 6.0;
        let done = improve(&m, folds_only(limit), None);
        assert!(done.moved > 0, "{done:?}");
        let furthest = done
            .edit
            .moved
            .iter()
            .map(|(_, b, a)| {
                (DVec3::from_array(a.map(f64::from)) - DVec3::from_array(b.map(f64::from))).length()
            })
            .fold(0.0, f64::max);
        assert!(furthest <= limit + 1e-6, "{furthest}");
    }
}
