//! MeshForge — Grid Strokes (M16) | v1.0.0 | Thursday 31 December 2026
//!
//! Strokes drawn across the reference become a planar arrangement: their
//! crossings are the points, and each closed region between them is a cell.
//! Four-sided cells become quads; three- and five-sided cells (and any other
//! non-quad cell) are reported as marks so the canvas can warn with a dot.
//! Apply builds the quads only, leaving marked cells as gaps.
use crate::draw::Reference;
use forge_geom::{DMat4, DVec2, DVec3, bvh::TriangleBvh, predicates::crossing_pairs};
use forge_mesh::{promotion, raw::RawMesh};
use std::collections::HashMap;

const INCOMPLETE: &str = "Draw crossing strokes so they close at least one cell.";
const AMBIGUOUS: &str = "Strokes overlap or cross themselves. Undo the last stroke and redraw.";
const FOLD: &str = "Grid folds or overlaps · Use closer strokes";
const MISS: &str = "Crossings must be on the same visible surface";

/// A cell that is not a quad, reported so the canvas can mark it with a dot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mark {
    /// A point on the reference surface at the cell's centre.
    pub point: DVec3,
    /// How many sides the cell has (3, 5, or any other count that is not 4).
    pub sides: usize,
}

/// The result of building a grid: the quad mesh and the non-quad cell marks.
#[derive(Clone, Debug, Default)]
pub struct Grid {
    /// The four-sided cells, welded and surface-oriented. May be empty.
    pub mesh: RawMesh,
    /// Every cell that is not a quad, for warning dots.
    pub marks: Vec<Mark>,
}

struct Segment {
    path: usize,
    index: usize,
    start: DVec2,
    delta: DVec2,
    lo: DVec2,
    hi: DVec2,
    weights: [f64; 2],
    points: [DVec3; 2],
}
impl Segment {
    // Correct screen interpolation for perspective before comparing depths.
    fn sample(&self, t: f64) -> DVec3 {
        let [a, b] = self.weights;
        self.points[0].lerp(self.points[1], t * a / ((1. - t) * b + t * a))
    }
    fn length(&self) -> f64 {
        self.points[0].distance(self.points[1])
    }
}

/// One crossing of two strokes: where it is in screen space, where it lands on
/// the reference, and how far along each stroke it falls.
struct Cross {
    a: usize,
    oa: f64,
    b: usize,
    ob: f64,
    xy: DVec2,
    point: DVec3,
}

/// Every crossing of distinct strokes, each recorded once.
fn crossings(
    paths: &[Vec<DVec3>],
    view: DMat4,
    reference: &Reference,
    allowed: &impl Fn(usize) -> bool,
) -> Result<Vec<Cross>, &'static str> {
    let mut segments = Vec::new();
    for (path, points) in paths.iter().enumerate() {
        for (index, pair) in points.windows(2).enumerate() {
            let points = [pair[0], pair[1]];
            let clip = points.map(|p| view * p.extend(1.));
            if clip.iter().any(|p| !p.is_finite() || p.w <= 0.) {
                return Err(MISS);
            }
            // Sweep diagonally so long horizontal and vertical pen strokes
            // both leave the active set as we advance.
            let [a, b] = clip.map(|p| DVec2::new(p.x + p.y, p.y - p.x) / p.w);
            if a == b {
                continue;
            }
            segments.push(Segment {
                path,
                index,
                start: a,
                delta: b - a,
                lo: a.min(b),
                hi: a.max(b),
                weights: clip.map(|p| p.w),
                points,
            });
        }
    }
    // Sweep by left edge, keeping only segments whose x ranges still overlap.
    segments.sort_by(|a, b| a.lo.x.total_cmp(&b.lo.x));
    let mut active: Vec<&Segment> = Vec::new();
    let mut out = Vec::new();
    for a in &segments {
        active.retain(|b| b.hi.x >= a.lo.x);
        for &b in &active {
            if a.hi.y < b.lo.y
                || a.lo.y > b.hi.y
                || (a.path == b.path && a.index.abs_diff(b.index) <= 1)
            {
                continue;
            }
            let offset = b.start - a.start;
            let det = a.delta.perp_dot(b.delta);
            if det.abs() <= 1e-10 * a.delta.length() * b.delta.length() {
                let scale = a.delta.length_squared();
                if offset.perp_dot(a.delta).abs() <= 1e-9 * scale {
                    let start = offset.dot(a.delta) / scale;
                    let end = start + b.delta.dot(a.delta) / scale;
                    if start.max(end).min(1.) - start.min(end).max(0.) > 1e-7 {
                        return Err(AMBIGUOUS);
                    }
                }
                continue;
            }
            let u = offset.perp_dot(b.delta) / det;
            let v = offset.perp_dot(a.delta) / det;
            let range = -1e-8..=1.00000001;
            if !range.contains(&u) || !range.contains(&v) {
                continue;
            }
            // A stroke that crosses itself cannot define a clean arrangement.
            if a.path == b.path {
                return Err(AMBIGUOUS);
            }
            let (p, q) = (a.sample(u), b.sample(v));
            let tolerance = 0.2 * a.length().min(b.length());
            if p.distance(q) > tolerance {
                return Err(MISS);
            }
            let middle = (p + q) * 0.5;
            let hit = reference.snap_on(middle, allowed).ok_or(MISS)?;
            if hit.point.distance(middle) > tolerance {
                return Err(MISS);
            }
            out.push(Cross {
                a: a.path,
                oa: a.index as f64 + u,
                b: b.path,
                ob: b.index as f64 + v,
                xy: a.start + u * a.delta,
                point: hit.point,
            });
        }
        active.push(a);
    }
    Ok(out)
}

struct Vertex {
    xy: DVec2,
    point: DVec3,
}

/// A directed edge of the arrangement, half of an undirected stroke segment.
struct Half {
    from: usize,
    to: usize,
    twin: usize,
    angle: f64,
}

/// The planar arrangement: welded vertices, directed edges, and the outgoing
/// half-edges at each vertex ordered counter-clockwise.
struct Arrangement {
    verts: Vec<Vertex>,
    halves: Vec<Half>,
    out: Vec<Vec<usize>>,
}

/// Weld the crossings into vertices and order them along each stroke, then
/// build the half-edge graph of the planar arrangement.
fn graph(crosses: &[Cross], strokes: usize) -> Result<Arrangement, &'static str> {
    let mut verts: Vec<Vertex> = Vec::new();
    // Crossings nearer than this in screen space are the same meeting point.
    let weld = 1e-7;
    let mut vertex_of = |xy: DVec2, point: DVec3| {
        if let Some(i) = verts.iter().position(|v| v.xy.distance(xy) <= weld) {
            return i;
        }
        verts.push(Vertex { xy, point });
        verts.len() - 1
    };
    let mut along: Vec<Vec<(f64, usize)>> = vec![Vec::new(); strokes];
    for c in crosses {
        let v = vertex_of(c.xy, c.point);
        along[c.a].push((c.oa, v));
        along[c.b].push((c.ob, v));
    }
    // Consecutive crossings along a stroke are joined by one edge each.
    let mut halves: Vec<Half> = Vec::new();
    let mut seen: HashMap<(usize, usize), ()> = HashMap::new();
    for list in &mut along {
        list.sort_by(|a, b| a.0.total_cmp(&b.0));
        list.dedup_by_key(|x| x.1);
        for pair in list.windows(2) {
            let (x, y) = (pair[0].1, pair[1].1);
            if x == y {
                continue;
            }
            let key = (x.min(y), x.max(y));
            if seen.insert(key, ()).is_some() {
                // Two strokes run along the same edge: an overlap.
                return Err(AMBIGUOUS);
            }
            let (i, j) = (halves.len(), halves.len() + 1);
            let dir = verts[y].xy - verts[x].xy;
            let back = verts[x].xy - verts[y].xy;
            halves.push(Half {
                from: x,
                to: y,
                twin: j,
                angle: dir.y.atan2(dir.x),
            });
            halves.push(Half {
                from: y,
                to: x,
                twin: i,
                angle: back.y.atan2(back.x),
            });
        }
    }
    // Outgoing half-edges at each vertex, counter-clockwise by direction.
    let mut out: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for (h, half) in halves.iter().enumerate() {
        out[half.from].push(h);
    }
    for list in &mut out {
        list.sort_by(|&a, &b| halves[a].angle.total_cmp(&halves[b].angle));
    }
    Ok(Arrangement { verts, halves, out })
}

/// The bounded cells of the arrangement, each a cycle of vertex indices.
fn cells(a: &Arrangement) -> Vec<Vec<usize>> {
    let (verts, halves, out) = (&a.verts, &a.halves, &a.out);
    let mut visited = vec![false; halves.len()];
    let mut faces = Vec::new();
    for start in 0..halves.len() {
        if visited[start] {
            continue;
        }
        let mut cycle = Vec::new();
        let mut h = start;
        loop {
            visited[h] = true;
            cycle.push(halves[h].from);
            // Turn onto the next edge of the face on the left: at the far
            // vertex, the edge just clockwise of this one's reverse.
            let v = halves[h].to;
            let twin = halves[h].twin;
            let ring = &out[v];
            let pos = ring.iter().position(|&e| e == twin).unwrap();
            h = ring[(pos + ring.len() - 1) % ring.len()];
            if h == start {
                break;
            }
            if cycle.len() > halves.len() {
                return Vec::new();
            }
        }
        // Shoelace in screen space; bounded cells wind one way, the outer
        // boundary the other.
        let mut area = 0.;
        for w in 0..cycle.len() {
            let a = verts[cycle[w]].xy;
            let b = verts[cycle[(w + 1) % cycle.len()]].xy;
            area += a.perp_dot(b);
        }
        if area > 1e-9 {
            faces.push(cycle);
        }
    }
    faces
}

/// A corner vertex of the arrangement, added to the mesh once and shared.
fn corner(
    index: &mut HashMap<usize, u32>,
    mesh: &mut RawMesh,
    verts: &[Vertex],
    vid: usize,
) -> u32 {
    *index
        .entry(vid)
        .or_insert_with(|| mesh.add_vertex(verts[vid].point.as_vec3().to_array()))
}

/// The `n - 1` interior points of the edge between two corners, evenly spaced
/// and reprojected by `snap`, computed once per undirected edge so neighbouring
/// cells share the same loop points and leave no crack. Returned in `min → max`
/// order.
fn edge_points(
    edges: &mut HashMap<(usize, usize), Vec<u32>>,
    mesh: &mut RawMesh,
    snap: &impl Fn(DVec3) -> DVec3,
    verts: &[Vertex],
    va: usize,
    vb: usize,
    n: usize,
) -> Vec<u32> {
    let key = (va.min(vb), va.max(vb));
    if let Some(v) = edges.get(&key) {
        return v.clone();
    }
    let (a, b) = (verts[key.0].point, verts[key.1].point);
    let v: Vec<u32> = (1..n)
        .map(|i| mesh.add_vertex(snap(a.lerp(b, i as f64 / n as f64)).as_vec3().to_array()))
        .collect();
    edges.insert(key, v.clone());
    v
}

/// Build the grid: four-sided cells become quads, other cells become marks.
/// `divisions` inserts that many evenly spaced loops between the strokes,
/// subdividing every quad cell into a finer grid reprojected onto the surface.
pub fn build(
    reference: &Reference,
    paths: &[Vec<DVec3>],
    view: DMat4,
    divisions: usize,
    allowed: impl Fn(usize) -> bool,
) -> Result<Grid, &'static str> {
    if paths.len() > 130 || paths.iter().map(Vec::len).sum::<usize>() > 65536 {
        return Err("Use a smaller grid");
    }
    // Segments per cell edge: one loop added makes two segments, and so on.
    let n = (divisions + 1).min(32);
    let crosses = crossings(paths, view, reference, &allowed)?;
    if crosses.is_empty() {
        return Err(INCOMPLETE);
    }
    let arr = graph(&crosses, paths.len())?;
    let verts = &arr.verts;
    let faces = cells(&arr);
    if faces.is_empty() {
        return Err(INCOMPLETE);
    }
    let mut mesh = RawMesh::new("Retopo Grid");
    let mut index: HashMap<usize, u32> = HashMap::new();
    let mut edges: HashMap<(usize, usize), Vec<u32>> = HashMap::new();
    let mut marks = Vec::new();
    // Reproject a subdivision point onto the surface, or keep it if it misses.
    let snap = |p: DVec3| reference.snap_on(p, &allowed).map_or(p, |h| h.point);
    for cell in &faces {
        if cell.len() == 4 {
            let p: [DVec3; 4] = std::array::from_fn(|k| verts[cell[k]].point);
            let center = p.iter().sum::<DVec3>() * 0.25;
            let hit = reference.snap_on(center, &allowed).ok_or(MISS)?;
            let mut normal = hit.normal;
            let mut order = [0usize, 1, 2, 3];
            if (p[2] - p[0]).cross(p[3] - p[1]).dot(normal) < 0. {
                normal = -normal;
                order.swap(1, 3);
            }
            for k in 0..4 {
                let a = p[order[(k + 1) % 4]] - p[order[k]];
                let b = p[order[(k + 3) % 4]] - p[order[k]];
                if a.cross(b).dot(normal) <= 1e-6 * a.length() * b.length() {
                    return Err(FOLD);
                }
            }
            // Corners A,B,C,D in outward cycle order.
            let co: [usize; 4] = std::array::from_fn(|k| cell[order[k]]);
            if n == 1 {
                let face: Vec<u32> = co
                    .iter()
                    .map(|&vid| corner(&mut index, &mut mesh, verts, vid))
                    .collect();
                mesh.add_face(&face);
            } else {
                // A grid of (n+1)×(n+1) points: corners and edges are shared,
                // interior points unique. P(u,v)=lerp(lerp(A,B,u),lerp(D,C,u),v).
                let dim = n + 1;
                let at = |i: usize, j: usize| i * dim + j;
                let mut gid = vec![u32::MAX; dim * dim];
                gid[at(0, 0)] = corner(&mut index, &mut mesh, verts, co[0]);
                gid[at(n, 0)] = corner(&mut index, &mut mesh, verts, co[1]);
                gid[at(n, n)] = corner(&mut index, &mut mesh, verts, co[2]);
                gid[at(0, n)] = corner(&mut index, &mut mesh, verts, co[3]);
                // The four edges, mapped from the canonical min→max order to
                // this cell's direction along each side.
                let side = |a: usize, b: usize, i: usize| if a < b { i - 1 } else { n - i - 1 };
                let bottom = edge_points(&mut edges, &mut mesh, &snap, verts, co[0], co[1], n);
                let top = edge_points(&mut edges, &mut mesh, &snap, verts, co[3], co[2], n);
                let left = edge_points(&mut edges, &mut mesh, &snap, verts, co[0], co[3], n);
                let right = edge_points(&mut edges, &mut mesh, &snap, verts, co[1], co[2], n);
                for i in 1..n {
                    gid[at(i, 0)] = bottom[side(co[0], co[1], i)];
                    gid[at(i, n)] = top[side(co[3], co[2], i)];
                }
                for j in 1..n {
                    gid[at(0, j)] = left[side(co[0], co[3], j)];
                    gid[at(n, j)] = right[side(co[1], co[2], j)];
                }
                for i in 1..n {
                    for j in 1..n {
                        let (u, v) = (i as f64 / n as f64, j as f64 / n as f64);
                        let pt = p[order[0]]
                            .lerp(p[order[1]], u)
                            .lerp(p[order[3]].lerp(p[order[2]], u), v);
                        gid[at(i, j)] = mesh.add_vertex(snap(pt).as_vec3().to_array());
                    }
                }
                for i in 0..n {
                    for j in 0..n {
                        let face = [
                            gid[at(i, j)],
                            gid[at(i + 1, j)],
                            gid[at(i + 1, j + 1)],
                            gid[at(i, j + 1)],
                        ];
                        mesh.add_face(&face);
                    }
                }
            }
        } else {
            let center = cell.iter().map(|&v| verts[v].point).sum::<DVec3>() / cell.len() as f64;
            if let Some(hit) = reference.snap_on(center, &allowed) {
                marks.push(Mark {
                    point: hit.point,
                    sides: cell.len(),
                });
            }
        }
    }
    if mesh.face_count() > 0 {
        if !promotion::validate(&mesh).can_promote()
            || mesh.coincident_groups().1 != mesh.vertex_count()
        {
            return Err(FOLD);
        }
        let tris = mesh.triangles();
        let tree = TriangleBvh::build(mesh.positions(), &tris);
        let mut crosses = false;
        crossing_pairs(mesh.positions(), &tris, &tree, |_, _| crosses = true);
        if crosses {
            return Err(FOLD);
        }
    } else if marks.is_empty() {
        return Err(INCOMPLETE);
    }
    Ok(Grid { mesh, marks })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn p(x: f64, y: f64) -> DVec3 {
        DVec3::new(x, y, 0.)
    }
    fn paths() -> Vec<Vec<DVec3>> {
        vec![
            vec![p(5., 0.), p(5., 5.), p(5., 10.)],
            vec![p(0., 8.), p(10., 8.)],
            vec![p(8., 10.), p(8., 0.)],
            vec![p(10., 5.), p(5., 5.), p(0., 5.)],
            vec![p(0., 2.), p(10., 2.)],
            vec![p(2., 0.), p(2., 10.)],
        ]
    }
    fn plane_mesh() -> ([[f32; 3]; 4], [u32; 6]) {
        (
            [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]],
            [0, 1, 2, 0, 2, 3],
        )
    }
    fn plane(paths: &[Vec<DVec3>]) -> Result<Grid, &'static str> {
        plane_div(paths, 0)
    }
    fn plane_div(paths: &[Vec<DVec3>], divisions: usize) -> Result<Grid, &'static str> {
        let (points, t) = plane_mesh();
        let tree = TriangleBvh::build(&points, &t);
        build(
            &Reference::new(&tree, &points, &t),
            paths,
            DMat4::IDENTITY,
            divisions,
            |_| true,
        )
    }
    #[test]
    fn shuffled_reversed_strokes_share_corners_and_face_outward() {
        let mut paths = paths();
        for _ in 0..6 {
            let g = plane(&paths).unwrap();
            let m = &g.mesh;
            assert!(g.marks.is_empty());
            assert_eq!((m.vertex_count(), m.face_count()), (9, 4));
            assert_eq!(promotion::validate(m).boundary_edges, 8);
            for f in 0..4 {
                let q = m.face(f);
                assert_eq!(q.len(), 4);
                let v = |i: usize| DVec3::from_array(m.positions()[q[i] as usize].map(f64::from));
                assert!((v(1) - v(0)).cross(v(3) - v(0)).z > 0.);
            }
            paths.rotate_left(1);
            paths[0].reverse();
        }
    }
    #[test]
    fn self_crossing_overlap_and_depth_separated_crossings_are_rejected() {
        let mut a = paths();
        // A single pair of strokes closes no cell.
        assert_eq!(plane(&a[..2]).unwrap_err(), INCOMPLETE);
        // A stroke that crosses itself is ambiguous.
        a[0] = vec![p(4., 0.), p(4., 10.), p(6., 10.), p(6., 0.), p(4., 0.)];
        assert_eq!(plane(&a).unwrap_err(), AMBIGUOUS);
        // Two strokes running along the same line overlap.
        let mut b = paths();
        b[0] = b[2].clone();
        assert_eq!(plane(&b).unwrap_err(), AMBIGUOUS);
        // A crossing lifted off the surface cannot be placed.
        let mut c = paths();
        c[0] = vec![p(4., 0.) + 10. * DVec3::Z, p(4., 10.) + 10. * DVec3::Z];
        assert_eq!(plane(&c).unwrap_err(), MISS);
    }
    #[test]
    fn three_and_five_sided_cells_are_marked_not_meshed() {
        // Three strokes meeting pairwise close one triangular cell.
        let tri = vec![
            vec![p(1., 1.), p(9., 1.)],
            vec![p(9., 1.), p(5., 9.)],
            vec![p(5., 9.), p(1., 1.)],
        ];
        let g = plane(&tri).unwrap();
        assert_eq!(g.mesh.face_count(), 0);
        assert_eq!(g.marks.len(), 1);
        assert_eq!(g.marks[0].sides, 3);

        // A regular 3×3 grid with one short stroke cutting a corner of the
        // bottom-left cell makes a triangle and a five-sided cell, leaving the
        // other three quads.
        let mut grid = paths();
        grid.push(vec![p(3., 2.), p(2., 3.)]);
        let g = plane(&grid).unwrap();
        let mut sides: Vec<usize> = g.marks.iter().map(|m| m.sides).collect();
        sides.sort_unstable();
        assert_eq!(sides, vec![3, 5]);
        assert_eq!(g.mesh.face_count(), 3);
    }
    #[test]
    fn reprojects_crossings_on_curved_reference_and_respects_visibility() {
        let mut m = RawMesh::new("Bent sheet");
        for y in [0., 10.] {
            for x in 0..=10 {
                m.add_vertex([x as f32, y, 0.01 * (x as f32 - 5.).powi(2)]);
            }
        }
        for i in 0..10 {
            m.add_face(&[i, i + 1, i + 12, i + 11]);
        }
        let tris = m.triangles();
        let tree = TriangleBvh::build(m.positions(), &tris);
        let r = Reference::new(&tree, m.positions(), &tris);
        let paths = paths()
            .into_iter()
            .map(|line| {
                line.into_iter()
                    .map(|v| DVec3::new(v.x, v.y, 0.01 * (v.x - 5.).powi(2)))
                    .collect()
            })
            .collect::<Vec<_>>();
        let out = build(&r, &paths, DMat4::IDENTITY, 0, |_| true).unwrap();
        for &q in out.mesh.positions() {
            let v = DVec3::from_array(q.map(f64::from));
            assert!(r.snap(v).unwrap().point.distance(v) < 1e-6);
        }
        assert!(build(&r, &paths, DMat4::IDENTITY, 0, |_| false).is_err());

        // One division keeps every reprojected point on the curved surface.
        let dense = build(&r, &paths, DMat4::IDENTITY, 1, |_| true).unwrap();
        assert_eq!(
            (dense.mesh.vertex_count(), dense.mesh.face_count()),
            (25, 16)
        );
        for &q in dense.mesh.positions() {
            let v = DVec3::from_array(q.map(f64::from));
            assert!(r.snap(v).unwrap().point.distance(v) < 1e-6);
        }
    }

    #[test]
    fn divisions_insert_welded_loops_between_strokes() {
        // The 3×3 grid of four quads. One division makes a 5×5 lattice of 25
        // welded points and 16 quads; the shared loops leave no crack, so the
        // boundary stays 16 edges.
        let g = plane_div(&paths(), 1).unwrap();
        assert_eq!((g.mesh.vertex_count(), g.mesh.face_count()), (25, 16));
        assert_eq!(promotion::validate(&g.mesh).boundary_edges, 16);
        assert!(g.marks.is_empty());
        // Two divisions: each quad into nine, a 7×7 lattice.
        let g = plane_div(&paths(), 2).unwrap();
        assert_eq!((g.mesh.vertex_count(), g.mesh.face_count()), (49, 36));
    }
}
