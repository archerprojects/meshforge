//! MeshForge — Hollow | v1.0.0 | Thursday 31 December 2026
//!
//! Hollows a closed part (production notes §4.10; Overwatch, Wednesday 4
//! November 2026): an inner wall is added a Wall Thickness inside the outer
//! surface, which is left as it is, so the part becomes a shell with a
//! closed cavity.
//!
//! * **Distance field.** A grid of points `Grid Size` apart fills the
//!   part's box. Inside or outside is found once per grid column: a ray up
//!   the column through the BVH, its crossings counted (the column is
//!   nudged off the grid lines by a hair, so it never runs exactly along an
//!   edge of the mesh). An inside point's depth is its distance to the
//!   nearest point of the surface (the BVH's nearest search), sought only
//!   as far as the wall plus two grid steps: anything deeper is cavity
//!   whatever its depth, so the cost follows the surface's area, not the
//!   part's volume. Columns run on every core.
//! * **Preserved vertex groups.** Behind a picked group's points the part
//!   stays solid Wall Thickness × weight deep: the cavity keeps that far from
//!   the surface of the triangles touching the group, the weight blended
//!   across each triangle from its corners (a corner not in the group
//!   counting as 0).
//! * **Inner wall.** Where the field (depth less the wall, or less the
//!   preserved depth) crosses zero, by marching tetrahedra (`tetra.rs`):
//!   closed, manifold, facing into the cavity. Cavity pieces smaller than a
//!   cube one Wall Thickness across are dropped.
//! * **Not Hollowed.** Wherever the part is thinner than twice the wall
//!   there is no room for a cavity, and it stays solid of itself. Those
//!   outer faces (a ray inward from the face's centre meets the surface
//!   again within twice the wall), preserved faces apart, are returned, for
//!   the Not Hollowed (H) dots.
//!
//! Refused: a mesh with holes. The caller refuses crossings and pieces
//! inside out from the Inspector's report.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection::triangle_faces;

use crate::tetra::{Grid, surface};

/// The most grid points Hollow takes on: about 2.4 GB of samples and flags.
pub const MAX_GRID_POINTS: usize = 400_000_000;

/// Hollow's values, typed in Operation Inputs.
#[derive(Debug, Clone, PartialEq)]
pub struct Values {
    /// Wall Thickness, mm.
    pub wall: f64,
    /// Grid Size, mm.
    pub grid: f64,
    /// The vertex groups preserved, by number in the mesh's list.
    pub preserved: Vec<usize>,
}

/// What Hollow made.
#[derive(Debug, Clone, Default)]
pub struct Hollowed {
    /// The inner wall, added: one undo step.
    pub edit: Edit,
    /// Cavities kept.
    pub cavities: usize,
    /// Cavity pieces dropped as too small.
    pub dropped: usize,
    /// Outer faces left solid by thinness (raw numbering), preserved
    /// faces apart.
    pub not_hollowed: Vec<u32>,
    /// Grid points sampled.
    pub grid_points: usize,
}

/// Hollows `mesh` by `values`; refused, with the reason, for a mesh with
/// holes, values that make no sense, or a grid too large.
pub fn hollow(mesh: &RawMesh, values: &Values) -> Result<Hollowed, &'static str> {
    let (t, h) = (values.wall, values.grid);
    if !(t > 0.0 && h > 0.0) {
        return Err("Wall Thickness And Grid Size Must Be Above 0");
    }
    if has_holes(mesh) {
        return Err("Close Holes First (Fill)");
    }
    let points = mesh.positions();
    let tris = mesh.triangles();
    let tri_face = triangle_faces(mesh);
    if tris.is_empty() {
        return Err("Nothing To Hollow");
    }
    let Some((lo, hi)) = mesh.bounds() else {
        return Err("Nothing To Hollow");
    };
    let v = |p: [f32; 3]| DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
    let (lo, hi) = (v(lo) - DVec3::splat(2.0 * h), v(hi) + DVec3::splat(2.0 * h));
    let n = ((hi - lo) / h).ceil().as_uvec3();
    let n = [n.x as usize + 1, n.y as usize + 1, n.z as usize + 1];
    let total = n[0].saturating_mul(n[1]).saturating_mul(n[2]);
    if total > MAX_GRID_POINTS {
        return Err("Grid Too Fine For This Size: Raise Grid Size");
    }
    let grid = Grid {
        origin: lo,
        step: h,
        n,
    };
    let bvh = TriangleBvh::build(points, &tris);

    // The preserved triangles and each point's preserved weight.
    let groups = mesh.vertex_groups();
    let weight = |p: usize| {
        values
            .preserved
            .iter()
            .filter_map(|&g| groups.get(g)?.weight(p))
            .fold(None, |a: Option<f32>, w| Some(a.map_or(w, |a| a.max(w))))
    };
    let mut kept_tris = Vec::new();
    let mut kept_weights = Vec::new();
    if !values.preserved.is_empty() {
        for c in tris.as_chunks::<3>().0 {
            let w = c.map(|p| weight(p as usize));
            if w.iter().any(Option::is_some) {
                kept_tris.extend_from_slice(c);
                kept_weights.push(w.map(|w| f64::from(w.unwrap_or(0.0))));
            }
        }
    }
    let kept_bvh = (!kept_tris.is_empty()).then(|| TriangleBvh::build(points, &kept_tris));

    // The field, column by column on every core: negative outside and in
    // the wall, positive in the cavity.
    let reach = t + 2.0 * h;
    let mut field = vec![-1.0f32; total];
    let columns = n[0] * n[1];
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get());
    let per = columns.div_ceil(threads).max(1);
    let column_len = n[2];
    std::thread::scope(|scope| {
        // A column's samples are strided in the field (x runs fastest), so
        // each worker hands back its inside samples, written after.
        let mut start = 0;
        let mut handles = Vec::new();
        while start < columns {
            let end = (start + per).min(columns);
            let (grid, bvh, points, tris) = (&grid, &bvh, points, &tris);
            let (kept_bvh, kept_tris, kept_weights) = (&kept_bvh, &kept_tris, &kept_weights);
            handles.push(scope.spawn(move || {
                let mut out: Vec<(usize, f32)> = Vec::new();
                for col in start..end {
                    let (i, j) = (col % grid.n[0], col / grid.n[0]);
                    let base = grid.position(i, j, 0);
                    // Nudged off the grid lines by a hair, along no axis.
                    let origin = base + DVec3::new(h * 1.37e-5, h * 0.89e-5, -h);
                    let mut hits: Vec<f64> = bvh
                        .ray_hits(points, tris, origin, DVec3::Z)
                        .into_iter()
                        .map(|(d, _)| origin.z + d)
                        .collect();
                    hits.sort_by(f64::total_cmp);
                    let mut next = 0;
                    for k in 0..column_len {
                        let z = base.z + k as f64 * h;
                        while next < hits.len() && hits[next] < z {
                            next += 1;
                        }
                        if next % 2 == 0 {
                            continue;
                        }
                        let p = grid.position(i, j, k);
                        let depth = bvh
                            .nearest(points, tris, p, reach)
                            .map_or(reach, |q| q.distance);
                        let mut g = depth - t;
                        if let Some(kb) = kept_bvh
                            && let Some(q) = kb.nearest(points, kept_tris, p, reach)
                        {
                            let w = kept_weights[q.triangle as usize];
                            let wq = q.shares[0] * w[0] + q.shares[1] * w[1] + q.shares[2] * w[2];
                            g = g.min(q.distance - t * wq);
                        }
                        // Zero counts as solid: no sample on the wall.
                        let g = if g > 0.0 {
                            g as f32
                        } else {
                            (g as f32).min(-1e-9)
                        };
                        out.push((grid.index(i, j, k), g));
                    }
                }
                out
            }));
            start = end;
        }
        for handle in handles {
            if let Ok(out) = handle.join() {
                for (s, g) in out {
                    field[s] = g;
                }
            }
        }
    });

    // The inner wall, and its pieces too small to keep dropped.
    let (wall_points, wall_tris) = surface(&grid, &field);
    let (keep, cavities, dropped) = keep_pieces(&wall_points, &wall_tris, t * t * t);
    let base = mesh.vertex_count() as u32;
    let mut used = vec![u32::MAX; wall_points.len()];
    let mut edit = Edit::default();
    for (f, tri) in wall_tris.iter().enumerate() {
        if !keep[f] {
            continue;
        }
        let face = tri.map(|p| {
            if used[p as usize] == u32::MAX {
                used[p as usize] = base + edit.added_points.len() as u32;
                let q = wall_points[p as usize];
                edit.added_points.push([q.x as f32, q.y as f32, q.z as f32]);
            }
            used[p as usize]
        });
        edit.added_faces.push(face.to_vec());
    }

    // Outer faces too thin to hollow.
    let preserved_face = |f: usize| {
        !values.preserved.is_empty() && mesh.face(f).iter().all(|&p| weight(p as usize).is_some())
    };
    let mut not_hollowed = Vec::new();
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        if preserved_face(f) {
            continue;
        }
        let c: Vec<DVec3> = mesh
            .face(f)
            .iter()
            .map(|&p| v(points[p as usize]))
            .collect();
        let normal = (1..c.len() - 1)
            .map(|i| (c[i] - c[0]).cross(c[i + 1] - c[0]))
            .sum::<DVec3>();
        let Some(normal) = normal.try_normalize() else {
            continue;
        };
        let centre = c.iter().sum::<DVec3>() / c.len() as f64;
        let start = centre - normal * 1e-6;
        let thin = bvh
            .ray_hits(points, &tris, start, -normal)
            .into_iter()
            .filter(|&(_, tri)| tri_face[tri as usize] != f as u32)
            .any(|(d, _)| d < 2.0 * t);
        if thin {
            not_hollowed.push(f as u32);
        }
    }
    Ok(Hollowed {
        edit,
        cavities,
        dropped,
        not_hollowed,
        grid_points: total,
    })
}

/// Whether `mesh` has an edge not shared by exactly two faces, points at
/// one place counting as one.
fn has_holes(mesh: &RawMesh) -> bool {
    let (place, _) = mesh.coincident_groups();
    let mut edges: Vec<(u32, u32)> = Vec::with_capacity(mesh.corner_count());
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c = mesh.face(f);
        for i in 0..c.len() {
            let (a, b) = (place[c[i] as usize], place[c[(i + 1) % c.len()] as usize]);
            if a != b {
                edges.push((a.min(b), a.max(b)));
            }
        }
    }
    edges.sort_unstable();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i;
        while j < edges.len() && edges[j] == edges[i] {
            j += 1;
        }
        if j - i != 2 {
            return true;
        }
        i = j;
    }
    false
}

/// Which triangles of the inner wall to keep: whole pieces (joined
/// through shared points) whose enclosed volume is at least `least`. Also
/// the pieces kept and dropped.
fn keep_pieces(points: &[DVec3], tris: &[[u32; 3]], least: f64) -> (Vec<bool>, usize, usize) {
    let mut parent: Vec<u32> = (0..points.len() as u32).collect();
    fn root(parent: &mut [u32], mut x: u32) -> u32 {
        while parent[x as usize] != x {
            parent[x as usize] = parent[parent[x as usize] as usize];
            x = parent[x as usize];
        }
        x
    }
    for t in tris {
        let a = root(&mut parent, t[0]);
        for &p in &t[1..] {
            let b = root(&mut parent, p);
            parent[b as usize] = a;
        }
    }
    let mut volume: std::collections::HashMap<u32, f64> = std::collections::HashMap::new();
    let piece: Vec<u32> = tris.iter().map(|t| root(&mut parent, t[0])).collect();
    for (t, &r) in tris.iter().zip(&piece) {
        let [a, b, c] = t.map(|p| points[p as usize]);
        *volume.entry(r).or_default() += a.dot(b.cross(c)) / 6.0;
    }
    let big = |r: &u32| volume[r].abs() >= least;
    let kept = volume.keys().filter(|r| big(r)).count();
    let keep = piece.iter().map(big).collect();
    (keep, kept, volume.len() - kept)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;

    /// A closed box of quads, `x × y × z` mm, from the origin.
    fn block(x: f32, y: f32, z: f32) -> RawMesh {
        let mut m = RawMesh::new("block");
        for (a, b, c) in [
            (0.0, 0.0, 0.0),
            (x, 0.0, 0.0),
            (x, y, 0.0),
            (0.0, y, 0.0),
            (0.0, 0.0, z),
            (x, 0.0, z),
            (x, y, z),
            (0.0, y, z),
        ] {
            m.add_vertex([a, b, c]);
        }
        for f in [
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ] {
            m.add_face(&f);
        }
        m
    }

    fn values(wall: f64, grid: f64) -> Values {
        Values {
            wall,
            grid,
            preserved: Vec::new(),
        }
    }

    /// Every edge of the inner wall in exactly two of its faces.
    fn closed(edit: &Edit) -> bool {
        let mut edges = std::collections::HashMap::new();
        for f in &edit.added_faces {
            for i in 0..3 {
                let (a, b) = (f[i], f[(i + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_insert(0) += 1;
            }
        }
        edges.values().all(|&n| n == 2)
    }

    #[test]
    fn a_cube_gets_an_inner_wall_the_wall_thickness_in() {
        let m = block(20.0, 20.0, 20.0);
        let done = hollow(&m, &values(2.0, 0.5)).unwrap();
        assert_eq!((done.cavities, done.dropped), (1, 0));
        assert!(closed(&done.edit));
        assert!(done.not_hollowed.is_empty());
        // Every inner point between 2 mm in from the outside, within a
        // grid step (corners of the cavity are rounded).
        for p in &done.edit.added_points {
            let depth = p.iter().map(|&c| c.min(20.0 - c)).fold(f32::MAX, f32::min);
            assert!(depth > 1.5 && depth < 2.5, "{p:?}");
        }
        // The cavity faces into itself: the shell's volume is the block's
        // less the cavity's, about 16³.
        let mut h = m.clone();
        History::default().apply(&mut h, done.edit);
        let volume: f64 = (0..h.face_count())
            .flat_map(|f| {
                let c = h.face(f).to_vec();
                (1..c.len() - 1).map(move |i| [c[0], c[i], c[i + 1]])
            })
            .map(|t| {
                let [a, b, c] = t.map(|p| {
                    let q = h.positions()[p as usize];
                    DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
                });
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        assert!((volume - (8000.0 - 4096.0)).abs() < 250.0, "{volume}");
    }

    #[test]
    fn a_part_thinner_than_two_walls_stays_solid_and_is_marked() {
        let m = block(20.0, 20.0, 3.0);
        let done = hollow(&m, &values(2.0, 0.5)).unwrap();
        assert_eq!(done.cavities, 0);
        assert!(done.edit.added_faces.is_empty());
        // The top and bottom are marked; the sides, 20 mm across, are not.
        assert_eq!(done.not_hollowed, [0, 1]);
    }

    #[test]
    fn a_preserved_side_keeps_its_depth_solid() {
        let mut m = block(20.0, 20.0, 20.0);
        let g = m.insert_vertex_group(0, "keep".into());
        // The x = 0 side's points.
        for p in [0, 3, 4, 7] {
            m.set_weight(g, p, Some(1.0));
        }
        let mut v = values(2.0, 0.5);
        v.preserved = vec![g];
        let done = hollow(&m, &v).unwrap();
        // The side touching the preserved points goes 2 mm further in
        // only by its weights' blend; at the face itself every point keeps
        // a full wall, so nothing of the wall comes nearer x = 0 than 2 mm.
        assert!(done.edit.added_points.iter().all(|p| p[0] > 1.5));
        assert_eq!(done.cavities, 1);
    }

    #[test]
    fn holes_are_refused_and_undo_gives_back_the_part() {
        let mut open = block(10.0, 10.0, 10.0);
        open.set_removed(1, true);
        assert_eq!(
            hollow(&open, &values(2.0, 0.5)).unwrap_err(),
            "Close Holes First (Fill)"
        );
        let m = block(10.0, 10.0, 10.0);
        let done = hollow(&m, &values(2.0, 0.5)).unwrap();
        let mut h = m.clone();
        let mut history = History::default();
        history.apply(&mut h, done.edit);
        assert!(history.undo(&mut h));
        assert_eq!(h, m);
    }

    #[test]
    fn the_flanged_block_hollows_its_block_and_marks_its_flange() {
        let m = forge_mesh::test_meshes::flanged_block();
        let done = hollow(&m, &values(2.0, 0.5)).unwrap();
        assert_eq!(done.cavities, 1);
        assert!(closed(&done.edit));
        // The cavity stays in the block: x under 20 mm.
        assert!(done.edit.added_points.iter().all(|p| p[0] < 18.6));
        // Marked: faces on the flange (the caps' flange quads, its top and
        // its end), none of the block's own walls.
        assert!(!done.not_hollowed.is_empty());
        for &f in &done.not_hollowed {
            let x: f32 = m
                .face(f as usize)
                .iter()
                .map(|&p| m.positions()[p as usize][0])
                .sum::<f32>()
                / m.face(f as usize).len() as f32;
            assert!(x > 10.0, "face {f} at x {x}");
        }
    }
}
