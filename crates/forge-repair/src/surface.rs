//! MeshForge — Surface Check's doubled-surface search | v1.0.0 | Thursday 31 December 2026
//!
//! **Doubled Surface** (Overwatch, Thursday 12 November 2026): the surface
//! should be one skin, joined in a linear fashion, never doubling back on
//! itself with planes sitting on top of each other; detail (grooves, cuts,
//! casting marks, thin walls) is kept and is not a fault.
//!
//! Close pairs of points (within the distance, points at one place taken
//! as one) are looked at where they are more than [`RINGS`] rings apart
//! along the surface, or where the surface faces against itself there.
//! Closeness alone tells nothing: a carved cut's walls face each other
//! across air, a thin wall's sides face away across metal. What lies
//! midway between them does: the surface is counted round that point (its
//! winding number, from signed crossings along a ray, the middle of three
//! rays). Air counts 0 and metal 1; anything else is space the surface
//! wraps twice, or turned inside out, and both points' faces are marked.
//!
//! Proven on the raven (Thursday 12 November 2026): at 0.01 mm, 9,232
//! midpoints, 1,673 in air, 7,559 in metal, none doubled; two boxes, one
//! 0.005 mm into the other: 99 of 121 doubled.
//!
//! It only finds; the mesh is not changed.

use std::collections::{HashMap, HashSet, VecDeque};

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::raw::RawMesh;

/// How many rings apart along the surface two close points must be to be
/// looked at, where the surface does not face against itself.
pub const RINGS: usize = 4;

/// The three ray directions the winding number is counted along.
const RAYS: [[f64; 3]; 3] = [
    [0.577, 0.211, 0.789],
    [-0.43, 0.81, -0.39],
    [0.13, -0.66, 0.74],
];

/// The live faces of `mesh` where the surface is doubled within `distance`
/// mm; with `scope`, only pairs with a point on a face it holds (by face
/// index) are looked at. Sorted.
pub fn doubled(mesh: &RawMesh, scope: Option<&[bool]>, distance: f64) -> Vec<u32> {
    if distance <= 0.0 || mesh.live_face_count() == 0 {
        return Vec::new();
    }
    let pos = mesh.positions();
    let at = |v: u32| {
        let q = pos[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let (place_of, places) = mesh.coincident_groups();
    let mut where_ = vec![DVec3::ZERO; places];
    for (v, &p) in place_of.iter().enumerate() {
        where_[p as usize] = at(v as u32);
    }
    // Each place's faces, normal, neighbours, and whether it is in scope.
    let mut normal = vec![DVec3::ZERO; places];
    let mut next: Vec<Vec<u32>> = vec![Vec::new(); places];
    let mut faces_at: Vec<Vec<u32>> = vec![Vec::new(); places];
    let mut in_scope = vec![false; places];
    let mut used = vec![false; places];
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c: Vec<u32> = mesh.face(f).iter().map(|&v| place_of[v as usize]).collect();
        let n = c.len();
        let area = (1..n - 1).fold(DVec3::ZERO, |s, i| {
            let (a, b, d) = (
                where_[c[0] as usize],
                where_[c[i] as usize],
                where_[c[i + 1] as usize],
            );
            s + (b - a).cross(d - a)
        });
        let wanted = scope.is_none_or(|s| s.get(f).copied().unwrap_or(false));
        for k in 0..n {
            let p = c[k] as usize;
            used[p] = true;
            in_scope[p] |= wanted;
            normal[p] += area;
            faces_at[p].push(f as u32);
            next[p].push(c[(k + 1) % n]);
            next[p].push(c[(k + n - 1) % n]);
        }
    }
    for n in &mut next {
        n.sort_unstable();
        n.dedup();
    }
    // Places in cells of the distance.
    let cell = |p: DVec3| {
        [
            (p.x / distance).floor() as i64,
            (p.y / distance).floor() as i64,
            (p.z / distance).floor() as i64,
        ]
    };
    let mut cells: Vec<([i64; 3], u32)> = (0..places as u32)
        .filter(|&i| used[i as usize])
        .map(|i| (cell(where_[i as usize]), i))
        .collect();
    cells.sort_unstable();
    // Close pairs worth a look, by their midpoints (one per cell).
    let mut middles: HashMap<[i64; 3], (DVec3, u32, u32)> = HashMap::new();
    let mut rings: HashMap<u32, usize> = HashMap::new();
    let mut queue = VecDeque::new();
    for &(c, i) in &cells {
        if !in_scope[i as usize] {
            continue;
        }
        let a = where_[i as usize];
        let mut near = Vec::new();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let key = [c[0] + dx, c[1] + dy, c[2] + dz];
                    let from = cells.partition_point(|x| x.0 < key);
                    for &(k, j) in &cells[from..] {
                        if k != key {
                            break;
                        }
                        if j != i
                            && (where_[j as usize] - a).length_squared() <= distance * distance
                        {
                            near.push(j);
                        }
                    }
                }
            }
        }
        if near.is_empty() {
            continue;
        }
        rings.clear();
        queue.clear();
        rings.insert(i, 0);
        queue.push_back(i);
        while let Some(v) = queue.pop_front() {
            let r = rings[&v];
            if r == RINGS {
                continue;
            }
            for &w in &next[v as usize] {
                if let std::collections::hash_map::Entry::Vacant(e) = rings.entry(w) {
                    e.insert(r + 1);
                    queue.push_back(w);
                }
            }
        }
        for j in near {
            let far = !rings.contains_key(&j);
            let facing = normal[i as usize].dot(normal[j as usize]) < 0.0;
            if far || facing {
                let mid = 0.5 * (a + where_[j as usize]);
                middles.entry(cell(mid)).or_insert((mid, i, j));
            }
        }
    }
    if middles.is_empty() {
        return Vec::new();
    }
    // How many times the surface wraps each midpoint.
    let triangles = mesh.triangles();
    let bvh = TriangleBvh::build(pos, &triangles);
    let wraps = |p: DVec3, dir: DVec3| -> i32 {
        bvh.ray_hits(pos, &triangles, p, dir)
            .iter()
            .map(|&(_, t)| {
                let k = t as usize * 3;
                let (a, b, c) = (at(triangles[k]), at(triangles[k + 1]), at(triangles[k + 2]));
                if (b - a).cross(c - a).dot(dir) > 0.0 {
                    1
                } else {
                    -1
                }
            })
            .sum()
    };
    let mut marked: HashSet<u32> = HashSet::new();
    for (mid, i, j) in middles.into_values() {
        let mut count: Vec<i32> = RAYS
            .iter()
            .map(|r| wraps(mid, DVec3::from_array(*r).normalize()))
            .collect();
        count.sort_unstable();
        if !matches!(count[1], 0 | 1) {
            marked.extend(&faces_at[i as usize]);
            marked.extend(&faces_at[j as usize]);
        }
    }
    let mut faces: Vec<u32> = marked.into_iter().collect();
    faces.sort_unstable();
    faces
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box from `lo` to `hi`, each side cut into `n` × `n` quads facing
    /// out.
    fn add_box(m: &mut RawMesh, lo: [f32; 3], hi: [f32; 3], n: usize) {
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            for high in [false, true] {
                for i in 0..n {
                    for j in 0..n {
                        let mut corner = |a: usize, b: usize| {
                            let mut p = [0.0f32; 3];
                            p[axis] = if high { hi[axis] } else { lo[axis] };
                            p[u] = lo[u] + (hi[u] - lo[u]) * a as f32 / n as f32;
                            p[v] = lo[v] + (hi[v] - lo[v]) * b as f32 / n as f32;
                            m.add_vertex(p)
                        };
                        let q = [
                            corner(i, j),
                            corner(i + 1, j),
                            corner(i + 1, j + 1),
                            corner(i, j + 1),
                        ];
                        // (u, v, axis) is right-handed: this order faces +axis.
                        if high {
                            m.add_face(&q);
                        } else {
                            m.add_face(&[q[0], q[3], q[2], q[1]]);
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_box_lying_into_another_is_doubled() {
        let mut m = RawMesh::new("stacked");
        add_box(&mut m, [0.0; 3], [10.0; 3], 10);
        add_box(&mut m, [0.0, 0.0, 9.995], [10.0, 10.0, 20.0], 10);
        assert!(!doubled(&m, None, 0.01).is_empty());
    }

    #[test]
    fn a_clean_box_and_a_thin_wall_are_not() {
        let mut m = RawMesh::new("box");
        add_box(&mut m, [0.0; 3], [10.0; 3], 10);
        assert!(doubled(&m, None, 0.01).is_empty());
        // A wall 0.005 mm thick: its sides face away across metal.
        let mut w = RawMesh::new("wall");
        add_box(&mut w, [0.0; 3], [10.0, 10.0, 0.005], 10);
        assert!(doubled(&w, None, 0.01).is_empty());
    }

    #[test]
    fn a_narrow_groove_is_not() {
        // Two boxes 0.005 mm apart: the gap between them is air, as a
        // carved cut's is.
        let mut m = RawMesh::new("groove");
        add_box(&mut m, [0.0; 3], [10.0, 10.0, 5.0], 10);
        add_box(&mut m, [0.0, 0.0, 5.005], [10.0, 10.0, 10.0], 10);
        assert!(doubled(&m, None, 0.01).is_empty());
    }

    #[test]
    fn a_scope_keeps_to_its_faces() {
        let mut m = RawMesh::new("stacked");
        add_box(&mut m, [0.0; 3], [10.0; 3], 10);
        let first = m.face_count();
        add_box(&mut m, [0.0, 0.0, 9.995], [10.0, 10.0, 20.0], 10);
        // Only the far end of the second box: nothing doubled there.
        let mut scope = vec![false; m.face_count()];
        for (f, s) in scope.iter_mut().enumerate().skip(first) {
            let top = m
                .face(f)
                .iter()
                .all(|&v| m.positions()[v as usize][2] >= 19.0);
            *s = top;
        }
        assert!(doubled(&m, Some(&scope), 0.01).is_empty());
        let all = vec![true; m.face_count()];
        assert!(!doubled(&m, Some(&all), 0.01).is_empty());
    }
}
