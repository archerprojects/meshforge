//! MeshForge — voxel extraction and relaxation crossing guard | v1.0.0 | Thursday 31 December 2026
//!
//! SculptWerks builder note (werks-volume/extract.rs): keeping each point
//! in its tetrahedron still allows simultaneous moves to cross nearby faces.
//! Check the stored positions together and recheck after local rollback.

use forge_geom::{
    DVec3,
    bvh::TriangleBvh,
    predicates::{crossing_pairs, pair_crosses},
};
use forge_mesh::raw::RawMesh;

use std::collections::BTreeSet;

/// SculptWerks builder note: the initial QEF fit can already cross before
/// relaxation. Try partial centroid fallback only on implicated tetrahedra.
/// Each accepted trial removes its target pair and introduces no new pair.
pub(super) fn unfold(
    mesh: &mut RawMesh,
    tris: &[u32],
    around: &[Vec<u32>],
    fallback: impl Fn(usize) -> Option<DVec3>,
) {
    let mut tree = TriangleBvh::build(mesh.positions(), tris);
    let mut pairs = Vec::new();
    crossing_pairs(mesh.positions(), tris, &tree, |a, b| pairs.push((a, b)));
    if pairs.is_empty() {
        return;
    }
    pairs.sort_unstable();
    let mut snapshot = mesh.positions().to_vec();
    let mut dirty = BTreeSet::new();
    for (a, b) in pairs {
        if !pair_crosses(mesh.positions(), tris, a, b) {
            continue;
        }
        // Bound the list of faces that have left their indexed boxes.
        if dirty.len() > 512 {
            snapshot.copy_from_slice(mesh.positions());
            tree = TriangleBvh::build(&snapshot, tris);
            dirty.clear();
        }
        let mut moves = Vec::new();
        for &v in mesh.face(a as usize).iter().chain(mesh.face(b as usize)) {
            let i = v as usize;
            if moves.iter().any(|&(j, _, _)| j == i) {
                continue;
            }
            if let Some(mid) = fallback(i) {
                let p = mesh.positions()[i];
                if mid.is_finite() && mid.as_vec3().to_array() != p {
                    moves.push((i, p, mid));
                }
            }
        }
        // Prefer a small single-point correction, then try the pair together.
        'trial: for fraction in [0.125, 0.25, 0.5, 1.] {
            for n in 0..=moves.len() {
                let batch = if n < moves.len() {
                    &moves[n..=n]
                } else if moves.len() > 1 {
                    &moves[..]
                } else {
                    continue;
                };
                for &(i, p, mid) in batch {
                    let q = DVec3::from_array(p.map(f64::from)).lerp(mid, fraction);
                    mesh.set_position(i, q.as_vec3().to_array());
                }
                if !pair_crosses(mesh.positions(), tris, a, b) {
                    let touched: BTreeSet<_> = batch
                        .iter()
                        .flat_map(|&(i, _, _)| around[i].iter().copied())
                        .collect();
                    // The tree covers unchanged faces. Also test every edited
                    // face, including both sides of simultaneous moves.
                    let mut conflicts = Vec::new();
                    let mut valid = true;
                    for &t in &touched {
                        let [x, y, z] = [0, 1, 2].map(|k| {
                            DVec3::from_array(
                                mesh.positions()[tris[t as usize * 3 + k] as usize].map(f64::from),
                            )
                        });
                        if (y - x).cross(z - x) == DVec3::ZERO {
                            valid = false;
                            break;
                        }
                        let lo = x.min(y).min(z).as_vec3().to_array();
                        let hi = x.max(y).max(z).as_vec3().to_array();
                        let mut check = |u| {
                            if u != t && pair_crosses(mesh.positions(), tris, t, u) {
                                conflicts.push((t, u));
                            }
                        };
                        tree.overlapping(&snapshot, tris, lo, hi, &mut check);
                        for &u in dirty.iter().chain(&touched) {
                            check(u);
                        }
                    }
                    // Compare to the surface immediately before this trial,
                    // including earlier successful corrections.
                    let proposed: Vec<_> =
                        batch.iter().map(|&(i, _, _)| mesh.positions()[i]).collect();
                    for &(i, p, _) in batch {
                        mesh.set_position(i, p);
                    }
                    if valid
                        && conflicts
                            .iter()
                            .all(|&(t, u)| pair_crosses(mesh.positions(), tris, t, u))
                    {
                        for (&(i, _, _), q) in batch.iter().zip(proposed) {
                            mesh.set_position(i, q);
                        }
                        dirty.extend(touched);
                        break 'trial;
                    }
                } else {
                    for &(i, p, _) in batch {
                        mesh.set_position(i, p);
                    }
                }
            }
        }
    }
}

pub(super) fn apply(mesh: &mut RawMesh, tris: &[u32], moves: Vec<(usize, [f32; 3])>) {
    if moves.is_empty() {
        return;
    }
    let before = mesh.positions().to_vec();
    for (v, q) in moves {
        if q.iter().all(|x| x.is_finite()) {
            mesh.set_position(v, q);
        }
    }
    // Reverting one conflict can create another. Bound the cost of a
    // cascade and discard the pass if it cannot be verified.
    for _ in 0..6 {
        let points = mesh.positions();
        let mut reject = Vec::new();
        for f in tris.as_chunks::<3>().0 {
            let normal = |p: &[[f32; 3]]| {
                let [a, b, c] =
                    [f[0], f[1], f[2]].map(|v| DVec3::from_array(p[v as usize].map(f64::from)));
                (b - a).cross(c - a)
            };
            let old = normal(&before);
            if old != DVec3::ZERO && old.dot(normal(points)) <= 0.0 {
                reject.extend_from_slice(f);
            }
        }
        let tree = TriangleBvh::build(points, tris);
        crossing_pairs(points, tris, &tree, |a, b| {
            if !pair_crosses(&before, tris, a, b) {
                for t in [a, b] {
                    let k = t as usize * 3;
                    reject.extend_from_slice(&tris[k..k + 3]);
                }
            }
        });
        if reject.is_empty() {
            return;
        }
        for v in reject {
            mesh.set_position(v as usize, before[v as usize]);
        }
    }
    for (i, p) in before.into_iter().enumerate() {
        mesh.set_position(i, p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sheet(mesh: &mut RawMesh, points: [[f32; 3]; 3]) {
        let face = points.map(|p| mesh.add_vertex(p));
        assert!(mesh.add_face(&face));
    }
    fn floor(z: f32) -> [[f32; 3]; 3] {
        [[0., 0., z], [4., 0., z], [0., 4., z]]
    }
    fn wall(x: f32, z: f32) -> [[f32; 3]; 3] {
        [[x, 0.5, z - 1.], [x, 1.5, z - 1.], [x, 1., z + 1.]]
    }

    fn repair_wall(m: &mut RawMesh) {
        let tris = m.triangles();
        let around: Vec<_> = (0..m.vertex_count())
            .map(|i| vec![(i / 3) as u32])
            .collect();
        unfold(m, &tris, &around, |i| {
            (i == 5).then_some(DVec3::new(3., 1., -0.8))
        });
    }

    #[test]
    fn initial_correction_keeps_fixed_vertices_and_connectivity() {
        let mut m = RawMesh::new("initial");
        sheet(&mut m, floor(0.));
        sheet(&mut m, wall(1., 0.));
        let tris = m.triangles();
        let before = m.positions().to_vec();
        assert!(pair_crosses(&before, &tris, 0, 1));
        repair_wall(&mut m);
        assert!(!pair_crosses(m.positions(), &tris, 0, 1));
        assert_eq!(m.triangles(), tris);
        assert_eq!(&m.positions()[..5], &before[..5]);
        let once = m.positions().to_vec();
        repair_wall(&mut m);
        assert_eq!(m.positions(), once);
    }

    #[test]
    fn initial_correction_rejects_new_contact() {
        let mut m = RawMesh::new("blocked");
        sheet(&mut m, floor(0.));
        sheet(&mut m, wall(1., 0.));
        // A vertical barrier beyond the original wall, below the floor.
        sheet(&mut m, [[2., 0., -1.2], [2., 2., -1.2], [2., 1., -0.1]]);
        let tris = m.triangles();
        let before = m.positions().to_vec();
        repair_wall(&mut m);
        assert!(!pair_crosses(m.positions(), &tris, 1, 2));
        assert_eq!(m.positions(), before);
    }

    #[test]
    fn rollback_rechecks_neighbours_and_keeps_unrelated_moves() {
        let mut m = RawMesh::new("cascade");
        sheet(&mut m, floor(0.));
        sheet(&mut m, wall(1., 2.));
        sheet(&mut m, wall(10., 0.));
        sheet(&mut m, floor(8.));
        let tris = m.triangles();
        let old = m.positions().to_vec();
        // Raising the floor hits the first wall. Restoring it then hits
        // the second wall, which moved into the floor's original plane.
        let mut moves: Vec<_> = floor(2.).into_iter().enumerate().collect();
        moves.extend(
            wall(1., 0.)
                .into_iter()
                .enumerate()
                .map(|(i, q)| (6 + i, q)),
        );
        moves.push((9, [0., 0., 9.]));
        apply(&mut m, &tris, moves);
        assert_eq!(&m.positions()[..9], &old[..9]);
        assert_eq!(m.positions()[9], [0., 0., 9.]);
    }

    #[test]
    fn cleared_pair_cannot_return_next_pass() {
        let mut m = RawMesh::new("inherited");
        sheet(&mut m, floor(0.));
        sheet(&mut m, wall(1., 0.));
        let tris = m.triangles();
        assert!(pair_crosses(m.positions(), &tris, 0, 1));
        apply(&mut m, &tris, floor(2.).into_iter().enumerate().collect());
        assert!(!pair_crosses(m.positions(), &tris, 0, 1));
        apply(&mut m, &tris, floor(0.).into_iter().enumerate().collect());
        assert_eq!(&m.positions()[..3], &floor(2.));
    }

    #[test]
    fn rejects_collapsed_and_inverted_faces() {
        let mut m = RawMesh::new("fold");
        sheet(&mut m, floor(0.));
        let tris = m.triangles();
        for y in [0., -1.] {
            apply(&mut m, &tris, vec![(2, [0., y, 0.])]);
            assert_eq!(m.positions(), &floor(0.));
        }
    }
}
