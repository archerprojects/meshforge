//! The cotangent Laplacian: the differential operator every modify tool is
//! built on (production notes §2 item 44).
//!
//! For a triangle mesh the discrete Laplace–Beltrami operator uses the
//! cotangent weights of Pinkall and Polthier. The weight of edge `(i, j)` is
//! half the sum of the cotangents of the two angles opposite it (one on a
//! boundary edge). The matrix `L` is symmetric, positive semi-definite, and
//! has a zero row sum, so `L · 1 = 0`.

use faer::sparse::{SparseColMat, Triplet};
use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;
use std::collections::HashMap;

/// Half the cotangent of the angle at `apex` in the triangle `(apex, a, b)` —
/// the contribution this triangle makes to the weight of its opposite edge
/// `(a, b)`. Degenerate (zero-area) corners contribute nothing.
pub(crate) fn half_cotangent(apex: DVec3, a: DVec3, b: DVec3) -> f64 {
    let u = a - apex;
    let v = b - apex;
    let sin = u.cross(v).length();
    if sin > 0.0 {
        0.5 * (u.dot(v) / sin)
    } else {
        0.0
    }
}

/// The triplets of the symmetric cotangent Laplacian over `positions` and
/// `triangles` (vertex-index triples). Off-diagonals are `-w(i, j)`; each
/// diagonal is the sum of its row's weights, so every row sums to zero.
pub(crate) fn laplacian_triplets(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
) -> Vec<Triplet<usize, usize, f64>> {
    // Edge weights w(i, j) with i < j, summed over the adjacent triangles.
    let mut weights: HashMap<(usize, usize), f64> = HashMap::new();
    let mut add = |apex: usize, a: usize, b: usize| {
        let w = half_cotangent(positions[apex], positions[a], positions[b]);
        let key = if a < b { (a, b) } else { (b, a) };
        *weights.entry(key).or_insert(0.0) += w;
    };
    for tri in triangles {
        let [a, b, c] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
        add(a, b, c);
        add(b, c, a);
        add(c, a, b);
    }

    let mut diagonal = vec![0.0f64; positions.len()];
    let mut triplets = Vec::with_capacity(weights.len() * 2 + positions.len());
    for (&(i, j), &w) in &weights {
        triplets.push(Triplet::new(i, j, -w));
        triplets.push(Triplet::new(j, i, -w));
        diagonal[i] += w;
        diagonal[j] += w;
    }
    for (i, &d) in diagonal.iter().enumerate() {
        triplets.push(Triplet::new(i, i, d));
    }
    triplets
}

/// The symmetric cotangent Laplacian of `positions` and `triangles` as a
/// sparse matrix. It is positive semi-definite with a one-dimensional null
/// space (the constants), so it must be anchored or regularised before a
/// Cholesky solve.
pub fn cotangent_laplacian(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
) -> SparseColMat<usize, f64> {
    let n = positions.len();
    let triplets = laplacian_triplets(positions, triangles);
    SparseColMat::try_new_from_triplets(n, n, &triplets)
        .expect("cotangent Laplacian triplets are in range and well-formed")
}

/// The cotangent Laplacian of a mesh's live triangulation.
pub fn cotangent_laplacian_of(mesh: &RawMesh) -> SparseColMat<usize, f64> {
    cotangent_laplacian(&mesh_positions(mesh), &mesh_triangles(mesh))
}

/// Barycentric vertex areas: a third of each incident triangle's area. These
/// form the lumped mass matrix that pairs with the Laplacian.
pub fn vertex_areas(positions: &[DVec3], triangles: &[[u32; 3]]) -> Vec<f64> {
    let mut areas = vec![0.0f64; positions.len()];
    for tri in triangles {
        let [a, b, c] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
        let area = (positions[b] - positions[a])
            .cross(positions[c] - positions[a])
            .length()
            * 0.5;
        let third = area / 3.0;
        areas[a] += third;
        areas[b] += third;
        areas[c] += third;
    }
    areas
}

/// A mesh's vertex positions as `f64` vectors.
pub fn mesh_positions(mesh: &RawMesh) -> Vec<DVec3> {
    mesh.positions()
        .iter()
        .map(|p| DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
        .collect()
}

/// A mesh's triangulated faces as vertex-index triples.
pub fn mesh_triangles(mesh: &RawMesh) -> Vec<[u32; 3]> {
    // `triangles()` yields a flat multiple of three indices.
    mesh.triangles().as_chunks::<3>().0.to_vec()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_cotangent_of_a_right_angle_is_zero() {
        // A 90° corner has cotangent 0.
        let apex = DVec3::new(0.0, 0.0, 0.0);
        let a = DVec3::new(1.0, 0.0, 0.0);
        let b = DVec3::new(0.0, 1.0, 0.0);
        assert!(half_cotangent(apex, a, b).abs() < 1e-12);
    }

    #[test]
    fn half_cotangent_matches_a_known_angle() {
        // A 45° corner: cot 45° = 1, so half is 0.5.
        let apex = DVec3::new(0.0, 0.0, 0.0);
        let a = DVec3::new(1.0, 0.0, 0.0);
        let b = DVec3::new(1.0, 1.0, 0.0);
        assert!((half_cotangent(apex, a, b) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn every_laplacian_row_sums_to_zero() {
        // Two triangles sharing an edge, forming a unit square.
        let positions = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
        ];
        let triangles = [[0u32, 1, 2], [0, 2, 3]];
        let triplets = laplacian_triplets(&positions, &triangles);
        let mut row_sums = vec![0.0f64; positions.len()];
        for t in &triplets {
            row_sums[t.row] += t.val;
        }
        for s in row_sums {
            assert!(s.abs() < 1e-9, "row sum {s} is not zero");
        }
    }

    #[test]
    fn the_laplacian_is_symmetric() {
        let positions = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(0.5, 1.5, 0.3),
        ];
        let triangles = [[0u32, 1, 2]];
        let triplets = laplacian_triplets(&positions, &triangles);
        let mut m: HashMap<(usize, usize), f64> = HashMap::new();
        for t in &triplets {
            *m.entry((t.row, t.col)).or_insert(0.0) += t.val;
        }
        for (&(i, j), &v) in &m {
            let vt = m.get(&(j, i)).copied().unwrap_or(0.0);
            assert!((v - vt).abs() < 1e-12, "L[{i},{j}] != L[{j},{i}]");
        }
    }

    #[test]
    fn vertex_areas_sum_to_the_surface_area() {
        // Unit square = area 1, split into two triangles.
        let positions = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
        ];
        let triangles = [[0u32, 1, 2], [0, 2, 3]];
        let total: f64 = vertex_areas(&positions, &triangles).iter().sum();
        assert!((total - 1.0).abs() < 1e-12, "total area {total}");
    }
}
