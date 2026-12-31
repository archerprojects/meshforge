//! Unsharp Masking Geometry (Herholz et al., Computers & Graphics 66, 2017):
//! the surface smoothed, the difference scaled and added back (production
//! notes §2 item 44).
//!
//! As in image unsharp masking, the surface is blurred, the lost detail
//! (`original − smoothed`) is scaled, and the scaled detail is added back:
//! `x′ = x + λ (x − x_s)`. A positive `λ` sharpens — surface relief is
//! exaggerated; `λ = −1` returns the smoothed surface; `λ = 0` returns the
//! input unchanged.
//!
//! Smoothing is one implicit (backward-Euler) Laplacian step: `x_s` solves
//! `(M + t L) x_s = M x`, with `M` the lumped vertex-area mass and `L` the
//! cotangent Laplacian. The matrix is symmetric positive-definite (positive
//! mass plus the PSD Laplacian), so it is factored with the foundation's
//! [`SpdCholesky`](crate::solve::SpdCholesky).
//!
//! This is the plain smooth-difference-scale-add, not the region-clustering /
//! angle-raising variant (Adobe US9520001).

use crate::laplacian::{laplacian_triplets, vertex_areas};
use crate::solve::{SolveError, SpdCholesky};
use faer::sparse::{SparseColMat, Triplet};
use forge_geom::DVec3;
use std::collections::HashMap;

/// Implicitly smooths the surface by one backward-Euler Laplacian step of size
/// `t` (larger `t` smooths more). Returns the smoothed positions.
pub fn smooth(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    t: f64,
) -> Result<Vec<DVec3>, SolveError> {
    let n = positions.len();
    let areas = vertex_areas(positions, triangles);

    // A = M + t L.
    let mut acc: HashMap<(usize, usize), f64> = HashMap::new();
    for tri in &laplacian_triplets(positions, triangles) {
        *acc.entry((tri.row, tri.col)).or_insert(0.0) += t * tri.val;
    }
    for (i, &area) in areas.iter().enumerate() {
        *acc.entry((i, i)).or_insert(0.0) += area;
    }
    let triplets: Vec<_> = acc
        .into_iter()
        .filter(|&(_, v)| v != 0.0)
        .map(|((i, j), v)| Triplet::new(i, j, v))
        .collect();
    let a = SparseColMat::try_new_from_triplets(n, n, &triplets)
        .expect("smoothing-system triplets are in range and well-formed");
    let chol = SpdCholesky::factor(&a)?;

    // b = M x.
    let b: Vec<DVec3> = positions
        .iter()
        .zip(&areas)
        .map(|(p, &area)| *p * area)
        .collect();
    Ok(chol.solve_vec3(&b))
}

/// Unsharp-masks the surface: smooth by `smoothing`, then add the detail back
/// scaled by `amount`. `amount > 0` sharpens; `amount = 0` returns the input;
/// `amount = −1` returns the smoothed surface.
pub fn unsharp_mask(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    smoothing: f64,
    amount: f64,
) -> Result<Vec<DVec3>, SolveError> {
    if amount == 0.0 {
        return Ok(positions.to_vec());
    }
    let smoothed = smooth(positions, triangles, smoothing)?;
    Ok(positions
        .iter()
        .zip(&smoothed)
        .map(|(p, s)| *p + (*p - *s) * amount)
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit square with a centre vertex, fanned into four triangles.
    fn square_with_centre() -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let positions = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
            DVec3::new(0.5, 0.5, 0.0),
        ];
        let triangles = vec![[0u32, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
        (positions, triangles)
    }

    fn bumped() -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let (mut p, tris) = square_with_centre();
        p[4].z = 0.5;
        (p, tris)
    }

    #[test]
    fn zero_amount_returns_the_input() {
        let (positions, triangles) = bumped();
        let out = unsharp_mask(&positions, &triangles, 0.5, 0.0).unwrap();
        assert_eq!(out, positions);
    }

    #[test]
    fn smoothing_reduces_a_bump() {
        let (positions, triangles) = bumped();
        let s = smooth(&positions, &triangles, 0.5).unwrap();
        assert!(s[4].z < positions[4].z, "centre not smoothed: {}", s[4].z);
        assert!(s[4].z > 0.0, "centre overshot flat: {}", s[4].z);
    }

    #[test]
    fn a_positive_amount_exaggerates_a_bump() {
        let (positions, triangles) = bumped();
        let out = unsharp_mask(&positions, &triangles, 0.5, 1.0).unwrap();
        assert!(
            out[4].z > positions[4].z,
            "bump not exaggerated: {} vs {}",
            out[4].z,
            positions[4].z
        );
    }

    #[test]
    fn amount_minus_one_equals_the_smoothed_surface() {
        let (positions, triangles) = bumped();
        let smoothed = smooth(&positions, &triangles, 0.5).unwrap();
        let out = unsharp_mask(&positions, &triangles, 0.5, -1.0).unwrap();
        let err = out
            .iter()
            .zip(&smoothed)
            .map(|(a, b)| (*a - *b).length())
            .fold(0.0, f64::max);
        assert!(err < 1e-9, "not equal to the smoothed surface: {err}");
    }

    #[test]
    fn a_flat_interior_vertex_stays_put_under_smoothing() {
        // On a flat mesh the interior Laplacian is zero, so the centre does not
        // move (the boundary may shrink, which is not tested here).
        let (positions, triangles) = square_with_centre();
        let s = smooth(&positions, &triangles, 1.0).unwrap();
        assert!(
            (s[4] - positions[4]).length() < 1e-9,
            "centre moved: {:?}",
            s[4]
        );
    }
}
