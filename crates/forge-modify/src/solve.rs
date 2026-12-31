//! Sparse symmetric-positive-definite solves, the numerical core the modify
//! tools share (production notes §2 item 44). A cached Cholesky factorisation
//! is reused across the three coordinate right-hand sides and across tools
//! that solve the same system more than once.

use faer::Side;
use faer::prelude::*;
use faer::sparse::SparseColMat;
use forge_geom::DVec3;

/// A sparse Cholesky factorisation could not be formed — the matrix was not
/// symmetric positive-definite (an unanchored Laplacian, for instance).
#[derive(Debug)]
pub struct SolveError(String);

impl std::fmt::Display for SolveError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "sparse Cholesky failed: {}", self.0)
    }
}

impl std::error::Error for SolveError {}

/// A cached Cholesky factorisation of a symmetric positive-definite sparse
/// matrix, ready to solve one or more right-hand sides.
pub struct SpdCholesky {
    llt: faer::sparse::linalg::solvers::Llt<usize, f64>,
    n: usize,
}

impl SpdCholesky {
    /// Factorises the SPD matrix `a`; only its lower triangle is read, so a
    /// full symmetric matrix (as [`super::cotangent_laplacian`] returns, once
    /// anchored) is accepted.
    pub fn factor(a: &SparseColMat<usize, f64>) -> Result<Self, SolveError> {
        let n = a.nrows();
        let llt = a
            .sp_cholesky(Side::Lower)
            .map_err(|e| SolveError(format!("{e:?}")))?;
        Ok(Self { llt, n })
    }

    /// The system's dimension.
    pub fn dim(&self) -> usize {
        self.n
    }

    /// Solves `A x = b` for a single right-hand side.
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        assert_eq!(b.len(), self.n, "right-hand side length matches the system");
        let rhs = Mat::from_fn(self.n, 1, |i, _| b[i]);
        let x = self.llt.solve(&rhs);
        (0..self.n).map(|i| x[(i, 0)]).collect()
    }

    /// Solves the three coordinate systems `A X = B` at once, one column per
    /// axis — the usual case, where the right-hand side is a field of points.
    pub fn solve_vec3(&self, b: &[DVec3]) -> Vec<DVec3> {
        assert_eq!(b.len(), self.n, "right-hand side length matches the system");
        let rhs = Mat::from_fn(self.n, 3, |i, j| b[i].to_array()[j]);
        let x = self.llt.solve(&rhs);
        (0..self.n)
            .map(|i| DVec3::new(x[(i, 0)], x[(i, 1)], x[(i, 2)]))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use faer::sparse::{SparseColMat, Triplet};

    /// The 1-D Laplacian `tridiag(-1, 2, -1)`, which is SPD.
    fn tridiagonal(n: usize) -> SparseColMat<usize, f64> {
        let mut t = Vec::new();
        for i in 0..n {
            t.push(Triplet::new(i, i, 2.0));
            if i + 1 < n {
                t.push(Triplet::new(i + 1, i, -1.0));
                t.push(Triplet::new(i, i + 1, -1.0));
            }
        }
        SparseColMat::try_new_from_triplets(n, n, &t).unwrap()
    }

    #[test]
    fn it_solves_a_known_spd_system() {
        let a = tridiagonal(3);
        let chol = SpdCholesky::factor(&a).unwrap();
        // A x = [1, 2, 3] has the exact solution [2.5, 4, 3.5].
        let x = chol.solve(&[1.0, 2.0, 3.0]);
        let want = [2.5, 4.0, 3.5];
        for (got, want) in x.iter().zip(want) {
            assert!((got - want).abs() < 1e-9, "{got} != {want}");
        }
    }

    #[test]
    fn an_anchored_laplacian_solves_with_a_small_residual() {
        use crate::laplacian::laplacian_triplets;
        // A unit square (two triangles); anchor every vertex with + I so the
        // system is SPD, then check the residual of A x = b. The matrix is
        // built, sparse and dense, from the same triplets, so the test leans
        // on no sparse-accessor API.
        let positions = [
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
        ];
        let triangles = [[0u32, 1, 2], [0, 2, 3]];
        let n = positions.len();

        // A = L + I.
        let mut triplets = laplacian_triplets(&positions, &triangles);
        for i in 0..n {
            triplets.push(Triplet::new(i, i, 1.0));
        }
        let a = SparseColMat::try_new_from_triplets(n, n, &triplets).unwrap();
        let chol = SpdCholesky::factor(&a).unwrap();

        // The same triplets as a dense matrix (duplicates summed).
        let mut dense = vec![vec![0.0f64; n]; n];
        for t in &triplets {
            dense[t.row][t.col] += t.val;
        }

        let b = [1.0, -2.0, 0.5, 3.0];
        let x = chol.solve(&b);
        let mut max_r = 0.0f64;
        for (i, row) in dense.iter().enumerate() {
            let ax: f64 = row.iter().zip(&x).map(|(a, xk)| a * xk).sum();
            max_r = max_r.max((ax - b[i]).abs());
        }
        assert!(max_r < 1e-9, "residual {max_r} too large");
    }

    #[test]
    fn it_solves_three_coordinates_at_once() {
        let a = tridiagonal(3);
        let chol = SpdCholesky::factor(&a).unwrap();
        let b = [
            DVec3::new(1.0, 0.0, 1.0),
            DVec3::new(2.0, 0.0, 2.0),
            DVec3::new(3.0, 0.0, 3.0),
        ];
        let x = chol.solve_vec3(&b);
        // x and z columns share the [1,2,3] right-hand side → [2.5, 4, 3.5];
        // the y column is zero.
        assert!((x[0].x - 2.5).abs() < 1e-9);
        assert!((x[1].x - 4.0).abs() < 1e-9);
        assert!((x[2].x - 3.5).abs() < 1e-9);
        assert!(x[0].y.abs() < 1e-9 && x[1].y.abs() < 1e-9 && x[2].y.abs() < 1e-9);
        assert!((x[2].z - 3.5).abs() < 1e-9);
    }
}
