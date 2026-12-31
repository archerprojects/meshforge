//! As-Rigid-As-Possible surface modelling (Sorkine and Alexa, SGP 2007):
//! vertex groups moved to target points, the rest of the surface following as
//! rigidly as it can (production notes §2 item 44). No skeleton and no
//! skinning weights (Microsoft US7872653, mesh puppetry).
//!
//! The energy
//! `E = Σ_i Σ_{j∈N(i)} w_ij ‖(p′_i − p′_j) − R_i (p_i − p_j)‖²`
//! is minimised by alternating two steps:
//!
//! * **local** — with the positions fixed, each vertex's optimal rotation
//!   `R_i` is the best-fit rotation of its cotangent-weighted edge covariance
//!   (a 3×3 Procrustes fit, [`crate::rotation::best_fit_rotation`]);
//! * **global** — with the rotations fixed, the positions solve the sparse
//!   system `(L + W) p′ = b`, where `L` is the cotangent Laplacian, `W` holds
//!   the constraint weights, and `b_i = Σ_j ½ w_ij (R_i + R_j)(p_i − p_j)`
//!   plus the constraint pull.
//!
//! `L + W` does not change between iterations, so it is factored once with the
//! foundation's [`SpdCholesky`](crate::solve::SpdCholesky) and reused.

use crate::editing::EditConstraint;
use crate::laplacian::laplacian_triplets;
use crate::rotation::best_fit_rotation;
use crate::solve::{SolveError, SpdCholesky};
use faer::sparse::{SparseColMat, Triplet};
use forge_geom::{DMat3, DVec3};
use std::collections::HashMap;

/// Deforms a surface as-rigid-as-possible so the constrained vertices reach
/// their targets. `weight` is how hard the constraints pull (a large value
/// holds anchors tightly); `iterations` is the number of local/global rounds
/// (a handful is usually enough). At least one constraint is required.
pub fn arap(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    constraints: &[EditConstraint],
    weight: f64,
    iterations: usize,
) -> Result<Vec<DVec3>, SolveError> {
    let edges = cotangent_edges(positions, triangles);
    let system = system_matrix(&edges, constraints, weight);
    let chol = SpdCholesky::factor(&system)?;

    // Start from the rotation-free global solve (every R_i the identity).
    let identity = vec![DMat3::IDENTITY; positions.len()];
    let mut current = chol.solve_vec3(&rhs(&edges, positions, &identity, constraints, weight));

    for _ in 1..iterations.max(1) {
        let rotations = local_rotations(&edges, positions, &current);
        current = chol.solve_vec3(&rhs(&edges, positions, &rotations, constraints, weight));
    }
    Ok(current)
}

/// Cotangent edge weights `w_ij = −L_ij` as per-vertex `(neighbour, weight)`
/// lists (the Laplacian's off-diagonals, negated).
fn cotangent_edges(positions: &[DVec3], triangles: &[[u32; 3]]) -> Vec<Vec<(usize, f64)>> {
    let n = positions.len();
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); n];
    for t in &laplacian_triplets(positions, triangles) {
        if t.row != t.col {
            *rows[t.row].entry(t.col).or_insert(0.0) += -t.val;
        }
    }
    rows.into_iter().map(|m| m.into_iter().collect()).collect()
}

/// The SPD system matrix `A = L + W`: off-diagonal `−w_ij`, diagonal the row's
/// weight sum plus the constraint weight.
fn system_matrix(
    edges: &[Vec<(usize, f64)>],
    constraints: &[EditConstraint],
    weight: f64,
) -> SparseColMat<usize, f64> {
    let n = edges.len();
    let mut acc: Vec<HashMap<usize, f64>> = vec![HashMap::new(); n];
    for (i, nb) in edges.iter().enumerate() {
        let mut diag = 0.0;
        for &(j, w) in nb {
            *acc[i].entry(j).or_insert(0.0) += -w;
            diag += w;
        }
        *acc[i].entry(i).or_insert(0.0) += diag;
    }
    for c in constraints {
        *acc[c.vertex].entry(c.vertex).or_insert(0.0) += weight;
    }
    let mut triplets = Vec::new();
    for (i, row) in acc.iter().enumerate() {
        for (&j, &v) in row {
            if v != 0.0 {
                triplets.push(Triplet::new(i, j, v));
            }
        }
    }
    SparseColMat::try_new_from_triplets(n, n, &triplets)
        .expect("ARAP system triplets are in range and well-formed")
}

/// The right-hand side `b_i = Σ_j ½ w_ij (R_i + R_j)(p_i − p_j)` plus the
/// constraint pull `W t`.
fn rhs(
    edges: &[Vec<(usize, f64)>],
    rest: &[DVec3],
    rotations: &[DMat3],
    constraints: &[EditConstraint],
    weight: f64,
) -> Vec<DVec3> {
    let mut b = vec![DVec3::ZERO; edges.len()];
    for (i, nb) in edges.iter().enumerate() {
        let mut acc = DVec3::ZERO;
        for &(j, w) in nb {
            let edge = rest[i] - rest[j];
            let r = rotations[i] + rotations[j];
            acc += (r * edge) * (0.5 * w);
        }
        b[i] = acc;
    }
    for c in constraints {
        b[c.vertex] += c.target * weight;
    }
    b
}

/// The per-vertex optimal rotations for the current positions: each is the
/// best-fit rotation of the cotangent-weighted covariance
/// `S_i = Σ_j w_ij (p′_i − p′_j)(p_i − p_j)ᵀ`.
fn local_rotations(edges: &[Vec<(usize, f64)>], rest: &[DVec3], current: &[DVec3]) -> Vec<DMat3> {
    edges
        .iter()
        .enumerate()
        .map(|(i, nb)| {
            let mut s = DMat3::ZERO;
            for &(j, w) in nb {
                let old = rest[i] - rest[j];
                let new = current[i] - current[j];
                s += outer(new, old) * w;
            }
            best_fit_rotation(s)
        })
        .collect()
}

/// The outer product `a · bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The ARAP energy at `current`, using the optimal rotations for it.
#[cfg(test)]
pub(crate) fn arap_energy(positions: &[DVec3], triangles: &[[u32; 3]], current: &[DVec3]) -> f64 {
    let edges = cotangent_edges(positions, triangles);
    let rotations = local_rotations(&edges, positions, current);
    let mut e = 0.0;
    for (i, nb) in edges.iter().enumerate() {
        for &(j, w) in nb {
            let d = (current[i] - current[j]) - rotations[i] * (positions[i] - positions[j]);
            e += w * d.length_squared();
        }
    }
    e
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

    /// A 2×3 flat strip (six vertices), four triangles.
    fn strip() -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let positions = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(2.0, 1.0, 0.0),
        ];
        let triangles = vec![[0u32, 2, 1], [1, 2, 3], [2, 4, 3], [3, 4, 5]];
        (positions, triangles)
    }

    #[test]
    fn a_rigid_rotation_is_reproduced() {
        let (positions, triangles) = square_with_centre();
        let rot = DMat3::from_rotation_z(0.6);
        let pivot = DVec3::new(0.5, 0.5, 0.0);
        let rigid = |p: DVec3| pivot + rot * (p - pivot);
        let constraints: Vec<_> = (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: rigid(positions[v]),
            })
            .collect();
        let out = arap(&positions, &triangles, &constraints, 1e6, 6).unwrap();
        assert!(
            (out[4] - rigid(positions[4])).length() < 1e-4,
            "{:?}",
            out[4]
        );
    }

    #[test]
    fn a_translation_is_reproduced() {
        let (positions, triangles) = square_with_centre();
        let t = DVec3::new(-1.0, 2.0, 0.5);
        let constraints: Vec<_> = (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: positions[v] + t,
            })
            .collect();
        let out = arap(&positions, &triangles, &constraints, 1e6, 4).unwrap();
        assert!((out[4] - (positions[4] + t)).length() < 1e-6);
    }

    #[test]
    fn bending_a_strip_keeps_edge_lengths() {
        let (positions, triangles) = strip();
        // Hold the near edge; rotate the far edge 90° up about the y axis.
        let rot = DMat3::from_rotation_y(std::f64::consts::FRAC_PI_2);
        let far_pivot = DVec3::new(2.0, 0.0, 0.0);
        let constraints = vec![
            EditConstraint {
                vertex: 0,
                target: positions[0],
            },
            EditConstraint {
                vertex: 1,
                target: positions[1],
            },
            EditConstraint {
                vertex: 4,
                target: positions[4],
            },
            EditConstraint {
                vertex: 5,
                target: far_pivot + rot * (positions[5] - far_pivot),
            },
        ];
        let out = arap(&positions, &triangles, &constraints, 1e6, 10).unwrap();
        // The cross edges (width 1) must keep their length.
        for (a, b) in [(0usize, 1usize), (2, 3), (4, 5)] {
            let w = (out[a] - out[b]).length();
            assert!((w - 1.0).abs() < 0.1, "edge {a}-{b} width {w}");
        }
    }

    #[test]
    fn the_energy_does_not_rise_with_more_iterations() {
        let (positions, triangles) = strip();
        let rot = DMat3::from_rotation_y(1.0);
        let far_pivot = DVec3::new(2.0, 0.0, 0.0);
        let constraints = vec![
            EditConstraint {
                vertex: 0,
                target: positions[0],
            },
            EditConstraint {
                vertex: 1,
                target: positions[1],
            },
            EditConstraint {
                vertex: 4,
                target: far_pivot + rot * (positions[4] - far_pivot),
            },
            EditConstraint {
                vertex: 5,
                target: far_pivot + rot * (positions[5] - far_pivot),
            },
        ];
        let few = arap(&positions, &triangles, &constraints, 1e6, 1).unwrap();
        let many = arap(&positions, &triangles, &constraints, 1e6, 8).unwrap();
        let e_few = arap_energy(&positions, &triangles, &few);
        let e_many = arap_energy(&positions, &triangles, &many);
        assert!(e_many <= e_few + 1e-9, "energy rose: {e_few} -> {e_many}");
    }

    #[test]
    fn anchors_are_held_to_their_targets() {
        let (positions, triangles) = square_with_centre();
        let constraints = vec![
            EditConstraint {
                vertex: 0,
                target: positions[0],
            },
            EditConstraint {
                vertex: 2,
                target: DVec3::new(1.4, 1.4, 0.3),
            },
        ];
        let out = arap(&positions, &triangles, &constraints, 1e6, 5).unwrap();
        assert!((out[0] - positions[0]).length() < 1e-3);
        assert!((out[2] - DVec3::new(1.4, 1.4, 0.3)).length() < 1e-3);
    }
}
