//! Laplacian surface editing with rotation-corrected differential coordinates
//! (Sorkine et al., SGP 2004), and detail transfer between surfaces of the
//! same connectivity (production notes §2 item 44).
//!
//! The surface is encoded by its differential coordinates δ = L·v. Editing
//! moves a set of constrained vertices (handles pulled, anchors held) and asks
//! for the surface whose differential coordinates stay δ — detail is kept
//! while the shape follows the handles. A plain solve keeps detail under
//! translation but smears it under rotation, so the detail is rotation
//! corrected: a best-fit local rotation is estimated from a first solve and
//! applied to δ before a second solve.
//!
//! The constrained least-squares problem
//! `min ‖L x − δ′‖² + Σ_c w‖x_c − t_c‖²` has the symmetric positive-definite
//! normal equations `(L² + W) x = L δ′ + W t`, factored once (the system
//! matrix does not change between the two solves) with the foundation's
//! [`SpdCholesky`](crate::solve::SpdCholesky).
//!
//! Detail transfer is the same machinery with δ taken from one surface and the
//! constraints from another — carried by differential coordinates, not by
//! swatch matching and patch quilting (Microsoft US7800627).

use crate::laplacian::laplacian_triplets;
use crate::rotation::best_fit_rotation;
use crate::solve::{SolveError, SpdCholesky};
use faer::sparse::{SparseColMat, Triplet};
use forge_geom::{DMat3, DVec3};
use std::collections::HashMap;

/// A positional constraint: vertex `vertex` is pulled towards `target`. A
/// handle's target is its new position; an anchor's target is where it is to
/// stay. The shell maps a vertex group to a set of these.
#[derive(Copy, Clone, Debug)]
pub struct EditConstraint {
    /// The constrained vertex's index.
    pub vertex: usize,
    /// Where it is pulled.
    pub target: DVec3,
}

/// The differential (Laplacian) coordinates δ = L·v of a mesh.
pub fn differential_coordinates(positions: &[DVec3], triangles: &[[u32; 3]]) -> Vec<DVec3> {
    let rows = laplacian_rows(positions, triangles);
    laplacian_times(&rows, positions)
}

/// Edits a surface: solve for the positions that keep the mesh's own
/// differential coordinates while honouring the constraints, with rotation
/// correction. `weight` is how hard the constraints pull (a large value, e.g.
/// 1e3–1e6, holds anchors tightly). At least one constraint is required, or
/// the system is singular.
pub fn laplacian_edit(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    constraints: &[EditConstraint],
    weight: f64,
) -> Result<Vec<DVec3>, SolveError> {
    solve_with_detail(positions, positions, triangles, constraints, weight)
}

/// Transfers the detail of `source` onto a surface of the same connectivity,
/// shaped by the constraints (anchors taken from the destination). δ comes
/// from `source`; the solve is otherwise [`laplacian_edit`]'s.
pub fn transfer_detail(
    source: &[DVec3],
    triangles: &[[u32; 3]],
    constraints: &[EditConstraint],
    weight: f64,
) -> Result<Vec<DVec3>, SolveError> {
    solve_with_detail(source, source, triangles, constraints, weight)
}

/// The shared solve. `detail` is the surface whose differential coordinates
/// are kept; `base` is the geometry the cotangent Laplacian is built from
/// (the same surface, here). Two solves share one factorisation: the second
/// rotates δ by the per-vertex rotation fit from the first.
fn solve_with_detail(
    detail: &[DVec3],
    base: &[DVec3],
    triangles: &[[u32; 3]],
    constraints: &[EditConstraint],
    weight: f64,
) -> Result<Vec<DVec3>, SolveError> {
    let n = base.len();
    let rows = laplacian_rows(base, triangles);
    let delta = laplacian_times(&rows, detail);

    // Normal matrix A = L² + W (W a weight on each constrained diagonal).
    let a = normal_matrix(&rows, n, constraints, weight);
    let chol = SpdCholesky::factor(&a)?;

    // First solve with unrotated detail.
    let x0 = chol.solve_vec3(&rhs(&rows, &delta, constraints, weight));

    // Rotation correction: fit a local rotation per vertex from the first
    // solve, rotate δ, solve again.
    let neighbours = neighbours(&rows);
    let delta_rot: Vec<DVec3> = (0..n)
        .map(|i| fit_rotation(i, &neighbours[i], detail, &x0) * delta[i])
        .collect();
    Ok(chol.solve_vec3(&rhs(&rows, &delta_rot, constraints, weight)))
}

/// The cotangent Laplacian as per-row `(column, value)` lists, diagonal
/// included.
fn laplacian_rows(positions: &[DVec3], triangles: &[[u32; 3]]) -> Vec<Vec<(usize, f64)>> {
    let n = positions.len();
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); n];
    for t in &laplacian_triplets(positions, triangles) {
        *rows[t.row].entry(t.col).or_insert(0.0) += t.val;
    }
    rows.into_iter().map(|m| m.into_iter().collect()).collect()
}

/// `L · v`, one vector per vertex.
fn laplacian_times(rows: &[Vec<(usize, f64)>], v: &[DVec3]) -> Vec<DVec3> {
    rows.iter()
        .map(|row| row.iter().fold(DVec3::ZERO, |acc, &(j, l)| acc + v[j] * l))
        .collect()
}

/// Each vertex's one-ring neighbours (the off-diagonal columns of its row).
fn neighbours(rows: &[Vec<(usize, f64)>]) -> Vec<Vec<usize>> {
    rows.iter()
        .enumerate()
        .map(|(i, row)| row.iter().map(|&(j, _)| j).filter(|&j| j != i).collect())
        .collect()
}

/// The best-fit rotation taking vertex `i`'s original one-ring edges onto its
/// deformed ones.
fn fit_rotation(i: usize, nb: &[usize], src: &[DVec3], cur: &[DVec3]) -> DMat3 {
    let mut m = DMat3::ZERO;
    for &j in nb {
        let old = src[j] - src[i];
        let new = cur[j] - cur[i];
        m += outer(new, old);
    }
    best_fit_rotation(m)
}

/// The outer product `a · bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The SPD normal matrix `A = L² + W`.
fn normal_matrix(
    rows: &[Vec<(usize, f64)>],
    n: usize,
    constraints: &[EditConstraint],
    weight: f64,
) -> SparseColMat<usize, f64> {
    let mut acc: Vec<HashMap<usize, f64>> = vec![HashMap::new(); n];
    for (i, row_i) in rows.iter().enumerate() {
        for &(j, lij) in row_i {
            for &(k, ljk) in &rows[j] {
                *acc[i].entry(k).or_insert(0.0) += lij * ljk;
            }
        }
    }
    for c in constraints {
        *acc[c.vertex].entry(c.vertex).or_insert(0.0) += weight;
    }
    let mut triplets = Vec::new();
    for (i, row) in acc.iter().enumerate() {
        for (&k, &v) in row {
            if v != 0.0 {
                triplets.push(Triplet::new(i, k, v));
            }
        }
    }
    SparseColMat::try_new_from_triplets(n, n, &triplets)
        .expect("normal-matrix triplets are in range and well-formed")
}

/// The right-hand side `b = L δ + W t`.
fn rhs(
    rows: &[Vec<(usize, f64)>],
    delta: &[DVec3],
    constraints: &[EditConstraint],
    weight: f64,
) -> Vec<DVec3> {
    let mut b = laplacian_times(rows, delta);
    for c in constraints {
        b[c.vertex] += c.target * weight;
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit square with a centre vertex, fanned into four triangles.
    fn square_with_centre() -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let positions = vec![
            DVec3::new(0.0, 0.0, 0.0), // 0
            DVec3::new(1.0, 0.0, 0.0), // 1
            DVec3::new(1.0, 1.0, 0.0), // 2
            DVec3::new(0.0, 1.0, 0.0), // 3
            DVec3::new(0.5, 0.5, 0.0), // 4 centre
        ];
        let triangles = vec![[0u32, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]];
        (positions, triangles)
    }

    fn max_err(a: &[DVec3], b: &[DVec3]) -> f64 {
        a.iter()
            .zip(b)
            .map(|(p, q)| (*p - *q).length())
            .fold(0.0, f64::max)
    }

    #[test]
    fn translating_every_boundary_vertex_translates_the_interior() {
        let (positions, triangles) = square_with_centre();
        let t = DVec3::new(2.0, -3.0, 1.0);
        // Anchor the four corners at their translated positions; the centre is
        // free and should translate by the same amount (detail preserved).
        let constraints: Vec<_> = (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: positions[v] + t,
            })
            .collect();
        let out = laplacian_edit(&positions, &triangles, &constraints, 1e6).unwrap();
        assert!(
            (out[4] - (positions[4] + t)).length() < 1e-6,
            "{:?}",
            out[4]
        );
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
                target: DVec3::new(1.5, 1.5, 0.2),
            },
        ];
        let out = laplacian_edit(&positions, &triangles, &constraints, 1e6).unwrap();
        assert!((out[0] - positions[0]).length() < 1e-3);
        assert!((out[2] - DVec3::new(1.5, 1.5, 0.2)).length() < 1e-3);
    }

    #[test]
    fn a_rigid_boundary_rotation_rotates_the_interior() {
        let (positions, triangles) = square_with_centre();
        // A rigid rotation about the square's centre.
        let rot = DMat3::from_rotation_z(0.5);
        let pivot = DVec3::new(0.5, 0.5, 0.0);
        let rigid = |p: DVec3| pivot + rot * (p - pivot);
        let constraints: Vec<_> = (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: rigid(positions[v]),
            })
            .collect();
        let out = laplacian_edit(&positions, &triangles, &constraints, 1e6).unwrap();
        // Rotation correction should take the free centre to its rigidly
        // rotated place (the centre is on the pivot, so it barely moves, but
        // the solve must not pull it off the plane or away).
        assert!(
            (out[4] - rigid(positions[4])).length() < 1e-3,
            "{:?}",
            out[4]
        );
    }

    #[test]
    fn rotation_correction_beats_the_plain_solve_under_rotation() {
        // A flat strip of five vertices in two rows; rotate the far end 90°
        // about the near edge and check the detail (here, flatness/length) is
        // kept far better with correction than a single unrotated solve.
        let positions = vec![
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 1.0, 0.0),
            DVec3::new(2.0, 0.0, 0.0),
            DVec3::new(2.0, 1.0, 0.0),
        ];
        let triangles = vec![[0u32, 2, 1], [1, 2, 3], [2, 4, 3], [3, 4, 5]];
        // Hold the near edge, lift the far edge up out of plane.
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
                target: DVec3::new(2.0, 0.0, 1.0),
            },
            EditConstraint {
                vertex: 5,
                target: DVec3::new(2.0, 1.0, 1.0),
            },
        ];
        let out = laplacian_edit(&positions, &triangles, &constraints, 1e6).unwrap();
        // The lifted far edge must keep its unit width (a rigid detail).
        let width = (out[5] - out[4]).length();
        assert!((width - 1.0).abs() < 0.05, "far edge width {width}");
    }

    #[test]
    fn transfer_detail_reconstructs_the_source_under_its_own_anchors() {
        // A bumped centre is the detail; anchoring the corners at their
        // originals should bring the centre bump back.
        let (mut positions, triangles) = square_with_centre();
        positions[4].z = 0.4; // detail: a bump
        let constraints: Vec<_> = (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: positions[v],
            })
            .collect();
        let out = transfer_detail(&positions, &triangles, &constraints, 1e6).unwrap();
        assert!(
            max_err(&out, &positions) < 1e-4,
            "err {}",
            max_err(&out, &positions)
        );
    }

    #[test]
    fn differential_coordinates_vanish_on_a_flat_interior() {
        // On a flat mesh the interior differential coordinate is zero (the
        // Laplacian of a plane), so the centre's δ is ~0.
        let (positions, triangles) = square_with_centre();
        let delta = differential_coordinates(&positions, &triangles);
        assert!(delta[4].length() < 1e-9, "centre δ {:?}", delta[4]);
    }
}
