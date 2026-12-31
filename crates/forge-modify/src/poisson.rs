//! Poisson merging (Yu et al., TOG 2004): a gradient-domain blend of a part
//! into a surface along a boundary curve (production notes §2 item 44; free to
//! use, US7589720 lapsed in 2013).
//!
//! The position map is reconstructed from a guidance gradient field. For a
//! per-triangle guidance `g` (the gradients of the part being grafted), the
//! surface whose gradients best match it, with the boundary held, minimises
//! `Σ_t A_t ‖∇p′ − g‖²`. Its normal equations are the Poisson system
//! `(GᵀA G) p′ = GᵀA g`, where `G` is the per-triangle linear gradient
//! operator and `A` the triangle areas. The stiffness `M = GᵀA G` is the
//! cotangent Laplacian; assembling the solve from `G` directly makes the
//! identity exact — guidance equal to the mesh's own gradients reconstructs
//! the mesh.
//!
//! Boundary vertices enter as soft [`EditConstraint`]s, so moving the boundary
//! while keeping the guidance blends the part onto its new seat.

use crate::editing::EditConstraint;
use crate::solve::{SolveError, SpdCholesky};
use faer::sparse::{SparseColMat, Triplet};
use forge_geom::{DMat3, DVec3};
use std::collections::HashMap;

/// A triangle's area and unit normal. A degenerate triangle returns zero area
/// and a zero normal.
pub fn face_area_normal(p0: DVec3, p1: DVec3, p2: DVec3) -> (f64, DVec3) {
    let cross = (p1 - p0).cross(p2 - p0);
    let len = cross.length();
    if len > 0.0 {
        (0.5 * len, cross / len)
    } else {
        (0.0, DVec3::ZERO)
    }
}

/// The three linear-basis gradients of a triangle `(a, b, c)` and its area.
/// `∇f = fa·g[0] + fb·g[1] + fc·g[2]` for a field linear over the triangle;
/// each gradient is the opposite edge turned a quarter-turn in the triangle's
/// plane, scaled by `1/2A`.
fn gradient_bases(a: DVec3, b: DVec3, c: DVec3) -> ([DVec3; 3], f64) {
    let (area, n) = face_area_normal(a, b, c);
    if area == 0.0 {
        return ([DVec3::ZERO; 3], 0.0);
    }
    let s = 1.0 / (2.0 * area);
    (
        [n.cross(c - b) * s, n.cross(a - c) * s, n.cross(b - a) * s],
        area,
    )
}

/// Each triangle's gradient of the position map, as a matrix whose columns are
/// `∇x`, `∇y`, `∇z`. These are the mesh's own gradients — the guidance that
/// reconstructs it unchanged.
pub fn coordinate_gradients(positions: &[DVec3], triangles: &[[u32; 3]]) -> Vec<DMat3> {
    triangles
        .iter()
        .map(|tri| {
            let [a, b, c] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
            let (g, _) = gradient_bases(positions[a], positions[b], positions[c]);
            // Column q = ∇(coordinate q) = Σ_k p_k[q] · g[k].
            let gx = positions[a].x * g[0] + positions[b].x * g[1] + positions[c].x * g[2];
            let gy = positions[a].y * g[0] + positions[b].y * g[1] + positions[c].y * g[2];
            let gz = positions[a].z * g[0] + positions[b].z * g[1] + positions[c].z * g[2];
            DMat3::from_cols(gx, gy, gz)
        })
        .collect()
}

/// The cotangent stiffness `M = GᵀA G` as triplets (no constraints). Exposed
/// for the identity test against the foundation Laplacian.
pub(crate) fn stiffness_triplets(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
) -> Vec<Triplet<usize, usize, f64>> {
    let mut acc: HashMap<(usize, usize), f64> = HashMap::new();
    for tri in triangles {
        let idx = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
        let (g, area) = gradient_bases(positions[idx[0]], positions[idx[1]], positions[idx[2]]);
        for (m, &gm) in g.iter().enumerate() {
            for (l, &gl) in g.iter().enumerate() {
                *acc.entry((idx[m], idx[l])).or_insert(0.0) += area * gm.dot(gl);
            }
        }
    }
    acc.into_iter()
        .filter(|&(_, v)| v != 0.0)
        .map(|((i, j), v)| Triplet::new(i, j, v))
        .collect()
}

/// The Poisson right-hand side (divergence) `b_m = Σ_{t∋m} A_t · g_tᵀ · grad_mᵗ`
/// for the per-triangle guidance `guidance` (columns `∇x`, `∇y`, `∇z`).
fn divergence(positions: &[DVec3], triangles: &[[u32; 3]], guidance: &[DMat3]) -> Vec<DVec3> {
    let mut b = vec![DVec3::ZERO; positions.len()];
    for (t, tri) in triangles.iter().enumerate() {
        let idx = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
        let (g, area) = gradient_bases(positions[idx[0]], positions[idx[1]], positions[idx[2]]);
        let gt = guidance[t].transpose();
        for (m, &gm) in g.iter().enumerate() {
            // g_tᵀ · grad_m gives [∇x·grad_m, ∇y·grad_m, ∇z·grad_m].
            b[idx[m]] += (gt * gm) * area;
        }
    }
    b
}

/// Reconstructs a surface from the per-triangle `guidance` gradient field,
/// holding the `boundary` constraints (a large `weight` pins them). With
/// guidance equal to [`coordinate_gradients`] this returns the input mesh;
/// transplanting another part's gradients grafts that part in along the
/// constrained boundary. At least one constraint is required.
pub fn poisson_merge(
    positions: &[DVec3],
    triangles: &[[u32; 3]],
    guidance: &[DMat3],
    boundary: &[EditConstraint],
    weight: f64,
) -> Result<Vec<DVec3>, SolveError> {
    let n = positions.len();
    // A = M + W.
    let mut acc: HashMap<(usize, usize), f64> = HashMap::new();
    for t in stiffness_triplets(positions, triangles) {
        *acc.entry((t.row, t.col)).or_insert(0.0) += t.val;
    }
    for c in boundary {
        *acc.entry((c.vertex, c.vertex)).or_insert(0.0) += weight;
    }
    let triplets: Vec<_> = acc
        .into_iter()
        .filter(|&(_, v)| v != 0.0)
        .map(|((i, j), v)| Triplet::new(i, j, v))
        .collect();
    let a = SparseColMat::try_new_from_triplets(n, n, &triplets)
        .expect("Poisson system triplets are in range and well-formed");
    let chol = SpdCholesky::factor(&a)?;

    // b = div(guidance) + W t.
    let mut b = divergence(positions, triangles, guidance);
    for c in boundary {
        b[c.vertex] += c.target * weight;
    }
    Ok(chol.solve_vec3(&b))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laplacian::laplacian_triplets;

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

    fn corner_anchors(positions: &[DVec3]) -> Vec<EditConstraint> {
        (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: positions[v],
            })
            .collect()
    }

    #[test]
    fn gradient_of_a_linear_field_is_constant() {
        // A triangle in the xy-plane: ∇x = (1,0,0), ∇y = (0,1,0).
        let a = DVec3::new(0.0, 0.0, 0.0);
        let b = DVec3::new(2.0, 0.0, 0.0);
        let c = DVec3::new(0.0, 3.0, 0.0);
        let (g, _) = gradient_bases(a, b, c);
        let grad_x = a.x * g[0] + b.x * g[1] + c.x * g[2];
        let grad_y = a.y * g[0] + b.y * g[1] + c.y * g[2];
        assert!(
            (grad_x - DVec3::new(1.0, 0.0, 0.0)).length() < 1e-12,
            "{grad_x:?}"
        );
        assert!(
            (grad_y - DVec3::new(0.0, 1.0, 0.0)).length() < 1e-12,
            "{grad_y:?}"
        );
    }

    #[test]
    fn the_stiffness_matches_the_cotangent_laplacian() {
        let (positions, triangles) = square_with_centre();
        let n = positions.len();
        // M = GᵀAG assembled densely.
        let mut m = vec![vec![0.0f64; n]; n];
        for t in stiffness_triplets(&positions, &triangles) {
            m[t.row][t.col] += t.val;
        }
        // The foundation cotangent Laplacian, densely, from its own triplets.
        let mut l = vec![vec![0.0f64; n]; n];
        for t in &laplacian_triplets(&positions, &triangles) {
            l[t.row][t.col] += t.val;
        }
        let mut max_diff = 0.0f64;
        for (mr, lr) in m.iter().zip(&l) {
            for (mv, lv) in mr.iter().zip(lr) {
                max_diff = max_diff.max((mv - lv).abs());
            }
        }
        assert!(
            max_diff < 1e-9,
            "stiffness differs from cotangent L by {max_diff}"
        );
    }

    #[test]
    fn reconstructing_own_gradients_returns_the_mesh() {
        let (positions, triangles) = square_with_centre();
        let guidance = coordinate_gradients(&positions, &triangles);
        let out = poisson_merge(
            &positions,
            &triangles,
            &guidance,
            &corner_anchors(&positions),
            1e6,
        )
        .unwrap();
        let err = out
            .iter()
            .zip(&positions)
            .map(|(p, q)| (*p - *q).length())
            .fold(0.0, f64::max);
        assert!(err < 1e-6, "reconstruction error {err}");
    }

    #[test]
    fn moving_the_boundary_translates_the_blend() {
        let (positions, triangles) = square_with_centre();
        let guidance = coordinate_gradients(&positions, &triangles);
        let t = DVec3::new(1.0, -2.0, 0.5);
        let boundary: Vec<_> = (0..4)
            .map(|v| EditConstraint {
                vertex: v,
                target: positions[v] + t,
            })
            .collect();
        let out = poisson_merge(&positions, &triangles, &guidance, &boundary, 1e6).unwrap();
        assert!(
            (out[4] - (positions[4] + t)).length() < 1e-6,
            "{:?}",
            out[4]
        );
    }

    #[test]
    fn transplanting_a_bumped_interior_grafts_the_bump() {
        // Guidance taken from a bumped version but solved on the flat seat with
        // the boundary held: a gradient-domain blend lifts the centre well
        // clear of the plane. It is a partial lift (not the full 0.5), because
        // the guidance gradients come from the differently-shaped part — which
        // is exactly a merge of one part's detail onto another's seat.
        let (flat, triangles) = square_with_centre();
        let mut bumped = flat.clone();
        bumped[4].z = 0.5;
        let guidance = coordinate_gradients(&bumped, &triangles);
        let out = poisson_merge(&flat, &triangles, &guidance, &corner_anchors(&flat), 1e6).unwrap();
        assert!(
            out[4].z > 0.2 && out[4].z < 0.5,
            "centre not grafted: z = {}",
            out[4].z
        );
    }
}
