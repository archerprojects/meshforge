//! Best-fit rotations, shared by the modify tools that rotate detail or fit
//! local frames (Laplacian editing here, ARAP next).
//!
//! Given a 3×3 correlation matrix `M = Σ wᵢ aᵢ bᵢᵀ`, the rotation closest to it
//! (in the least-squares sense) is the orthogonal factor of its polar
//! decomposition. We take it with Higham's iteration
//! `Rₖ₊₁ = ½(Rₖ + Rₖ⁻ᵀ)`, which converges to the orthogonal factor, then flip
//! the least-significant axis if the result came out as a reflection so a
//! proper rotation (determinant +1) is always returned.

use forge_geom::{DMat3, DVec3};

/// The proper rotation closest to `m` (the orthogonal factor of its polar
/// decomposition). `m` near-singular falls back to the identity.
pub(crate) fn best_fit_rotation(m: DMat3) -> DMat3 {
    // A (near-)singular correlation carries no reliable orientation.
    if m.determinant().abs() < 1e-18 {
        return DMat3::IDENTITY;
    }
    let mut r = m;
    for _ in 0..32 {
        let inv_t = r.inverse().transpose();
        let next = (r + inv_t) * 0.5;
        let delta = (next - r)
            .to_cols_array()
            .iter()
            .map(|x| x.abs())
            .fold(0.0, f64::max);
        r = next;
        if delta < 1e-15 {
            break;
        }
    }
    // A reflection (det ≈ -1): flip the axis the polar factor trusts least, by
    // negating the column with the smallest contribution to the correlation.
    if r.determinant() < 0.0 {
        let col_norm = |c: DVec3| c.length();
        let (mut k, mut best) = (0usize, f64::INFINITY);
        let cols = [m.x_axis, m.y_axis, m.z_axis];
        for (i, &c) in cols.iter().enumerate() {
            let n = col_norm(c);
            if n < best {
                best = n;
                k = i;
            }
        }
        let mut c = r.to_cols_array_2d();
        for row in &mut c {
            row[k] = -row[k];
        }
        r = DMat3::from_cols_array_2d(&c);
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_3;

    #[test]
    fn the_identity_correlation_gives_the_identity() {
        let r = best_fit_rotation(DMat3::IDENTITY);
        let diff = (r - DMat3::IDENTITY)
            .to_cols_array()
            .iter()
            .map(|x| x.abs())
            .fold(0.0, f64::max);
        assert!(diff < 1e-9, "not identity: {diff}");
    }

    #[test]
    fn it_recovers_a_known_rotation() {
        // Build a correlation M = R (a rotation): its polar factor is R itself.
        let rot = DMat3::from_rotation_z(FRAC_PI_3) * DMat3::from_rotation_x(0.4);
        let got = best_fit_rotation(rot);
        let diff = (got - rot)
            .to_cols_array()
            .iter()
            .map(|x| x.abs())
            .fold(0.0, f64::max);
        assert!(diff < 1e-7, "rotation not recovered: {diff}");
    }

    #[test]
    fn it_returns_a_proper_rotation_from_a_reflection() {
        // A pure reflection must be corrected to a proper rotation (det +1).
        let refl = DMat3::from_cols(
            DVec3::new(-1.0, 0.0, 0.0),
            DVec3::new(0.0, 1.0, 0.0),
            DVec3::new(0.0, 0.0, 1.0),
        );
        let r = best_fit_rotation(refl);
        assert!(
            (r.determinant() - 1.0).abs() < 1e-9,
            "det {}",
            r.determinant()
        );
    }

    #[test]
    fn it_fits_a_rotation_through_scale() {
        // Correlation of a rotation times a uniform scale: the factor is the
        // rotation, scale discarded.
        let rot = DMat3::from_rotation_y(0.9);
        let m = rot * 3.5;
        let got = best_fit_rotation(m);
        let diff = (got - rot)
            .to_cols_array()
            .iter()
            .map(|x| x.abs())
            .fold(0.0, f64::max);
        assert!(diff < 1e-7, "scaled rotation not recovered: {diff}");
    }
}
