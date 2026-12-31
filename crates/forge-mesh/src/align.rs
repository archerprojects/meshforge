//! MeshForge — Align | v1.0.0 | Thursday 31 December 2026
//!
//! The whole mesh turned and placed (M02 §4.3; Overwatch, Tuesday 24
//! November 2026). Free of UI, for SculptWerks: a way and a place in, one
//! [`Edit`] out. Every point moves, locked groups' too: this is the object's
//! placement, not a change of its shape.
//!
//! * **Face To Plane:** the selected faces' area-weighted normal turned to
//!   point along a chosen axis (down −Z to start: a flat area on the build
//!   plate). The turn is the shortest one (Rodrigues' formula about
//!   `n × d`; half a turn when they point apart).
//! * **Principal Axes:** the surface's principal axes (the area-weighted
//!   covariance of its triangles, `∫ x xᵀ dA = A/12 (Σ vᵢvᵢᵀ + s sᵀ)` with
//!   `s` the corners' sum, solved by Jacobi's method) turned onto X
//!   (longest), Y, Z (shortest); each of the first two signed so its largest
//!   part is positive, the third their cross product, so it repeats.
//! * **Axes Only:** no turn.
//!
//! Turns are about the box's centre; then **Place**: none, the box's centre
//! to the origin, or on the plate (centred in X and Y, the lowest point at
//! Z 0).

use forge_geom::{DMat3, DVec3};

use crate::history::Edit;
use crate::raw::RawMesh;

/// How the mesh is turned.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Turn {
    /// The selected faces' normal onto this direction (unit).
    FaceTo([f64; 3]),
    /// The principal axes onto X, Y, Z.
    PrincipalAxes,
    /// No turn.
    None,
}

/// Where the mesh goes after.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Place {
    /// Where it is.
    None,
    /// The box's centre at the origin.
    CentreAtOrigin,
    /// Centred in X and Y, the lowest point at Z 0.
    OnThePlate,
}

/// Why Align could not run.
pub const NO_FACES: &str = "Select The Faces To Lay Flat";

fn pos(mesh: &RawMesh, v: usize) -> DVec3 {
    DVec3::from(mesh.positions()[v].map(f64::from))
}

/// The box of `mesh`'s used points, after `f`.
fn bounds(mesh: &RawMesh, f: impl Fn(DVec3) -> DVec3) -> Option<(DVec3, DVec3)> {
    let mut used = vec![false; mesh.vertex_count()];
    for fi in (0..mesh.face_count()).filter(|&fi| mesh.is_live(fi)) {
        for &v in mesh.face(fi) {
            used[v as usize] = true;
        }
    }
    let mut out: Option<(DVec3, DVec3)> = None;
    for (v, _) in used.iter().enumerate().filter(|(_, u)| **u) {
        let p = f(pos(mesh, v));
        out = Some(out.map_or((p, p), |(lo, hi)| (lo.min(p), hi.max(p))));
    }
    out
}

/// The shortest turn taking unit `n` onto unit `d`.
pub fn turn_onto(n: DVec3, d: DVec3) -> DMat3 {
    let axis = n.cross(d);
    let (s, c) = (axis.length(), n.dot(d));
    if s < 1e-12 {
        if c > 0.0 {
            return DMat3::IDENTITY;
        }
        // Half a turn about any axis square to n.
        let k = n.any_orthonormal_vector();
        return DMat3::from_cols(
            k * (2.0 * k.x) - DVec3::X,
            k * (2.0 * k.y) - DVec3::Y,
            k * (2.0 * k.z) - DVec3::Z,
        );
    }
    let k = axis / s;
    let kx = DMat3::from_cols(
        DVec3::new(0.0, k.z, -k.y),
        DVec3::new(-k.z, 0.0, k.x),
        DVec3::new(k.y, -k.x, 0.0),
    );
    DMat3::IDENTITY + kx * s + kx * kx * (1.0 - c)
}

/// The surface's area-weighted covariance about its centroid, and the
/// centroid.
pub fn covariance(mesh: &RawMesh) -> Option<(DMat3, DVec3)> {
    let mut m = [[0.0f64; 3]; 3];
    let (mut area, mut centre) = (0.0, DVec3::ZERO);
    let tris = mesh.triangles();
    for t in tris.as_chunks::<3>().0 {
        let (a, b, c) = (
            pos(mesh, t[0] as usize),
            pos(mesh, t[1] as usize),
            pos(mesh, t[2] as usize),
        );
        let ar = (b - a).cross(c - a).length() / 2.0;
        let s = a + b + c;
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += ar / 12.0 * (a[i] * a[j] + b[i] * b[j] + c[i] * c[j] + s[i] * s[j]);
            }
        }
        area += ar;
        centre += s / 3.0 * ar;
    }
    if area <= 0.0 {
        return None;
    }
    let mu = centre / area;
    let cov = DMat3::from_cols_array_2d(&m) * (1.0 / area)
        - DMat3::from_cols(mu * mu.x, mu * mu.y, mu * mu.z);
    Some((cov, mu))
}

/// A symmetric 3 × 3 matrix's eigenvalues and unit eigenvectors, by
/// Jacobi's method, largest value first.
pub fn eigen(a: DMat3) -> [(f64, DVec3); 3] {
    let mut m = a.to_cols_array_2d();
    let mut v = DMat3::IDENTITY.to_cols_array_2d();
    for _ in 0..64 {
        let off = m[0][1].powi(2) + m[0][2].powi(2) + m[1][2].powi(2);
        if off < 1e-30 {
            break;
        }
        for (p, q) in [(0usize, 1usize), (0, 2), (1, 2)] {
            if m[p][q].abs() < 1e-300 {
                continue;
            }
            let theta = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            // Rotate rows and columns p, q.
            for row in m.iter_mut() {
                let (x, y) = (row[p], row[q]);
                row[p] = c * x - s * y;
                row[q] = s * x + c * y;
            }
            let (rp, rq) = (m[p], m[q]);
            m[p] = std::array::from_fn(|k| c * rp[k] - s * rq[k]);
            m[q] = std::array::from_fn(|k| s * rp[k] + c * rq[k]);
            let (vp, vq) = (v[p], v[q]);
            v[p] = std::array::from_fn(|k| c * vp[k] - s * vq[k]);
            v[q] = std::array::from_fn(|k| s * vp[k] + c * vq[k]);
        }
    }
    let mut out = [0, 1, 2].map(|i| (m[i][i], DVec3::from(v[i])));
    out.sort_by(|x, y| y.0.total_cmp(&x.0));
    out
}

/// `mesh` turned by `turn` and placed by `place`: every point, one edit.
pub fn align(mesh: &RawMesh, turn: Turn, place: Place) -> Result<Edit, &'static str> {
    let Some((lo, hi)) = bounds(mesh, |p| p) else {
        return Ok(Edit::default());
    };
    let centre = (lo + hi) / 2.0;
    let r = match turn {
        Turn::None => DMat3::IDENTITY,
        Turn::FaceTo(d) => {
            let mut n = DVec3::ZERO;
            for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f) && mesh.is_selected(f)) {
                let c = mesh.face(f);
                for i in 1..c.len() - 1 {
                    let (a, b, e) = (
                        pos(mesh, c[0] as usize),
                        pos(mesh, c[i] as usize),
                        pos(mesh, c[i + 1] as usize),
                    );
                    n += (b - a).cross(e - a);
                }
            }
            let n = n.try_normalize().ok_or(NO_FACES)?;
            turn_onto(n, DVec3::from(d).normalize())
        }
        Turn::PrincipalAxes => {
            let Some((cov, _)) = covariance(mesh) else {
                return Ok(Edit::default());
            };
            let [e1, e2, _] = eigen(cov).map(|(_, v)| v);
            let signed = |v: DVec3| {
                let big = if v.x.abs() >= v.y.abs() && v.x.abs() >= v.z.abs() {
                    v.x
                } else if v.y.abs() >= v.z.abs() {
                    v.y
                } else {
                    v.z
                };
                if big < 0.0 { -v } else { v }
            };
            let (a, b) = (signed(e1), signed(e2));
            let c = a.cross(b);
            // Rows a, b, c: a onto X, b onto Y, c onto Z.
            DMat3::from_cols(a, b, c).transpose()
        }
    };
    let turned = |p: DVec3| r * (p - centre) + centre;
    let shift = match place {
        Place::None => DVec3::ZERO,
        Place::CentreAtOrigin | Place::OnThePlate => {
            let (l, h) = bounds(mesh, turned).unwrap_or((lo, hi));
            let c = (l + h) / 2.0;
            if place == Place::CentreAtOrigin {
                -c
            } else {
                DVec3::new(-c.x, -c.y, -l.z)
            }
        }
    };
    let moved = (0..mesh.vertex_count())
        .filter_map(|v| {
            let before = mesh.positions()[v];
            let q = turned(pos(mesh, v)) + shift;
            let after = [q.x as f32, q.y as f32, q.z as f32];
            (after != before).then_some((v as u32, before, after))
        })
        .collect();
    Ok(Edit {
        moved,
        ..Edit::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::history::History;

    /// A closed box of quads from `lo` to `hi`, facing out.
    fn add_box(m: &mut RawMesh, lo: [f32; 3], hi: [f32; 3]) {
        let base = m.vertex_count() as u32;
        for i in 0..8u32 {
            let b = |k: u32| {
                if i & (1 << k) != 0 {
                    hi[k as usize]
                } else {
                    lo[k as usize]
                }
            };
            m.add_vertex([b(0), b(1), b(2)]);
        }
        for f in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            m.add_face(&f.map(|k| base + k));
        }
    }

    fn volume(m: &RawMesh) -> f64 {
        m.triangles()
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| {
                let p = |v: u32| pos(m, v as usize);
                p(t[0]).dot(p(t[1]).cross(p(t[2]))) / 6.0
            })
            .sum()
    }

    /// `m` turned by `r` about the origin.
    fn turned(m: &RawMesh, r: DMat3) -> RawMesh {
        let mut out = m.clone();
        for v in 0..out.vertex_count() {
            let q = r * pos(m, v);
            out.set_position(v, [q.x as f32, q.y as f32, q.z as f32]);
        }
        out
    }

    fn tilt() -> DMat3 {
        DMat3::from_rotation_z(0.7) * DMat3::from_rotation_y(0.4) * DMat3::from_rotation_x(0.9)
    }

    #[test]
    fn a_selected_face_lies_flat_on_the_plate() {
        let mut m = RawMesh::new("box");
        add_box(&mut m, [0.0; 3], [4.0, 6.0, 2.0]);
        let mut m = turned(&m, tilt());
        m.set_selected(2, true); // the face that faced −Y
        let before = volume(&m);
        let mut out = m.clone();
        let mut history = History::default();
        history.apply(
            &mut out,
            align(&m, Turn::FaceTo([0.0, 0.0, -1.0]), Place::OnThePlate).unwrap(),
        );
        // The face's points all at Z 0, every other point above.
        for &v in out.face(2) {
            assert!(out.positions()[v as usize][2].abs() < 1e-4);
        }
        assert!(out.positions().iter().all(|p| p[2] > -1e-4));
        assert!((volume(&out) - before).abs() < 1e-3, "shape kept");
        assert!(history.undo(&mut out));
        assert_eq!(out.positions(), m.positions());
        // No faces selected: refused.
        let mut none = m.clone();
        none.set_selected(2, false);
        assert_eq!(
            align(&none, Turn::FaceTo([0.0, 0.0, -1.0]), Place::None),
            Err(NO_FACES)
        );
    }

    #[test]
    fn principal_axes_land_on_x_y_z_and_repeat() {
        // A 20 × 6 × 2 box, turned anyhow.
        let mut m = RawMesh::new("bar");
        add_box(&mut m, [0.0; 3], [20.0, 6.0, 2.0]);
        let m = turned(&m, tilt());
        let e = align(&m, Turn::PrincipalAxes, Place::CentreAtOrigin).unwrap();
        let mut out = m.clone();
        History::default().apply(&mut out, e);
        let (lo, hi) = bounds(&out, |p| p).unwrap();
        let size = hi - lo;
        assert!(
            (size.x - 20.0).abs() < 1e-3
                && (size.y - 6.0).abs() < 1e-3
                && (size.z - 2.0).abs() < 1e-3,
            "{size}"
        );
        assert!(((lo + hi) / 2.0).length() < 1e-4, "centred");
        assert!(volume(&out) > 0.0, "a turn, not a mirror");
        let again = align(&m, Turn::PrincipalAxes, Place::CentreAtOrigin).unwrap();
        let mut out2 = m.clone();
        History::default().apply(&mut out2, again);
        assert_eq!(out.positions(), out2.positions(), "repeatable");
    }

    #[test]
    fn placing_alone_moves_without_turning() {
        let mut m = RawMesh::new("box");
        add_box(&mut m, [5.0, 5.0, 5.0], [7.0, 9.0, 8.0]);
        let mut out = m.clone();
        History::default().apply(&mut out, align(&m, Turn::None, Place::OnThePlate).unwrap());
        let (lo, hi) = bounds(&out, |p| p).unwrap();
        assert!(lo.z.abs() < 1e-6 && (lo.x + hi.x).abs() < 1e-6 && (lo.y + hi.y).abs() < 1e-6);
        assert!(((hi - lo) - DVec3::new(2.0, 4.0, 3.0)).length() < 1e-6);
    }
}
