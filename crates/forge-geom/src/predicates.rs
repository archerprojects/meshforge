//! MeshForge — exact geometric predicates | v1.0.0 | Thursday 31 December 2026
//!
//! Thin, intention-revealing wrappers over Shewchuk's adaptive-precision
//! predicates (J. R. Shewchuk, "Adaptive Precision Floating-Point Arithmetic and
//! Fast Robust Geometric Predicates", 1997), as implemented by the `robust` crate.
//!
//! The results are **exact** for the given `f64` inputs: the sign is always
//! correct, with no epsilon. Topology decisions (side of a line, side of a
//! plane, collinear, coplanar) must go through this module, never through
//! `==` on computed values or ad-hoc epsilons.

use glam::{DVec2, DVec3};
use robust::{Coord, Coord3D};

/// Which way three 2D points turn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Turn {
    /// `c` lies to the left of the directed line `a → b` (counter-clockwise).
    Left,
    /// `c` lies to the right of the directed line `a → b` (clockwise).
    Right,
    /// `a`, `b` and `c` are exactly collinear.
    Collinear,
}

/// Which side of an oriented plane a point lies on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// On the side the plane normal points to.
    Above,
    /// On the opposite side.
    Below,
    /// Exactly in the plane.
    On,
}

#[inline]
fn c2(p: DVec2) -> Coord<f64> {
    Coord { x: p.x, y: p.y }
}

#[inline]
fn c3(p: DVec3) -> Coord3D<f64> {
    Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    }
}

/// Exact orientation of `c` relative to the directed line `a → b`.
pub fn orient2d(a: DVec2, b: DVec2, c: DVec2) -> Turn {
    let det = robust::orient2d(c2(a), c2(b), c2(c));
    if det > 0.0 {
        Turn::Left
    } else if det < 0.0 {
        Turn::Right
    } else {
        Turn::Collinear
    }
}

/// Exact side of `d` relative to the plane through `a`, `b`, `c`, oriented by
/// the right-hand rule: the normal is `(b − a) × (c − a)`.
///
/// `robust::orient3d` returns positive when `d` is *below* that plane, so the
/// sign is inverted here to give the conventional "above = normal side".
pub fn orient3d(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> Side {
    let det = robust::orient3d(c3(a), c3(b), c3(c), c3(d));
    if det < 0.0 {
        Side::Above
    } else if det > 0.0 {
        Side::Below
    } else {
        Side::On
    }
}

/// Exactly tests whether three 3D points are collinear.
///
/// The cross product `(b − a) × (c − a)` has components equal to the 2D
/// orientation determinants of the yz, zx and xy projections. All three are
/// zero exactly when the points are collinear, and each is evaluated exactly.
pub fn collinear(a: DVec3, b: DVec3, c: DVec3) -> bool {
    let yz = |p: DVec3| DVec2::new(p.y, p.z);
    let zx = |p: DVec3| DVec2::new(p.z, p.x);
    let xy = |p: DVec3| DVec2::new(p.x, p.y);
    orient2d(yz(a), yz(b), yz(c)) == Turn::Collinear
        && orient2d(zx(a), zx(b), zx(c)) == Turn::Collinear
        && orient2d(xy(a), xy(b), xy(c)) == Turn::Collinear
}

/// Exactly tests whether four 3D points are coplanar.
pub fn coplanar(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> bool {
    orient3d(a, b, c, d) == Side::On
}

/// Exactly tests whether `p` lies on the closed segment `a–b` (endpoints included).
///
/// The point must be exactly collinear with the segment and inside its
/// axis-aligned bounding box; both tests are exact comparisons.
pub fn on_segment(p: DVec3, a: DVec3, b: DVec3) -> bool {
    collinear(a, b, p) && p.cmpge(a.min(b)).all() && p.cmple(a.max(b)).all()
}

/// Whether `x` and `y`, in one plane with the line `u`–`w`, lie strictly
/// on the same side of it.
pub fn same_side(u: DVec3, w: DVec3, x: DVec3, y: DVec3) -> bool {
    let n = (w - u).cross(x - u).abs();
    let drop = if n.x >= n.y && n.x >= n.z {
        0
    } else if n.y >= n.z {
        1
    } else {
        2
    };
    let flat = |v: DVec3| match drop {
        0 => DVec2::new(v.y, v.z),
        1 => DVec2::new(v.z, v.x),
        _ => DVec2::new(v.x, v.y),
    };
    let (sx, sy) = (
        orient2d(flat(u), flat(w), flat(x)),
        orient2d(flat(u), flat(w), flat(y)),
    );
    sx == sy && sx != Turn::Collinear
}

/// Whether triangles `a` and `b` meet (closed: touching counts), decided
/// exactly. Two triangles meet when an edge of one meets the other.
pub fn triangles_cross(a: [DVec3; 3], b: [DVec3; 3]) -> bool {
    (0..3).any(|i| segment_meets_triangle(a[i], a[(i + 1) % 3], b))
        || (0..3).any(|i| segment_meets_triangle(b[i], b[(i + 1) % 3], a))
}

/// Whether the closed segment `p`–`q` meets the closed triangle `t`.
pub fn segment_meets_triangle(p: DVec3, q: DVec3, t: [DVec3; 3]) -> bool {
    let (sp, sq) = (orient3d(t[0], t[1], t[2], p), orient3d(t[0], t[1], t[2], q));
    if sp == sq && sp != Side::On {
        return false;
    }
    if sp == Side::On && sq == Side::On {
        // The segment lies in the triangle's plane: test in 2D.
        let n = (t[1] - t[0]).cross(t[2] - t[0]).abs();
        let drop = if n.x >= n.y && n.x >= n.z {
            0
        } else if n.y >= n.z {
            1
        } else {
            2
        };
        let flat = |v: DVec3| match drop {
            0 => DVec2::new(v.y, v.z),
            1 => DVec2::new(v.z, v.x),
            _ => DVec2::new(v.x, v.y),
        };
        return segment_meets_triangle_2d(flat(p), flat(q), t.map(flat));
    }
    // The segment crosses or touches the plane: its line must pass through
    // the triangle, every edge seeing it on one side (or on the edge).
    let s = [
        orient3d(p, q, t[0], t[1]),
        orient3d(p, q, t[1], t[2]),
        orient3d(p, q, t[2], t[0]),
    ];
    !(s.contains(&Side::Above) && s.contains(&Side::Below))
}

/// Whether the closed 2D segment `p`–`q` meets the closed triangle `t`.
fn segment_meets_triangle_2d(p: DVec2, q: DVec2, t: [DVec2; 3]) -> bool {
    let inside = |x: DVec2| {
        let s = [
            orient2d(t[0], t[1], x),
            orient2d(t[1], t[2], x),
            orient2d(t[2], t[0], x),
        ];
        !(s.contains(&Turn::Left) && s.contains(&Turn::Right))
    };
    inside(p) || inside(q) || (0..3).any(|i| segments_meet_2d(p, q, t[i], t[(i + 1) % 3]))
}

/// Whether closed 2D segments `a`–`b` and `c`–`d` meet.
fn segments_meet_2d(a: DVec2, b: DVec2, c: DVec2, d: DVec2) -> bool {
    let (d1, d2) = (orient2d(a, b, c), orient2d(a, b, d));
    let (d3, d4) = (orient2d(c, d, a), orient2d(c, d, b));
    let within = |p: DVec2, x: DVec2, y: DVec2| p.cmpge(x.min(y)).all() && p.cmple(x.max(y)).all();
    if d1 != d2
        && d3 != d4
        && d1 != Turn::Collinear
        && d2 != Turn::Collinear
        && d3 != Turn::Collinear
        && d4 != Turn::Collinear
    {
        return true;
    }
    (d1 == Turn::Collinear && within(c, a, b))
        || (d2 == Turn::Collinear && within(d, a, b))
        || (d3 == Turn::Collinear && within(a, c, d))
        || (d4 == Turn::Collinear && within(b, c, d))
}

/// Visit each crossing pair once, lower triangle index first. Build the
/// tree from the same points and triangle indices. Ignore zero-area faces.
pub fn crossing_pairs(
    points: &[[f32; 3]],
    tris: &[u32],
    bvh: &crate::bvh::TriangleBvh,
    mut visit: impl FnMut(u32, u32),
) {
    let p = |i: u32| {
        let q = points[i as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let corners = |t: u32| {
        let k = t as usize * 3;
        [tris[k], tris[k + 1], tris[k + 2]]
    };
    // Triangles with no area (corners on one line, exactly) are Zero-Area
    // Faces; they touch their neighbours along their length and are left
    // out here, as MeshLab leaves them.
    let flat = |t: u32| {
        let c = corners(t);
        collinear(p(c[0]), p(c[1]), p(c[2]))
    };
    for t in 0..(tris.len() / 3) as u32 {
        let a = corners(t);
        if flat(t) {
            continue;
        }
        let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
        for &v in &a {
            let q = points[v as usize];
            for j in 0..3 {
                lo[j] = lo[j].min(q[j]);
                hi[j] = hi[j].max(q[j]);
            }
        }
        let pa = a.map(p);
        bvh.overlapping(points, tris, lo, hi, |u| {
            if u <= t {
                return;
            }
            let b = corners(u);
            if flat(u) {
                return;
            }
            if neighbours_cross(a, b, pa, b.map(p)) {
                visit(t, u);
            }
        });
    }
}

/// Test one indexed pair against an earlier snapshot of the same topology.
pub fn pair_crosses(points: &[[f32; 3]], tris: &[u32], t: u32, u: u32) -> bool {
    let corners = |id: u32| {
        let k = id as usize * 3;
        [tris[k], tris[k + 1], tris[k + 2]]
    };
    let p = |i: u32| DVec3::from_array(points[i as usize].map(f64::from));
    let (a, b) = (corners(t), corners(u));
    let (pa, pb) = (a.map(p), b.map(p));
    !collinear(pa[0], pa[1], pa[2])
        && !collinear(pb[0], pb[1], pb[2])
        && neighbours_cross(a, b, pa, pb)
}

/// Whether triangles with places `a` and `b` (positions `pa`, `pb`) cross,
/// counting the places they share: sharing none, they cross if they meet
/// at all; sharing one, if the mid-line of either (joining the midpoints of
/// its two edges at the shared point) passes strictly through the other, as
/// MeshLab tests it; sharing an edge, if they lie
/// folded flat onto each other (their far corners in one plane, on the
/// same side of the edge); sharing three, never (a duplicate face).
fn neighbours_cross(a: [u32; 3], b: [u32; 3], pa: [DVec3; 3], pb: [DVec3; 3]) -> bool {
    let shared: Vec<(usize, usize)> = (0..3)
        .flat_map(|i| (0..3).map(move |j| (i, j)))
        .filter(|&(i, j)| a[i] == b[j] || pa[i] == pb[j])
        .collect();
    match shared.as_slice() {
        [] => triangles_cross(pa, pb),
        [(i, j)] => {
            // Each face's mid-line: the segment joining the midpoints of its
            // two edges at the shared point (exact: midpoints of `f32`
            // points are exact in `f64`).
            let mid = |t: [DVec3; 3], k: usize| {
                let v = t[k];
                ((t[(k + 1) % 3] + v) * 0.5, (t[(k + 2) % 3] + v) * 0.5)
            };
            let ((a1, a2), (b1, b2)) = (mid(pa, *i), mid(pb, *j));
            segment_crosses_triangle(a1, a2, pb) || segment_crosses_triangle(b1, b2, pa)
        }
        [(i0, _), (i1, _)] => {
            let fa = 3 - i0 - i1;
            let fb = (0..3)
                .find(|j| !shared.iter().any(|s| s.1 == *j))
                .unwrap_or(0);
            let (u, w) = (pa[*i0], pa[*i1]);
            orient3d(pa[0], pa[1], pa[2], pb[fb]) == Side::On && same_side(u, w, pa[fa], pb[fb])
        }
        _ => false,
    }
}

/// Whether the segment `p`–`q` passes through the inside of triangle `t`:
/// its ends strictly on either side of the plane, and its line strictly
/// inside every edge. Touching does not count.
fn segment_crosses_triangle(p: DVec3, q: DVec3, t: [DVec3; 3]) -> bool {
    let (sp, sq) = (orient3d(t[0], t[1], t[2], p), orient3d(t[0], t[1], t[2], q));
    if sp == Side::On || sq == Side::On || sp == sq {
        return false;
    }
    let s = [
        orient3d(p, q, t[0], t[1]),
        orient3d(p, q, t[1], t[2]),
        orient3d(p, q, t[2], t[0]),
    ];
    s[0] != Side::On && s[0] == s[1] && s[1] == s[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn orient2d_signs() {
        let a = DVec2::new(0.0, 0.0);
        let b = DVec2::new(1.0, 0.0);
        assert_eq!(orient2d(a, b, DVec2::new(0.5, 1.0)), Turn::Left);
        assert_eq!(orient2d(a, b, DVec2::new(0.5, -1.0)), Turn::Right);
        assert_eq!(orient2d(a, b, DVec2::new(7.0, 0.0)), Turn::Collinear);
    }

    #[test]
    fn orient2d_is_exact_where_naive_math_fails() {
        // Classic near-degenerate case: c is a hair off the line through a and b.
        // A naive determinant in f64 rounds this to zero; the exact predicate does not.
        let a = DVec2::new(0.5, 0.5);
        let b = DVec2::new(12.0, 12.0);
        let c = DVec2::new(24.0, 24.000_000_000_000_004);
        assert_eq!(orient2d(a, b, c), Turn::Left);
    }

    #[test]
    fn orient3d_above_is_normal_side() {
        // Counter-clockwise triangle in the XY plane seen from +Z: normal is +Z.
        let a = DVec3::new(0.0, 0.0, 0.0);
        let b = DVec3::new(1.0, 0.0, 0.0);
        let c = DVec3::new(0.0, 1.0, 0.0);
        assert_eq!(orient3d(a, b, c, DVec3::new(0.2, 0.2, 1.0)), Side::Above);
        assert_eq!(orient3d(a, b, c, DVec3::new(0.2, 0.2, -1.0)), Side::Below);
        assert_eq!(orient3d(a, b, c, DVec3::new(5.0, -3.0, 0.0)), Side::On);
    }

    #[test]
    fn collinear_3d_exact() {
        let a = DVec3::new(0.0, 0.0, 0.0);
        let b = DVec3::new(1.0, 2.0, 3.0);
        assert!(collinear(a, b, DVec3::new(2.0, 4.0, 6.0)));
        assert!(!collinear(a, b, DVec3::new(2.0, 4.0, 6.000_000_000_001)));
        // Coincident points are trivially collinear.
        assert!(collinear(a, a, b));
    }

    #[test]
    fn coplanar_exact() {
        let a = DVec3::new(0.0, 0.0, 0.0);
        let b = DVec3::new(1.0, 0.0, 0.0);
        let c = DVec3::new(0.0, 1.0, 0.0);
        assert!(coplanar(a, b, c, DVec3::new(9.0, 9.0, 0.0)));
        assert!(!coplanar(a, b, c, DVec3::new(9.0, 9.0, 1e-300)));
    }

    #[test]
    fn on_segment_includes_endpoints_only_on_the_line() {
        let a = DVec3::new(0.0, 0.0, 0.0);
        let b = DVec3::new(4.0, 0.0, 0.0);
        assert!(on_segment(a, a, b));
        assert!(on_segment(b, a, b));
        assert!(on_segment(DVec3::new(1.5, 0.0, 0.0), a, b));
        assert!(!on_segment(DVec3::new(5.0, 0.0, 0.0), a, b));
        assert!(!on_segment(DVec3::new(1.5, 1e-12, 0.0), a, b));
    }
}
