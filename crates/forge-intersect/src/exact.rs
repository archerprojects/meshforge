//! MeshForge — exact points for the arrangement | v1.0.0 | Thursday 31 December 2026
//!
//! Exact arithmetic for Resolve Self-Intersections (production notes §4.6):
//! points as exact fractions (`num-rational`'s big fractions, Overwatch,
//! Tuesday 3 November 2026). Every `f32` and `f64` converts exactly, so a
//! crossing point worked out here lies exactly on both triangles that make
//! it, and two ways to the same point give the same fraction (fractions are
//! kept in lowest terms), so points can be matched by equality.

use num_rational::BigRational;
use num_traits::{Signed, ToPrimitive, Zero};
use std::cmp::Ordering;

/// An exact number.
pub type Q = BigRational;

/// An exact point in space.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct P3(pub [Q; 3]);

/// An exact vector, as three numbers.
pub type V3 = [Q; 3];

impl P3 {
    /// The point at `p`, exactly.
    pub fn from_f32(p: [f32; 3]) -> Self {
        P3(p.map(|c| Q::from_float(f64::from(c)).unwrap_or_else(Q::zero)))
    }

    /// The point nearest in `f32`.
    pub fn to_f32(&self) -> [f32; 3] {
        self.to_f64().map(|c| c as f32)
    }

    /// The point nearest in `f64`.
    pub fn to_f64(&self) -> [f64; 3] {
        [0, 1, 2].map(|i| to_f64(&self.0[i]))
    }

    /// `self − o`.
    pub fn sub(&self, o: &P3) -> V3 {
        [0, 1, 2].map(|i| &self.0[i] - &o.0[i])
    }

    /// `self + v · s`.
    pub fn along(&self, v: &V3, s: &Q) -> P3 {
        P3([0, 1, 2].map(|i| &self.0[i] + &v[i] * s))
    }
}

/// A number's nearest `f64`.
pub fn to_f64(q: &Q) -> f64 {
    q.to_f64().unwrap_or_else(|| {
        let (n, d) = (q.numer().to_f64(), q.denom().to_f64());
        match (n, d) {
            (Some(n), Some(d)) if d != 0.0 => n / d,
            _ => 0.0,
        }
    })
}

/// `a × b`.
pub fn cross(a: &V3, b: &V3) -> V3 {
    [
        &a[1] * &b[2] - &a[2] * &b[1],
        &a[2] * &b[0] - &a[0] * &b[2],
        &a[0] * &b[1] - &a[1] * &b[0],
    ]
}

/// `a · b`.
pub fn dot(a: &V3, b: &V3) -> Q {
    &a[0] * &b[0] + &a[1] * &b[1] + &a[2] * &b[2]
}

/// The triangle's normal times twice its area: `(b − a) × (c − a)`.
pub fn normal(t: &[P3; 3]) -> V3 {
    cross(&t[1].sub(&t[0]), &t[2].sub(&t[0]))
}

/// Which side of the plane through `o` with normal `n` the point `p` is,
/// as a number of that sign (`n · (p − o)`).
pub fn side(n: &V3, o: &P3, p: &P3) -> Q {
    dot(n, &p.sub(o))
}

/// Where the edge from `a` (side `da`) to `b` (side `db`) meets the plane;
/// the sides must differ in sign.
pub fn meet(a: &P3, b: &P3, da: &Q, db: &Q) -> P3 {
    let s = da / (da - db);
    a.along(&b.sub(a), &s)
}

/// The axis along which `v` is longest, by its exact size.
pub fn longest_axis(v: &V3) -> usize {
    let size = |i: usize| v[i].abs();
    let mut k = 0;
    for i in 1..3 {
        if size(i) > size(k) {
            k = i;
        }
    }
    k
}

/// A point in a plane, two of its coordinates.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct P2(pub Q, pub Q);

/// The plane's view of space: the two axes kept when the one along which
/// its normal is longest is dropped, in the order that keeps a triangle's
/// turn the same as seen from the normal's side when that coordinate of the
/// normal is positive.
#[derive(Debug, Clone, Copy)]
pub struct Flat {
    u: usize,
    v: usize,
}

impl Flat {
    /// The view for a plane with normal `n`; also whether it turns the
    /// plane's triangles the other way.
    pub fn new(n: &V3) -> (Self, bool) {
        let k = longest_axis(n);
        (
            Flat {
                u: (k + 1) % 3,
                v: (k + 2) % 3,
            },
            n[k].is_negative(),
        )
    }

    /// The point's two kept coordinates.
    pub fn of(&self, p: &P3) -> P2 {
        P2(p.0[self.u].clone(), p.0[self.v].clone())
    }
}

/// The turn from `a` to `b` to `c`: `Greater` to the left, `Less` to the
/// right, `Equal` on one line.
pub fn turn(a: &P2, b: &P2, c: &P2) -> Ordering {
    let x = (&b.0 - &a.0) * (&c.1 - &a.1) - (&b.1 - &a.1) * (&c.0 - &a.0);
    x.cmp(&Q::zero())
}

/// Where the segments `a`–`b` and `c`–`d` cross at a point inside both
/// (not at an end): the fraction along `a`–`b`.
pub fn crossing(a: &P2, b: &P2, c: &P2, d: &P2) -> Option<Q> {
    let (ab, cd) = ((&b.0 - &a.0, &b.1 - &a.1), (&d.0 - &c.0, &d.1 - &c.1));
    let denom = &ab.0 * &cd.1 - &ab.1 * &cd.0;
    if denom.is_zero() {
        return None;
    }
    let ac = (&c.0 - &a.0, &c.1 - &a.1);
    let s = (&ac.0 * &cd.1 - &ac.1 * &cd.0) / &denom;
    let t = (&ac.0 * &ab.1 - &ac.1 * &ab.0) / &denom;
    let inside = |x: &Q| x.is_positive() && *x < Q::from_integer(1.into());
    (inside(&s) && inside(&t)).then_some(s)
}

/// Whether `p` lies on the segment `a`–`b`, strictly between its ends.
pub fn within(a: &P2, b: &P2, p: &P2) -> bool {
    if turn(a, b, p) != Ordering::Equal || p == a || p == b {
        return false;
    }
    let between = |x: &Q, y: &Q, z: &Q| (x <= z && z <= y) || (y <= z && z <= x);
    between(&a.0, &b.0, &p.0) && between(&a.1, &b.1, &p.1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn floats_convert_exactly_and_points_match_by_value() {
        let p = P3::from_f32([0.1, -2.5, 1e-7]);
        assert_eq!(p.to_f32(), [0.1, -2.5, 1e-7]);
        // The same crossing reached from either end is the same fraction.
        let (a, b) = (
            P3::from_f32([0.0, 0.0, -1.0]),
            P3::from_f32([0.3, 0.7, 2.0]),
        );
        let n: V3 = [Q::zero(), Q::zero(), Q::from_integer(1.into())];
        let o = P3::from_f32([0.0, 0.0, 0.0]);
        let (da, db) = (side(&n, &o, &a), side(&n, &o, &b));
        let m1 = meet(&a, &b, &da, &db);
        let m2 = meet(&b, &a, &db, &da);
        assert_eq!(m1, m2);
        assert!(side(&n, &o, &m1).is_zero());
    }

    #[test]
    fn turns_and_crossings_are_exact() {
        let q = |x: f64, y: f64| P2(Q::from_float(x).unwrap(), Q::from_float(y).unwrap());
        let (a, b) = (q(0.0, 0.0), q(1.0, 1.0));
        assert_eq!(turn(&a, &b, &q(0.1, 0.1)), Ordering::Equal);
        assert_eq!(turn(&a, &b, &q(0.0, 1.0)), Ordering::Greater);
        let s = crossing(&a, &b, &q(0.0, 1.0), &q(1.0, 0.0)).unwrap();
        assert_eq!(s, Q::new(1.into(), 2.into()));
        assert!(
            crossing(&a, &b, &q(1.0, 1.0), &q(2.0, 0.0)).is_none(),
            "meets at an end"
        );
        assert!(within(&a, &b, &q(0.25, 0.25)));
        assert!(!within(&a, &b, &q(1.0, 1.0)));
    }
}
