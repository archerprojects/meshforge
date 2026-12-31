//! MeshForge — generalised winding numbers | v1.0.0 | Thursday 31 December 2026
//!
//! SD-MF-022 transfer from SculptWerks commit
//! `2c9798e5d5acb12a6f5bdc313032d82246858c7d`,
//! `crates/werks-geom/src/winding.rs`. MeshForge now owns the shared implementation.
//!
//! The generalised winding number (Jacobson,
//! Kavan and Sorkine-Hornung, 2013) is the sum of the solid angles the
//! triangles take up seen from a point, over 4π: 1 inside a closed mesh
//! whose faces face out, 0 outside, and in between near holes and cracks,
//! so a threshold of ½ still gives a sensible answer on a broken scan.
//!
//! **Fast** (Barill, Dickson, Schmidt, Levin and Jacobson, 2018): the
//! triangles are held in a tree; a node far from the query point (farther
//! than [`BETA`] times its radius) counts as one dipole, its area-weighted
//! normal at its area-weighted centre, instead of triangle by triangle; near
//! nodes are opened and their triangles summed exactly (each triangle's
//! solid angle by van Oosterom and Strackee, 1983). Only the first-order
//! term is used here with β = 4. Values close to the threshold are
//! approximate. Classification on the surface itself is ambiguous.
//! Cavity walls must have opposite orientation to the enclosing shell.

use crate::DVec3;

/// How many radii away a node must be to count as one dipole.
pub const BETA: f64 = 4.0;
/// Most triangles per leaf.
const LEAF: usize = 8;

/// One node of the tree.
#[derive(Debug, Clone, Copy)]
struct Node {
    /// The area-weighted centre of its triangles.
    centre: DVec3,
    /// The sum of its triangles' area vectors (half the cross products).
    normal: DVec3,
    /// The farthest corner from the centre.
    radius: f64,
    /// Leaf: the first of its triangles in `order`; interior: the left
    /// child (the right is the next node built after the left's subtree,
    /// kept in `right`).
    first: u32,
    /// Leaf: its triangle count; interior: 0.
    count: u32,
    /// Interior: the right child.
    right: u32,
}

/// The winding-number tree over a mesh's triangles.
#[derive(Debug, Clone, Default)]
pub struct Winding {
    tris: Vec<[DVec3; 3]>,
    order: Vec<u32>,
    nodes: Vec<Node>,
}

/// The solid angle triangle `a b c` takes up seen from the origin, signed
/// by its winding (van Oosterom and Strackee, 1983).
fn solid_angle(a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let (la, lb, lc) = (a.length(), b.length(), c.length());
    let num = a.dot(b.cross(c));
    let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
    2.0 * num.atan2(den)
}

impl Winding {
    /// The tree over `triangles` (three indices into `points` each).
    pub fn build(points: &[[f32; 3]], triangles: &[u32]) -> Self {
        let at = |i: u32| {
            let p = points[i as usize];
            DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
        };
        let tris: Vec<[DVec3; 3]> = triangles
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| [at(t[0]), at(t[1]), at(t[2])])
            .collect();
        let mut w = Self {
            order: (0..tris.len() as u32).collect(),
            tris,
            nodes: Vec::new(),
        };
        if !w.tris.is_empty() {
            let n = w.order.len();
            w.split(0, n);
        }
        w
    }

    /// Builds the node over `order[from..to]`, returning its index.
    fn split(&mut self, from: usize, to: usize) -> u32 {
        let (mut normal, mut weighted, mut area) = (DVec3::ZERO, DVec3::ZERO, 0.0);
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for &t in &self.order[from..to] {
            let [a, b, c] = self.tris[t as usize];
            let n = (b - a).cross(c - a) * 0.5;
            let s = n.length();
            normal += n;
            weighted += (a + b + c) / 3.0 * s;
            area += s;
            for p in [a, b, c] {
                lo = lo.min(p);
                hi = hi.max(p);
            }
        }
        let centre = if area > 0.0 {
            weighted / area
        } else {
            (lo + hi) * 0.5
        };
        let radius = self.order[from..to]
            .iter()
            .flat_map(|&t| self.tris[t as usize])
            .map(|p| p.distance(centre))
            .fold(0.0, f64::max);
        let me = self.nodes.len() as u32;
        self.nodes.push(Node {
            centre,
            normal,
            radius,
            first: from as u32,
            count: (to - from) as u32,
            right: 0,
        });
        if to - from > LEAF {
            let axis = (hi - lo).max_position();
            let mid = (from + to) / 2;
            let tris = &self.tris;
            self.order[from..to].select_nth_unstable_by(mid - from, |&x, &y| {
                let cx = (tris[x as usize][0] + tris[x as usize][1] + tris[x as usize][2])[axis];
                let cy = (tris[y as usize][0] + tris[y as usize][1] + tris[y as usize][2])[axis];
                cx.total_cmp(&cy)
            });
            let left = self.split(from, mid);
            let right = self.split(mid, to);
            let node = &mut self.nodes[me as usize];
            node.first = left;
            node.count = 0;
            node.right = right;
        }
        me
    }

    /// The winding number at `q`: about 1 inside, 0 outside.
    pub fn at(&self, q: DVec3) -> f64 {
        if self.nodes.is_empty() {
            return 0.0;
        }
        let mut sum = 0.0;
        let mut stack = vec![0u32];
        while let Some(i) = stack.pop() {
            let node = self.nodes[i as usize];
            let d = node.centre - q;
            let r = d.length();
            if r > BETA * node.radius && r > 0.0 {
                sum += node.normal.dot(d) / (r * r * r);
                continue;
            }
            if node.count > 0 {
                let leaf = node.first as usize..(node.first + node.count) as usize;
                for &t in &self.order[leaf] {
                    let [a, b, c] = self.tris[t as usize];
                    sum += solid_angle(a - q, b - q, c - q);
                }
            } else {
                stack.push(node.first);
                stack.push(node.right);
            }
        }
        sum / (4.0 * std::f64::consts::PI)
    }

    /// Inside material with an outward-facing exterior and inward-facing cavities.
    /// A globally reversed shell has negative winding. For scans with unknown
    /// global orientation, use [`Self::inside_either_orientation`].
    pub fn inside(&self, q: DVec3) -> bool {
        self.at(q) > 0.5
    }

    /// Accept either global orientation. Take the magnitude after summing
    /// all signed contributions so a correctly oriented cavity still cancels.
    /// This cannot repair inconsistent orientation within a shell.
    pub fn inside_either_orientation(&self, q: DVec3) -> bool {
        self.at(q).abs() > 0.5
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ball of radius 10, faces facing out; `open` leaves out a cap.
    fn ball(open: bool) -> (Vec<[f32; 3]>, Vec<u32>) {
        let (around, up) = (48u32, 24u32);
        let mut p = vec![[0.0f32, 0.0, 10.0]];
        for j in 1..up {
            for i in 0..around {
                let (a, b) = (
                    std::f32::consts::TAU * i as f32 / around as f32,
                    std::f32::consts::PI * j as f32 / up as f32,
                );
                p.push([
                    10.0 * b.sin() * a.cos(),
                    10.0 * b.sin() * a.sin(),
                    10.0 * b.cos(),
                ]);
            }
        }
        p.push([0.0, 0.0, -10.0]);
        let bottom = p.len() as u32 - 1;
        let ring = |j: u32, i: u32| 1 + (j - 1) * around + i % around;
        let mut t = Vec::new();
        for i in 0..around {
            if !open {
                t.extend_from_slice(&[0, ring(1, i), ring(1, i + 1)]);
            }
            t.extend_from_slice(&[bottom, ring(up - 1, i + 1), ring(up - 1, i)]);
        }
        for j in 1..up - 1 {
            for i in 0..around {
                t.extend_from_slice(&[ring(j, i), ring(j + 1, i), ring(j + 1, i + 1)]);
                t.extend_from_slice(&[ring(j, i), ring(j + 1, i + 1), ring(j, i + 1)]);
            }
        }
        (p, t)
    }

    #[test]
    fn one_inside_zero_outside() {
        let (p, t) = ball(false);
        let w = Winding::build(&p, &t);
        assert!((w.at(DVec3::ZERO) - 1.0).abs() < 1e-2);
        assert!((w.at(DVec3::new(3.0, -2.0, 5.0)) - 1.0).abs() < 1e-2);
        assert!(w.at(DVec3::new(30.0, 0.0, 0.0)).abs() < 1e-2);
        assert!(w.at(DVec3::new(0.0, 10.5, 0.0)).abs() < 1e-2);
        assert!(w.inside(DVec3::new(0.0, 9.0, 0.0)));
        assert!(!w.inside(DVec3::new(0.0, 0.0, 11.0)));
    }

    #[test]
    fn reversed_shell_preserves_signed_winding() {
        let (p, mut t) = ball(false);
        t.reverse();
        let w = Winding::build(&p, &t);
        assert!((w.at(DVec3::ZERO) + 1.).abs() < 1e-2);
        assert!(!w.inside(DVec3::ZERO));
        assert!(w.inside_either_orientation(DVec3::ZERO));
        assert!(!w.inside_either_orientation(DVec3::X * 12.));
    }

    #[test]
    fn hollow_shell_preserves_cavity_in_both_orientations() {
        let (mut p, mut t) = ball(false);
        let offset = p.len() as u32;
        p.extend_from_within(..);
        for v in &mut p[offset as usize..] {
            *v = v.map(|x| x * 0.5);
        }
        let inner: Vec<_> = t.iter().rev().map(|&i| i + offset).collect();
        t.extend(inner);
        for outward in [true, false] {
            let w = Winding::build(&p, &t);
            assert!(w.at(DVec3::ZERO).abs() < 0.02);
            assert!(!w.inside_either_orientation(DVec3::X * 4.));
            assert!(w.inside_either_orientation(DVec3::X * 7.));
            assert_eq!(w.inside(DVec3::X * 7.), outward);
            assert!(!w.inside_either_orientation(DVec3::X * 12.));
            t.reverse();
        }
    }

    #[test]
    fn fast_matches_exact_far_and_near() {
        let (p, t) = ball(true); // open at the top: values in between
        let w = Winding::build(&p, &t);
        let exact = |q: DVec3| {
            t.as_chunks::<3>()
                .0
                .iter()
                .map(|c| {
                    let at = |i: u32| DVec3::from_array(p[i as usize].map(f64::from)) - q;
                    solid_angle(at(c[0]), at(c[1]), at(c[2]))
                })
                .sum::<f64>()
                / (4.0 * std::f64::consts::PI)
        };
        for q in [
            DVec3::ZERO,
            DVec3::new(0.0, 0.0, 9.5),
            DVec3::new(0.0, 0.0, 14.0),
            DVec3::new(25.0, 3.0, -4.0),
            DVec3::new(-6.0, 6.0, 0.0),
        ] {
            assert!(
                (w.at(q) - exact(q)).abs() < 1e-2,
                "{q}: {} {}",
                w.at(q),
                exact(q)
            );
        }
        // Deep inside an open ball, still inside.
        assert!(w.inside(DVec3::new(0.0, 0.0, -5.0)));
    }
}
