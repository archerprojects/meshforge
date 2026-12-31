//! MeshForge — Remesh: the sizing field | v1.0.0 | Thursday 31 December 2026
//!
//! How long each edge should be, point by point, for Remesh's **Tolerance**
//! and **Count** rows (production notes §4.21), after Dunyach,
//! Vanderhaeghe, Barthe and Botsch, "Adaptive Remeshing for Real-Time Mesh
//! Deformation" (Eurographics 2013, short papers, 29–32):
//!
//! * a chord of length `l` across an arc of radius `r` stands off it by
//!   `ε` when `l = 2√(2rε − ε²)`; scaled to an equilateral triangle, the
//!   edge length for a tolerance `ε` at a point of curvature `κ` is
//!   `L = √(6ε/κ − 3ε²)`;
//! * `κ` is the largest absolute principal curvature, `κ = H + √(H² − K)`,
//!   from the cotangent mean curvature `H = ½‖Δx‖` and the angle-defect
//!   Gaussian curvature `K = (2π − Σθ) / A` over the mixed Voronoi area `A`
//!   (Meyer, Desbrun, Schröder and Barr, 2003);
//! * `L` is held between the **Shortest Edge** and the **Longest Edge**;
//! * a point on a feature line takes the average of its neighbours off the
//!   line (here also a point on the area's border, where `H` and `K` are
//!   not defined).
//!
//! The paper meets its tolerance on average, "while the RMS error is below
//! ε, the maximum Hausdorff error typically is not": Remesh measures the
//! result and runs again where it is over (`isotropic`).
//!
//! **Grading** (Overwatch, Friday 13 November 2026): no adaptive place is
//! longer than a neighbour's length plus [`GRADING`] of the distance
//! between them, so a sharp ridge reading short never sits beside faces
//! many times longer (the raven at 0.02 mm: the worst distances fell about
//! five times).
//!
//! **Bounds** (Overwatch, Friday 13 November 2026): the Shortest Edge not
//! set (0) is the area's own median edge, so the result is never finer
//! than the scan; the Longest Edge not set has no limit (the area's size
//! in practice).
//!
//! **Count** rows take the same sizing, the tolerance found by halving so
//! that the estimate lands on the count typed (Overwatch).

use std::f64::consts::{FRAC_PI_2, TAU};

use forge_geom::DVec3;

/// How much an adaptive length may grow per mm away from a shorter one.
pub const GRADING: f64 = 0.5;

/// Faces an equilateral triangle of edge 1 covers: √3 / 4.
pub const TRIANGLE_AREA: f64 = 0.433_012_701_892_219_3;

/// A row's setting, as the engine takes it.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum Target {
    /// The row's faces stay.
    #[default]
    Keep,
    /// Even faces at this edge length, mm.
    Length(f64),
    /// The fewest faces within this distance of the original, mm.
    Tolerance(f64),
    /// About this many faces.
    Count(u64),
}

impl Target {
    /// Whether the row remeshes: a value of 0 is not set, and keeps.
    pub fn is_set(self) -> bool {
        match self {
            Target::Keep => false,
            Target::Length(x) | Target::Tolerance(x) => x > 0.0,
            Target::Count(n) => n > 0,
        }
    }

    /// Whether the row's sizing follows the curvature.
    pub fn adaptive(self) -> bool {
        self.is_set() && matches!(self, Target::Tolerance(_) | Target::Count(_))
    }
}

/// The Shortest and Longest Edge, mm; 0 is not set.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Bounds {
    /// The Shortest Edge; not set, the area's median edge.
    pub shortest: f64,
    /// The Longest Edge; not set, no limit.
    pub longest: f64,
}

/// The remeshed area's curvature, by place.
pub struct Curvature {
    /// Each place's largest absolute principal curvature, 1/mm.
    kappa: Vec<f64>,
    /// Places on a feature line or the area's border.
    special: Vec<bool>,
    /// Each place's neighbours: `next[start[p]..start[p + 1]]`.
    start: Vec<u32>,
    next: Vec<u32>,
    /// Each triangle's area, mm².
    area: Vec<f64>,
    /// Each place's point.
    pos: Vec<DVec3>,
    /// The Shortest Edge in force, mm.
    pub shortest: f64,
    /// The Longest Edge in force, mm.
    pub longest: f64,
}

impl Curvature {
    /// The curvature of the triangles `tris` (by place, `pos` each place's
    /// point), with creases at `feature_angle` degrees (0: none).
    pub fn of(pos: &[DVec3], tris: &[[u32; 3]], feature_angle: f64, bounds: Bounds) -> Self {
        let n = pos.len();
        let mut lap = vec![DVec3::ZERO; n];
        let mut mixed = vec![0.0f64; n];
        let mut angles = vec![0.0f64; n];
        let mut special = vec![false; n];
        let mut area = vec![0.0f64; tris.len()];
        for (t, &[i, j, k]) in tris.iter().enumerate() {
            let (a, b, c) = (pos[i as usize], pos[j as usize], pos[k as usize]);
            let ar = 0.5 * (b - a).cross(c - a).length();
            area[t] = ar;
            let (ai, aj, ak) = (
                (b - a).angle_between(c - a),
                (c - b).angle_between(a - b),
                (a - c).angle_between(b - c),
            );
            let cot = |x: f64| x.cos() / x.sin();
            if ar <= 0.0
                || [ai, aj, ak]
                    .iter()
                    .any(|x| !x.is_finite() || x.sin() < 1e-9)
            {
                for v in [i, j, k] {
                    special[v as usize] = true;
                }
                continue;
            }
            let (i, j, k) = (i as usize, j as usize, k as usize);
            angles[i] += ai;
            angles[j] += aj;
            angles[k] += ak;
            // Edge j–k lies opposite i, and so on.
            let (ci, cj, ck) = (cot(ai), cot(aj), cot(ak));
            lap[j] += ci * (c - b);
            lap[k] += ci * (b - c);
            lap[i] += cj * (c - a);
            lap[k] += cj * (a - c);
            lap[i] += ck * (b - a);
            lap[j] += ck * (a - b);
            // Meyer et al.'s mixed area.
            if ai > FRAC_PI_2 {
                mixed[i] += ar / 2.0;
                mixed[j] += ar / 4.0;
                mixed[k] += ar / 4.0;
            } else if aj > FRAC_PI_2 {
                mixed[i] += ar / 4.0;
                mixed[j] += ar / 2.0;
                mixed[k] += ar / 4.0;
            } else if ak > FRAC_PI_2 {
                mixed[i] += ar / 4.0;
                mixed[j] += ar / 4.0;
                mixed[k] += ar / 2.0;
            } else {
                mixed[i] += ((a - c).length_squared() * cj + (a - b).length_squared() * ck) / 8.0;
                mixed[j] += ((b - a).length_squared() * ck + (b - c).length_squared() * ci) / 8.0;
                mixed[k] += ((c - b).length_squared() * ci + (c - a).length_squared() * cj) / 8.0;
            }
        }
        // Edges, sorted, each with its triangle: borders, creases and the
        // neighbours.
        let mut edges: Vec<([u32; 2], u32)> = Vec::with_capacity(3 * tris.len());
        for (t, &[a, b, c]) in tris.iter().enumerate() {
            for (x, y) in [(a, b), (b, c), (c, a)] {
                edges.push((if x < y { [x, y] } else { [y, x] }, t as u32));
            }
        }
        edges.sort_unstable();
        let limit = feature_angle.to_radians().cos();
        let normal = |t: u32| {
            let [a, b, c] = tris[t as usize].map(|v| pos[v as usize]);
            (b - a).cross(c - a)
        };
        let mut unique: Vec<[u32; 2]> = Vec::new();
        let mut lengths: Vec<f64> = Vec::new();
        let mut i = 0;
        while i < edges.len() {
            let e = edges[i].0;
            let mut j = i + 1;
            while j < edges.len() && edges[j].0 == e {
                j += 1;
            }
            let border = j - i != 2;
            let crease = !border && feature_angle > 0.0 && {
                let (n1, n2) = (normal(edges[i].1), normal(edges[i + 1].1));
                match (n1.try_normalize(), n2.try_normalize()) {
                    (Some(n1), Some(n2)) => n1.dot(n2) < limit,
                    _ => false,
                }
            };
            if border || crease {
                special[e[0] as usize] = true;
                special[e[1] as usize] = true;
            }
            unique.push(e);
            lengths.push((pos[e[0] as usize] - pos[e[1] as usize]).length());
            i = j;
        }
        let mut count = vec![0u32; n + 1];
        for &[a, b] in &unique {
            count[a as usize] += 1;
            count[b as usize] += 1;
        }
        let mut start = vec![0u32; n + 1];
        for p in 0..n {
            start[p + 1] = start[p] + count[p];
        }
        let mut fill = start.clone();
        let mut next = vec![0u32; start[n] as usize];
        for &[a, b] in &unique {
            next[fill[a as usize] as usize] = b;
            fill[a as usize] += 1;
            next[fill[b as usize] as usize] = a;
            fill[b as usize] += 1;
        }
        let kappa: Vec<f64> = (0..n)
            .map(|p| {
                if mixed[p] <= 0.0 {
                    return f64::NAN;
                }
                let h = 0.5 * lap[p].length() / (2.0 * mixed[p]);
                let k = (TAU - angles[p]) / mixed[p];
                h + (h * h - k).max(0.0).sqrt()
            })
            .collect();
        let shortest = if bounds.shortest > 0.0 {
            bounds.shortest
        } else if lengths.is_empty() {
            0.0
        } else {
            let m = lengths.len() / 2;
            *lengths.select_nth_unstable_by(m, f64::total_cmp).1
        };
        let longest = if bounds.longest > 0.0 {
            bounds.longest.max(shortest)
        } else {
            // No limit: the area's size.
            let used = || tris.iter().flatten().map(|&v| pos[v as usize]);
            let lo = used().fold(DVec3::splat(f64::INFINITY), DVec3::min);
            let hi = used().fold(DVec3::splat(f64::NEG_INFINITY), DVec3::max);
            (hi - lo).length().max(shortest)
        };
        Self {
            kappa,
            pos: pos.to_vec(),
            special,
            start,
            next,
            area,
            shortest,
            longest,
        }
    }

    /// Place `p`'s neighbours.
    pub fn neighbours(&self, p: u32) -> &[u32] {
        &self.next[self.start[p as usize] as usize..self.start[p as usize + 1] as usize]
    }

    /// The edge length for tolerance `eps` at curvature `k`, within the
    /// bounds.
    fn length_for(&self, eps: f64, k: f64) -> f64 {
        // The chord formula holds while ε is under the radius 1/κ; at or
        // over it any length stays within, and past it the formula would
        // fall again.
        let l = if k.is_finite() && k > 0.0 && eps * k < 1.0 {
            (6.0 * eps / k - 3.0 * eps * eps).sqrt()
        } else {
            f64::INFINITY
        };
        l.clamp(self.shortest, self.longest)
    }

    /// The edge length for tolerance `eps` at place `p`; on a feature line
    /// or the border, the average of its neighbours off them.
    pub fn length_at(&self, eps: f64, p: u32) -> f64 {
        if !self.special[p as usize] {
            return self.length_for(eps, self.kappa[p as usize]);
        }
        let (mut sum, mut n) = (0.0, 0usize);
        for &q in self.neighbours(p) {
            if !self.special[q as usize] {
                sum += self.length_for(eps, self.kappa[q as usize]);
                n += 1;
            }
        }
        if n > 0 {
            sum / n as f64
        } else if self.kappa[p as usize].is_finite() {
            self.length_for(eps, self.kappa[p as usize])
        } else {
            self.shortest
        }
    }

    /// About how many faces the triangles in `row` would make at tolerance
    /// `eps`, graded.
    fn count_at(
        &self,
        tris: &[[u32; 3]],
        rows: &[u32],
        row: u32,
        eps: f64,
        scratch: &mut [f64],
    ) -> f64 {
        scratch.fill(f64::INFINITY);
        for (t, tri) in tris.iter().enumerate() {
            if rows[t] == row {
                for &v in tri {
                    let s = &mut scratch[v as usize];
                    if s.is_infinite() {
                        *s = self.length_at(eps, v);
                    }
                }
            }
        }
        self.grade(scratch, |_| true);
        let mut total = 0.0;
        for (t, tri) in tris.iter().enumerate() {
            if rows[t] == row {
                let l: f64 = tri.iter().map(|&v| scratch[v as usize]).sum::<f64>() / 3.0;
                total += self.area[t] / (TRIANGLE_AREA * l * l);
            }
        }
        total
    }

    /// Grades `field` in place: a place `may` lowers is held to no more
    /// than a neighbour's length plus [`GRADING`] of the distance between
    /// them. Endless places neither give nor take.
    pub fn grade(&self, field: &mut [f64], may: impl Fn(u32) -> bool) {
        use std::cmp::Reverse;
        use std::collections::BinaryHeap;
        // Shortest first; a positive length's bits sort as the length.
        let mut heap: BinaryHeap<Reverse<(u64, u32)>> = field
            .iter()
            .enumerate()
            .filter(|(_, l)| l.is_finite())
            .map(|(p, l)| Reverse((l.to_bits(), p as u32)))
            .collect();
        while let Some(Reverse((bits, p))) = heap.pop() {
            let l = f64::from_bits(bits);
            if l > field[p as usize] {
                continue;
            }
            let at = self.pos[p as usize];
            for &q in self.neighbours(p) {
                let x = field[q as usize];
                if !x.is_finite() || !may(q) {
                    continue;
                }
                let cap = l + GRADING * (self.pos[q as usize] - at).length();
                if cap < x {
                    field[q as usize] = cap;
                    heap.push(Reverse((cap.to_bits(), q)));
                }
            }
        }
    }

    /// The tolerance at which the triangles in `row` would make about
    /// `count` faces, mm.
    pub fn solve_count(&self, tris: &[[u32; 3]], rows: &[u32], row: u32, count: u64) -> f64 {
        let mut scratch = vec![f64::INFINITY; self.kappa.len()];
        // The count falls as the tolerance grows: halve on its logarithm.
        let (mut lo, mut hi) = ((self.shortest * 1e-6).max(1e-12).ln(), self.longest.ln());
        let target = count as f64;
        // 25 halvings: the graded count is the cost, each a pass over the
        // area.
        for _ in 0..25 {
            let mid = 0.5 * (lo + hi);
            if self.count_at(tris, rows, row, mid.exp(), &mut scratch) > target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (0.5 * (lo + hi)).exp()
    }
}

/// Each place's edge length: the shortest any of its triangles' rows
/// gives (`tols[row]` the tolerance of an adaptive row), adaptive places
/// graded. Places in no triangle stay endless.
pub fn field(
    places: usize,
    tris: &[[u32; 3]],
    rows: &[u32],
    targets: &[Target],
    tols: &[f64],
    curvature: Option<&Curvature>,
) -> Vec<f64> {
    let mut out = vec![f64::INFINITY; places];
    for (t, tri) in tris.iter().enumerate() {
        let r = rows[t] as usize;
        for &v in tri {
            let l = match (targets[r], curvature) {
                (Target::Length(l), _) => l,
                (_, Some(c)) => c.length_at(tols[r], v),
                _ => continue,
            };
            let o = &mut out[v as usize];
            *o = o.min(l);
        }
    }
    if let Some(c) = curvature {
        let adaptive = adaptive_places(places, tris, rows, targets);
        c.grade(&mut out, |p| adaptive[p as usize]);
    }
    out
}

/// Places on a triangle of an adaptive row: those grading may lower.
pub fn adaptive_places(
    places: usize,
    tris: &[[u32; 3]],
    rows: &[u32],
    targets: &[Target],
) -> Vec<bool> {
    let mut out = vec![false; places];
    for (t, tri) in tris.iter().enumerate() {
        if targets[rows[t] as usize].adaptive() {
            for &v in tri {
                out[v as usize] = true;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat grid of `n` × `n` squares of side `s`, two triangles each,
    /// with `z` raising its points.
    fn grid(n: usize, s: f64, z: impl Fn(f64, f64) -> f64) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let mut pos = Vec::new();
        for j in 0..=n {
            for i in 0..=n {
                let (x, y) = (i as f64 * s, j as f64 * s);
                pos.push(DVec3::new(x, y, z(x, y)));
            }
        }
        let id = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        let mut tris = Vec::new();
        for j in 0..n {
            for i in 0..n {
                tris.push([id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                tris.push([id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        (pos, tris)
    }

    #[test]
    fn a_cylinder_reads_its_radius() {
        // z = √(r² − x²) near x = 0: a cylinder of radius 10 along y.
        let (pos, tris) = grid(40, 0.1, |x, _| (100.0 - (x - 2.0).powi(2)).sqrt());
        let c = Curvature::of(&pos, &tris, 0.0, Bounds::default());
        let mid = (20 * 41 + 20) as usize;
        assert!((c.kappa[mid] - 0.1).abs() < 0.01, "κ {}", c.kappa[mid]);
        // L = √(6ε/κ − 3ε²) at ε 0.01: about 0.775 mm.
        let l = c.length_at(0.01, mid as u32);
        assert!((l - 0.7746).abs() < 0.05, "L {l}");
    }

    #[test]
    fn flat_is_long_and_the_bounds_hold() {
        let (pos, tris) = grid(10, 0.5, |_, _| 0.0);
        let c = Curvature::of(
            &pos,
            &tris,
            0.0,
            Bounds {
                shortest: 0.0,
                longest: 3.0,
            },
        );
        assert_eq!(c.length_at(0.01, 60), 3.0);
        // Not set, the Shortest Edge is the median edge: 0.5 mm here.
        assert_eq!(c.shortest, 0.5);
    }

    #[test]
    fn the_count_is_solved() {
        let (pos, tris) = grid(40, 0.1, |x, _| (100.0 - (x - 2.0).powi(2)).sqrt());
        let c = Curvature::of(
            &pos,
            &tris,
            0.0,
            Bounds {
                shortest: 0.01,
                longest: 0.0,
            },
        );
        let rows = vec![0u32; tris.len()];
        let eps = c.solve_count(&tris, &rows, 0, 200);
        let mut scratch = vec![f64::INFINITY; pos.len()];
        let n = c.count_at(&tris, &rows, 0, eps, &mut scratch);
        assert!((n - 200.0).abs() < 2.0, "{n} at ε {eps}");
    }

    #[test]
    fn a_tolerance_over_the_radius_is_the_longest() {
        // κ 0.1: radius 10 mm. At ε 15 mm and 25 mm any length fits.
        let (pos, tris) = grid(40, 0.1, |x, _| (100.0 - (x - 2.0).powi(2)).sqrt());
        let c = Curvature::of(
            &pos,
            &tris,
            0.0,
            Bounds {
                shortest: 0.0,
                longest: 50.0,
            },
        );
        let mid = (20 * 41 + 20) as u32;
        assert_eq!(c.length_at(15.0, mid), 50.0);
        assert_eq!(c.length_at(25.0, mid), 50.0);
        assert!(c.length_at(5.0, mid) < 50.0);
    }

    #[test]
    fn grading_holds_the_growth() {
        // A flat sheet, one short place in the middle.
        let (pos, tris) = grid(20, 0.1, |_, _| 0.0);
        let c = Curvature::of(&pos, &tris, 0.0, Bounds::default());
        let mid = 10 * 21 + 10;
        let mut f = vec![5.0; pos.len()];
        f[mid] = 0.05;
        // The last place is kept: grading may not lower it.
        let last = pos.len() - 1;
        c.grade(&mut f, |p| p as usize != last);
        assert_eq!(f[mid], 0.05);
        assert_eq!(f[last], 5.0);
        // The next place along grows by half the 0.1 mm between them.
        assert!((f[mid + 1] - 0.1).abs() < 1e-9, "{}", f[mid + 1]);
        for (p, &l) in f.iter().enumerate().filter(|&(p, _)| p != last) {
            for &q in c.neighbours(p as u32) {
                let gap = (pos[q as usize] - pos[p]).length();
                assert!(
                    q as usize == last || l <= f[q as usize] + GRADING * gap + 1e-9,
                    "place {p} against {q}"
                );
            }
        }
    }
}
