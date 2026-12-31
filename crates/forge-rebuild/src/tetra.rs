//! MeshForge — marching tetrahedra | v1.0.0 | Thursday 31 December 2026
//!
//! Turns a field sampled on a regular grid into the closed surface where it
//! crosses zero (Overwatch, Wednesday 4 November 2026: marching tetrahedra
//! over marching cubes and dual contouring). Each grid cube is split into
//! six tetrahedra round its main diagonal, the same in every cube
//! (Freudenthal's split), so neighbouring cubes cut their shared faces
//! alike and the surface comes out closed and manifold with no ambiguous
//! cases. A value of exactly zero counts as negative, so no corner lies on
//! the surface. Where the surface crosses an edge is found by linear
//! interpolation, kept a little off the edge's ends so no triangle
//! collapses to nothing; each crossing is one point, shared by every
//! triangle through that edge. Triangles face the positive side.

use std::collections::HashMap;

use forge_geom::DVec3;

/// How far from an edge's end a crossing may lie, as a share of the edge.
const OFF_END: f64 = 0.02;

/// A grid of samples: `n[0] × n[1] × n[2]` points from `origin`, `step`
/// apart; point `(i, j, k)` is sample `i + n[0] (j + n[1] k)`.
pub struct Grid {
    /// The first point's position, mm.
    pub origin: DVec3,
    /// The spacing, mm.
    pub step: f64,
    /// Points along each axis.
    pub n: [usize; 3],
}

impl Grid {
    /// Sample index of point `(i, j, k)`.
    pub fn index(&self, i: usize, j: usize, k: usize) -> usize {
        i + self.n[0] * (j + self.n[1] * k)
    }

    /// Point `(i, j, k)`'s position.
    pub fn position(&self, i: usize, j: usize, k: usize) -> DVec3 {
        self.origin + DVec3::new(i as f64, j as f64, k as f64) * self.step
    }

    /// Point `s`'s position.
    fn position_of(&self, s: usize) -> DVec3 {
        let (i, rest) = (s % self.n[0], s / self.n[0]);
        let (j, k) = (rest % self.n[1], rest / self.n[1]);
        self.position(i, j, k)
    }
}

/// The surface where `values` (one per grid point) crosses zero: its
/// points and triangles (three indices each), facing the positive side.
pub fn surface(grid: &Grid, values: &[f32]) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    let mut crossing: HashMap<(usize, usize), u32> = HashMap::new();
    let positive = |s: usize| values[s] > 0.0;
    // The six tetrahedra of a cube, by corner (bit 0 x, bit 1 y, bit 2 z),
    // round the diagonal from corner 0 to corner 7.
    const TETS: [[usize; 4]; 6] = [
        [0, 1, 3, 7],
        [0, 1, 5, 7],
        [0, 2, 3, 7],
        [0, 2, 6, 7],
        [0, 4, 5, 7],
        [0, 4, 6, 7],
    ];
    let [nx, ny, nz] = grid.n;
    for k in 0..nz.saturating_sub(1) {
        for j in 0..ny.saturating_sub(1) {
            for i in 0..nx.saturating_sub(1) {
                let corner: [usize; 8] = std::array::from_fn(|c| {
                    grid.index(i + (c & 1), j + ((c >> 1) & 1), k + ((c >> 2) & 1))
                });
                let signs = corner.map(positive);
                if signs.iter().all(|&s| s) || signs.iter().all(|&s| !s) {
                    continue;
                }
                for tet in TETS {
                    let s = tet.map(|c| corner[c]);
                    let inside: Vec<usize> = (0..4).filter(|&c| positive(s[c])).collect();
                    let outside: Vec<usize> = (0..4).filter(|&c| !positive(s[c])).collect();
                    let mut at = |a: usize, b: usize| {
                        let key = (s[a].min(s[b]), s[a].max(s[b]));
                        *crossing.entry(key).or_insert_with(|| {
                            let (va, vb) = (f64::from(values[s[a]]), f64::from(values[s[b]]));
                            let t = (va / (va - vb)).clamp(OFF_END, 1.0 - OFF_END);
                            let (pa, pb) = (grid.position_of(s[a]), grid.position_of(s[b]));
                            points.push(pa + (pb - pa) * t);
                            (points.len() - 1) as u32
                        })
                    };
                    let faces: Vec<[u32; 3]> = match (inside.len(), outside.len()) {
                        (1, 3) => {
                            let a = inside[0];
                            vec![[at(a, outside[0]), at(a, outside[1]), at(a, outside[2])]]
                        }
                        (3, 1) => {
                            let a = outside[0];
                            vec![[at(a, inside[0]), at(a, inside[1]), at(a, inside[2])]]
                        }
                        (2, 2) => {
                            let (a, b, c, d) = (inside[0], inside[1], outside[0], outside[1]);
                            let q = [at(a, c), at(a, d), at(b, d), at(b, c)];
                            vec![[q[0], q[1], q[2]], [q[0], q[2], q[3]]]
                        }
                        _ => Vec::new(),
                    };
                    // Facing the positive side.
                    let mean = |cs: &[usize]| {
                        cs.iter().map(|&c| grid.position_of(s[c])).sum::<DVec3>() / cs.len() as f64
                    };
                    let toward = mean(&inside) - mean(&outside);
                    for f in faces {
                        let [p, q, r] = f.map(|v| points[v as usize]);
                        if (q - p).cross(r - p).dot(toward) < 0.0 {
                            triangles.push([f[0], f[2], f[1]]);
                        } else {
                            triangles.push(f);
                        }
                    }
                }
            }
        }
    }
    (points, triangles)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The surface of a sphere of radius `r` round the grid's middle,
    /// positive inside.
    fn ball(n: usize, r: f64) -> (Grid, Vec<f32>) {
        let grid = Grid {
            origin: DVec3::splat(-1.0),
            step: 2.0 / (n - 1) as f64,
            n: [n; 3],
        };
        let mut v = vec![0.0; n * n * n];
        for k in 0..n {
            for j in 0..n {
                for i in 0..n {
                    v[grid.index(i, j, k)] = (r - grid.position(i, j, k).length()) as f32;
                }
            }
        }
        (grid, v)
    }

    #[test]
    fn a_ball_comes_out_closed_and_facing_its_inside() {
        let (grid, v) = ball(21, 0.7);
        let (p, t) = surface(&grid, &v);
        assert!(!t.is_empty());
        // Closed and manifold: every edge in exactly two triangles, once
        // each way.
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for f in &t {
            for e in 0..3 {
                let (a, b) = (f[e], f[(e + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
        assert!(edges.values().all(|&n| n == 0), "each edge once each way");
        // Every point on the sphere within the grid's reach.
        for q in &p {
            assert!((q.length() - 0.7).abs() < grid.step);
        }
        // Faces toward the positive side, the inside: the signed volume
        // is negative.
        let volume: f64 = t
            .iter()
            .map(|f| {
                let [a, b, c] = f.map(|v| p[v as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum();
        let sphere = 4.0 / 3.0 * std::f64::consts::PI * 0.343;
        assert!(
            volume < 0.0 && (-volume - sphere).abs() < 0.1 * sphere,
            "{volume}"
        );
    }
}
