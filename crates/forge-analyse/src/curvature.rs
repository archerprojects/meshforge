//! MeshForge — curvature | v1.0.0 | Thursday 31 December 2026
//!
//! Discrete curvature over a triangle mesh (M08's Curvature map): a scalar at
//! every point, drawn in the map colours. Free of UI.
//!
//! * **Gaussian** is the angle deficit at a point — 2π less the triangle
//!   angles meeting there (π less, at a boundary point), by Gauss–Bonnet
//!   summing to 2πχ over a closed surface. Radians, scale-free.
//! * **Mean** is ½|Δp|, the cotangent Laplace–Beltrami of the position
//!   (Meyer, Desbrun, Schröder, Barr, "Discrete differential-geometry
//!   operators for triangulated 2-manifolds", 2003): K(p) = (1/2A) Σ_j
//!   (cot α + cot β)(p − p_j), and the mean curvature is |K|/2, in 1/mm.
//!
//! A point's two values and the robust display range of each (the 2nd to the
//! 98th centile, so a few spikes do not flatten the rest) are returned.

use std::collections::HashMap;
use std::f64::consts::PI;

use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;

/// A mesh's discrete curvature, a value per point (NaN where none).
#[derive(Debug, Clone, Default)]
pub struct Curvature {
    /// Mean curvature, 1/mm (NaN at a boundary point).
    pub mean: Vec<f64>,
    /// Gaussian curvature as the angle deficit, radians.
    pub gaussian: Vec<f64>,
    /// The robust display range of the mean (2nd–98th centile).
    pub mean_range: (f64, f64),
    /// The robust display range of the Gaussian (2nd–98th centile).
    pub gauss_range: (f64, f64),
}

fn pos(mesh: &RawMesh, v: u32) -> DVec3 {
    DVec3::from(mesh.positions()[v as usize].map(f64::from))
}

fn edge(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

/// The curvature of `mesh` at every point.
pub fn curvature(mesh: &RawMesh) -> Curvature {
    let n = mesh.vertex_count();
    let tris = mesh.triangles();
    let mut angle_sum = vec![0.0f64; n];
    let mut area = vec![0.0f64; n];
    let mut lap = vec![DVec3::ZERO; n];
    let mut edge_faces: HashMap<(u32, u32), u32> = HashMap::new();

    let (triangles, _) = tris.as_chunks::<3>();
    for t in triangles {
        let (i, j, k) = (t[0], t[1], t[2]);
        let (a, b, c) = (pos(mesh, i), pos(mesh, j), pos(mesh, k));
        let cross = (b - a).cross(c - a);
        let twice = cross.length();
        if twice <= 1e-18 {
            continue; // degenerate
        }
        let tri_area = twice / 2.0;
        for v in [i, j, k] {
            area[v as usize] += tri_area / 3.0;
        }
        // Angle at each corner, and the cotangent of each, which weights the
        // Laplacian on the opposite edge.
        for (o, u, w) in [(i, j, k), (j, k, i), (k, i, j)] {
            let (po, pu, pw) = (pos(mesh, o), pos(mesh, u), pos(mesh, w));
            let (e1, e2) = (pu - po, pw - po);
            let dot = e1.dot(e2);
            let sin = e1.cross(e2).length().max(1e-18);
            angle_sum[o as usize] += sin.atan2(dot); // atan2(|u×v|, u·v)
            // cot(angle at o) weights the opposite edge (u, w).
            let cot = dot / sin;
            lap[u as usize] += (pu - pw) * cot;
            lap[w as usize] += (pw - pu) * cot;
        }
        for (u, w) in [(i, j), (j, k), (k, i)] {
            *edge_faces.entry(edge(u, w)).or_default() += 1;
        }
    }

    let mut boundary = vec![false; n];
    for ((u, w), count) in &edge_faces {
        if *count == 1 {
            boundary[*u as usize] = true;
            boundary[*w as usize] = true;
        }
    }

    let mut out = Curvature {
        mean: vec![f64::NAN; n],
        gaussian: vec![f64::NAN; n],
        ..Curvature::default()
    };
    for v in 0..n {
        if area[v] <= 0.0 {
            continue;
        }
        let full = if boundary[v] { PI } else { 2.0 * PI };
        out.gaussian[v] = full - angle_sum[v];
        out.mean[v] = if boundary[v] {
            f64::NAN
        } else {
            lap[v].length() / (4.0 * area[v])
        };
    }
    out.mean_range = centile_range(&out.mean);
    out.gauss_range = centile_range(&out.gaussian);
    out
}

/// The 2nd to 98th centile of the finite values, so a few spikes do not
/// flatten the map; equal ends widen to a unit so the shade still spreads.
fn centile_range(values: &[f64]) -> (f64, f64) {
    let mut finite: Vec<f64> = values.iter().copied().filter(|v| v.is_finite()).collect();
    if finite.is_empty() {
        return (0.0, 1.0);
    }
    finite.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let at = |f: f64| finite[((finite.len() - 1) as f64 * f).round() as usize];
    let (lo, hi) = (at(0.02), at(0.98));
    if hi > lo { (lo, hi) } else { (lo, lo + 1.0) }
}

/// A value in the map colours (red 1 at `range`'s high, blue 0 at its low);
/// NaN gives −1 (black, unshaded), as [`crate::thickness::shade`] does.
pub fn shade(value: f64, range: (f64, f64)) -> f32 {
    if value.is_nan() {
        return -1.0;
    }
    let (lo, hi) = range;
    if hi <= lo {
        return 0.0;
    }
    (((value - lo) / (hi - lo)).clamp(0.0, 1.0)) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_flat_fan_has_no_curvature() {
        // A regular hexagon fan in z = 0: the centre point meets six 60°
        // angles, so its deficit is 0 and, by symmetry, its mean is 0.
        let mut m = RawMesh::new("fan");
        m.add_vertex([0.0, 0.0, 0.0]);
        for k in 0..6 {
            let a = std::f64::consts::TAU * k as f64 / 6.0;
            m.add_vertex([a.cos() as f32, a.sin() as f32, 0.0]);
        }
        for k in 0..6u32 {
            m.add_face(&[0, 1 + k, 1 + (k + 1) % 6]);
        }
        let c = curvature(&m);
        assert!(c.gaussian[0].abs() < 1e-9, "gaussian {}", c.gaussian[0]);
        assert!(c.mean[0].abs() < 1e-9, "mean {}", c.mean[0]);
    }

    #[test]
    fn an_octahedron_meets_gauss_bonnet() {
        // A unit octahedron is closed and sphere-like: the angle deficits sum
        // to 4π, and by symmetry each of the 6 points carries 2π/6 = 2π/3.
        let mut m = RawMesh::new("octa");
        for p in [
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
        ] {
            m.add_vertex(p);
        }
        for f in [
            [0, 2, 4],
            [2, 1, 4],
            [1, 3, 4],
            [3, 0, 4],
            [2, 0, 5],
            [1, 2, 5],
            [3, 1, 5],
            [0, 3, 5],
        ] {
            m.add_face(&f);
        }
        let c = curvature(&m);
        let total: f64 = c.gaussian.iter().sum();
        assert!(
            (total - 4.0 * PI).abs() < 1e-9,
            "total deficit {total}, want {}",
            4.0 * PI
        );
        for (v, g) in c.gaussian.iter().enumerate() {
            assert!((g - 2.0 * PI / 3.0).abs() < 1e-9, "vertex {v}: {g}");
        }
    }

    #[test]
    fn the_shade_runs_blue_low_to_red_high() {
        assert_eq!(shade(0.0, (0.0, 2.0)), 0.0);
        assert_eq!(shade(1.0, (0.0, 2.0)), 0.5);
        assert_eq!(shade(2.0, (0.0, 2.0)), 1.0);
        assert_eq!(shade(f64::NAN, (0.0, 2.0)), -1.0);
    }
}
