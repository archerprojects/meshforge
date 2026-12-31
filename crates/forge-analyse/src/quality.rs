//! MeshForge — triangle quality | v1.0.0 | Thursday 31 December 2026
//!
//! The shape quality of a mesh's triangles (M08's triangle-quality map): a
//! scalar at every face and point, drawn in the map colours. Free of UI.
//!
//! The measure is the **mean ratio**, q = 4√3·A / (a² + b² + c²), for a
//! triangle of area A and sides a, b, c: 1 for an equilateral, falling to 0
//! as it degenerates to a sliver or a needle. A face takes the least quality
//! of the triangles it is cut into; a point the least of the faces it is on,
//! so one bad triangle shows wherever it touches.

use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;

/// Four times the square root of three: the numerator's constant.
const FOUR_ROOT3: f64 = 6.928_203_230_275_509;

/// A mesh's triangle quality, in 0..=1 (NaN where none).
#[derive(Debug, Clone, Default)]
pub struct Quality {
    /// Each live face's quality: the least of its triangles'.
    pub faces: Vec<f64>,
    /// Each point's quality: the least of the faces it is on.
    pub points: Vec<f64>,
    /// The worst and best face quality.
    pub range: (f64, f64),
    /// The area-weighted mean quality over the surface.
    pub mean: f64,
}

fn pos(mesh: &RawMesh, v: u32) -> DVec3 {
    DVec3::from(mesh.positions()[v as usize].map(f64::from))
}

/// One triangle's mean-ratio quality, 0..=1 (0 if degenerate).
fn mean_ratio(a: DVec3, b: DVec3, c: DVec3) -> f64 {
    let twice = (b - a).cross(c - a).length();
    let sides = (b - a).length_squared() + (c - b).length_squared() + (a - c).length_squared();
    if sides <= 1e-18 {
        0.0
    } else {
        (FOUR_ROOT3 * (twice / 2.0) / sides).clamp(0.0, 1.0)
    }
}

/// The triangle quality of `mesh`.
pub fn quality(mesh: &RawMesh) -> Quality {
    let tris = mesh.triangles();
    let tri_face = forge_mesh::selection::triangle_faces(mesh);
    let mut out = Quality {
        faces: vec![f64::NAN; mesh.face_count()],
        points: vec![f64::NAN; mesh.vertex_count()],
        ..Quality::default()
    };
    let (mut total, mut area_sum) = (0.0, 0.0);
    let (triangles, _) = tris.as_chunks::<3>();
    for (t, corner) in triangles.iter().enumerate() {
        let (a, b, c) = (
            pos(mesh, corner[0]),
            pos(mesh, corner[1]),
            pos(mesh, corner[2]),
        );
        let q = mean_ratio(a, b, c);
        let least = |slot: &mut f64, q: f64| *slot = if slot.is_nan() { q } else { slot.min(q) };
        let f = tri_face[t] as usize;
        least(&mut out.faces[f], q);
        for &v in corner {
            least(&mut out.points[v as usize], q);
        }
        let area = (b - a).cross(c - a).length() / 2.0;
        total += q * area;
        area_sum += area;
    }
    let (mut lo, mut hi) = (f64::INFINITY, 0.0f64);
    for q in out.faces.iter().filter(|q| !q.is_nan()) {
        lo = lo.min(*q);
        hi = hi.max(*q);
    }
    out.range = if lo.is_finite() { (lo, hi) } else { (0.0, 0.0) };
    out.mean = if area_sum > 0.0 {
        total / area_sum
    } else {
        0.0
    };
    out
}

/// A quality in the map colours: red 1 at the worst (q = 0), blue 0 at the
/// best (q = 1); NaN gives −1 (black, unshaded).
pub fn shade(q: f64) -> f32 {
    if q.is_nan() {
        -1.0
    } else {
        (1.0 - q).clamp(0.0, 1.0) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_equilateral_triangle_is_perfect() {
        let mut m = RawMesh::new("tri");
        m.add_vertex([0.0, 0.0, 0.0]);
        m.add_vertex([1.0, 0.0, 0.0]);
        m.add_vertex([0.5, 0.866_025_4, 0.0]);
        m.add_face(&[0, 1, 2]);
        let q = quality(&m);
        assert!((q.faces[0] - 1.0).abs() < 1e-6, "quality {}", q.faces[0]);
        assert!((q.mean - 1.0).abs() < 1e-6);
    }

    #[test]
    fn a_sliver_is_poor() {
        // A long thin triangle: quality near 0.
        let mut m = RawMesh::new("sliver");
        m.add_vertex([0.0, 0.0, 0.0]);
        m.add_vertex([10.0, 0.0, 0.0]);
        m.add_vertex([5.0, 0.02, 0.0]);
        m.add_face(&[0, 1, 2]);
        let q = quality(&m);
        assert!(q.faces[0] < 0.05, "quality {}", q.faces[0]);
    }

    #[test]
    fn the_shade_runs_red_at_the_worst() {
        assert_eq!(shade(1.0), 0.0);
        assert_eq!(shade(0.0), 1.0);
        assert_eq!(shade(0.25), 0.75);
        assert_eq!(shade(f64::NAN), -1.0);
    }
}
