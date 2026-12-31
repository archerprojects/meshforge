//! MeshForge — compare | v1.0.0 | Thursday 31 December 2026
//!
//! The deviation of one object from another (M08's Compare map): the signed
//! nearest-surface distance from every point of the active object to the
//! reference object's surface, drawn in the map colours. Free of UI.
//!
//! The distance is found through the reference's BVH; its sign is the side
//! of the reference the point lies on, read from the nearest triangle's
//! facing (positive outside, negative inside). Positive means the active
//! surface stands proud of the reference, negative that it sits within it.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::raw::RawMesh;

/// The active object's deviation from a reference object.
#[derive(Debug, Clone, Default)]
pub struct Compare {
    /// Signed nearest-surface distance at each active point, mm (NaN where
    /// no reading); positive outside the reference, negative within it.
    pub points: Vec<f64>,
    /// The farthest a point stands outside the reference, mm (≥ 0).
    pub max_out: f64,
    /// The farthest a point sits within the reference, mm (≤ 0).
    pub max_in: f64,
    /// The root-mean-square deviation, mm.
    pub rms: f64,
    /// The mean absolute deviation, mm — the average local fidelity.
    pub mean_abs: f64,
    /// The 95th centile of the deviation magnitudes, mm: the bulk local
    /// fidelity, robust to a few spikes (M09 acceptance — how well local
    /// detail is retained, not just the single worst point).
    pub p95: f64,
    /// The 99th centile of the deviation magnitudes, mm: the near-worst local
    /// fidelity.
    pub p99: f64,
    /// The active point of greatest deviation, mm — where the two surfaces
    /// agree least; `[0.0; 3]` where there is no reading.
    pub worst_at: [f64; 3],
    /// Half the span for a symmetric shade: the 98th centile of the
    /// magnitudes, so a few spikes do not flatten the map.
    pub span: f64,
}

/// The deviation of `active` from `reference`, a value at each active point.
pub fn compare(active: &RawMesh, reference: &RawMesh) -> Compare {
    let n = active.vertex_count();
    let mut out = Compare {
        points: vec![f64::NAN; n],
        ..Compare::default()
    };
    let rpts = reference.positions();
    let rtris = reference.triangles();
    let apts = active.positions();
    if rtris.is_empty() || n == 0 {
        return out;
    }
    let bvh = TriangleBvh::build(rpts, &rtris);
    let rvert = |t: usize, j: usize| DVec3::from(rpts[rtris[t * 3 + j] as usize].map(f64::from));
    out.points = crate::thickness::parallel(n, |v| {
        let p = DVec3::from(apts[v].map(f64::from));
        match bvh.nearest(rpts, &rtris, p, f64::INFINITY) {
            Some(h) => {
                let t = h.triangle as usize;
                let normal = (rvert(t, 1) - rvert(t, 0)).cross(rvert(t, 2) - rvert(t, 0));
                let sign = if normal.dot(p - h.point) < 0.0 {
                    -1.0
                } else {
                    1.0
                };
                h.distance * sign
            }
            None => f64::NAN,
        }
    });

    let finite: Vec<f64> = out
        .points
        .iter()
        .copied()
        .filter(|d| d.is_finite())
        .collect();
    if !finite.is_empty() {
        out.max_out = finite.iter().copied().fold(0.0, f64::max);
        out.max_in = finite.iter().copied().fold(0.0, f64::min);
        out.rms = (finite.iter().map(|d| d * d).sum::<f64>() / finite.len() as f64).sqrt();
        out.mean_abs = finite.iter().map(|d| d.abs()).sum::<f64>() / finite.len() as f64;
        let mut mags: Vec<f64> = finite.iter().map(|d| d.abs()).collect();
        mags.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let centile = |q: f64| mags[((mags.len() - 1) as f64 * q).round() as usize];
        out.p95 = centile(0.95);
        out.p99 = centile(0.99);
        out.span = centile(0.98).max(1e-9);
        // The active point whose deviation magnitude is greatest: the worst
        // spot of local disagreement, for the harness and the map to point to.
        let mut worst = (-1.0, 0usize);
        for (v, d) in out.points.iter().enumerate() {
            if d.is_finite() && d.abs() > worst.0 {
                worst = (d.abs(), v);
            }
        }
        out.worst_at = apts[worst.1].map(f64::from);
    }
    out
}

/// A signed distance in the map colours: a diverging ramp, red 1 at +`span`
/// (outside), blue 0 at −`span` (inside), the middle at 0; NaN gives −1.
pub fn shade(signed: f64, span: f64) -> f32 {
    if signed.is_nan() {
        return -1.0;
    }
    if span <= 0.0 {
        return 0.5;
    }
    (0.5 + 0.5 * signed / span).clamp(0.0, 1.0) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn a_mesh_matches_itself() {
        let mut m = RawMesh::new("a");
        add_box(&mut m, [-10.0, -10.0, -10.0], [10.0, 10.0, 10.0]);
        let c = compare(&m, &m);
        for (v, d) in c.points.iter().enumerate() {
            assert!(d.abs() < 1e-6, "point {v}: {d}");
        }
        assert!(c.rms < 1e-6 && c.max_out < 1e-6);
        assert!(c.mean_abs < 1e-6 && c.p95 < 1e-6 && c.p99 < 1e-6);
    }

    #[test]
    fn a_larger_shell_reads_the_gap_outside() {
        // A box 1 mm larger each way, concentric: every corner stands √3 mm
        // proud of the reference's nearest corner, all positive (outside).
        let mut act = RawMesh::new("big");
        add_box(&mut act, [-11.0, -11.0, -11.0], [11.0, 11.0, 11.0]);
        let mut re = RawMesh::new("ref");
        add_box(&mut re, [-10.0, -10.0, -10.0], [10.0, 10.0, 10.0]);
        let c = compare(&act, &re);
        let root3 = 3.0_f64.sqrt();
        for (v, d) in c.points.iter().enumerate() {
            assert!((d - root3).abs() < 1e-6, "point {v}: {d}");
        }
        assert_eq!(c.max_in, 0.0, "nothing sits inside, so In is 0");
        assert!((c.max_out - root3).abs() < 1e-6);
        // Every corner deviates by √3, so the whole distribution sits there.
        assert!((c.mean_abs - root3).abs() < 1e-6, "mean_abs {}", c.mean_abs);
        assert!((c.p95 - root3).abs() < 1e-6 && (c.p99 - root3).abs() < 1e-6);
        // The worst point is one of the active box's ±11 corners.
        assert!(
            c.worst_at.iter().all(|&x| (x.abs() - 11.0).abs() < 1e-6),
            "worst at a corner: {:?}",
            c.worst_at
        );
    }

    #[test]
    fn the_shade_diverges_about_zero() {
        assert_eq!(shade(2.0, 2.0), 1.0);
        assert_eq!(shade(-2.0, 2.0), 0.0);
        assert_eq!(shade(0.0, 2.0), 0.5);
        assert_eq!(shade(f64::NAN, 2.0), -1.0);
    }
}
