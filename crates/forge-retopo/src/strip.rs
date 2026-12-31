//! MeshForge — Strip from Stroke (M16) | v1.0.0 | Thursday 31 December 2026

use crate::draw::{Draw, Hit, Reference};
use forge_field::guides::transport;
use forge_geom::{DVec3, bvh::TriangleBvh, predicates::crossing_pairs};
use forge_mesh::{promotion, raw::RawMesh};

const FOLD: &str = "Strip folds back · Reduce width or smooth the stroke";
const MISS: &str = "Strip leaves the active surface · Reduce width or spacing";

/// Resample by arc length, including both endpoints. The requested spacing
/// is a target so the last quad does not become a thin sliver.
fn stations(path: &[DVec3], spacing: f64, limit: usize) -> Result<Vec<DVec3>, &'static str> {
    let length = path.windows(2).map(|p| p[0].distance(p[1])).sum::<f64>();
    if !length.is_finite() || length < 0.001 {
        return Err("Draw a longer stroke");
    }
    let count = (length / spacing).round().max(1.) as usize;
    if count > limit {
        return Err("Too many quads · Increase spacing");
    }
    let mut samples = vec![path[0]];
    let mut start = 0.;
    for w in path.windows(2) {
        let len = w[0].distance(w[1]);
        if len == 0. {
            continue;
        }
        while samples.len() < count {
            let d = length * samples.len() as f64 / count as f64;
            if d > start + len {
                break;
            }
            samples.push(w[0].lerp(w[1], ((d - start) / len).clamp(0., 1.)));
        }
        start += len;
    }
    samples.push(path[path.len() - 1]);
    Ok(samples)
}

/// Build one continuous row per stroke. Only visible triangles of the
/// active object may receive a projection. All distances are in mm.
pub fn build(
    reference: &Reference<'_>,
    paths: &[Vec<DVec3>],
    width: f64,
    spacing: f64,
    allowed: impl Fn(usize) -> bool,
) -> Result<RawMesh, &'static str> {
    if paths.is_empty()
        || !width.is_finite()
        || !spacing.is_finite()
        || width < 0.001
        || spacing < 0.001
    {
        return Err("Provide a stroke, width and spacing");
    }
    let mut drawing = Draw::default();
    for path in paths {
        let points = stations(path, spacing, 4096 - drawing.quad_count())?;
        let centres = points
            .iter()
            .map(|&p| {
                reference
                    .snap_on(p, &allowed)
                    .filter(|h| h.point.distance(p) <= spacing * 0.5)
                    .ok_or(MISS)
            })
            .collect::<Result<Vec<Hit>, _>>()?;
        let mut previous: Option<[DVec3; 2]> = None;
        for (i, hit) in centres.iter().enumerate() {
            let normal = hit.normal;
            let a = centres[i.saturating_sub(1)].point;
            let b = centres[(i + 1).min(centres.len() - 1)].point;
            let mut side = normal.cross(b - a).try_normalize().ok_or(FOLD)?;
            if let Some([left, right]) = previous {
                let last = centres[i - 1];
                if normal.dot(last.normal) <= 0. {
                    return Err(MISS);
                }
                let carried = transport((right - left).normalize(), last.normal, normal);
                if carried.dot(side) <= 0. {
                    return Err(FOLD);
                }
                side = (side + carried * 0.25).normalize();
            }
            let corner = |sign: f64| {
                let p = hit.point + side * (sign * width * 0.5);
                reference
                    .snap_on(p, &allowed)
                    .filter(|q| q.normal.dot(normal) > 0. && q.point.distance(p) < width * 0.25)
                    .map(|q| q.point)
                    .ok_or(MISS)
            };
            let row = [corner(-1.)?, corner(1.)?];
            if let Some([left, right]) = previous {
                let q = [left, row[0], row[1], right];
                let avg = centres[i - 1].normal + normal;
                for j in 0..4 {
                    if (q[(j + 1) % 4] - q[j])
                        .cross(q[(j + 3) % 4] - q[j])
                        .dot(avg)
                        <= 0.
                    {
                        return Err(FOLD);
                    }
                    drawing.place(q[j]);
                }
            }
            previous = Some(row);
        }
    }
    let mesh = drawing.build(reference);
    if !promotion::validate(&mesh).can_promote() {
        return Err(FOLD);
    }
    let triangles = mesh.triangles();
    let bvh = TriangleBvh::build(mesh.positions(), &triangles);
    let mut crosses = false;
    crossing_pairs(mesh.positions(), &triangles, &bvh, |_, _| crosses = true);
    if crosses {
        return Err("Strips intersect · Undo the last stroke or reduce width");
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn plane(path: Vec<DVec3>, width: f64, spacing: f64) -> Result<RawMesh, &'static str> {
        let p = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]];
        let tri = [0, 1, 2, 0, 2, 3];
        let tree = TriangleBvh::build(&p, &tri);
        build(
            &Reference::new(&tree, &p, &tri),
            &[path],
            width,
            spacing,
            |_| true,
        )
    }
    #[test]
    fn shared_rows_even_spacing_and_winding() {
        for reverse in [false, true] {
            let mut path = vec![1., 1., 1.3, 7., 9.]
                .into_iter()
                .map(|x| DVec3::new(x, 5., 0.))
                .collect::<Vec<_>>();
            if reverse {
                path.reverse();
            }
            let m = plane(path, 2., 2.).unwrap();
            assert_eq!((m.face_count(), m.vertex_count()), (4, 10));
            for f in 0..4 {
                let q = m.face(f);
                assert_eq!(q.len(), 4);
                let p = |i: usize| DVec3::from_array(m.positions()[q[i] as usize].map(f64::from));
                assert_eq!((p(1) - p(0)).cross(p(3) - p(0)), DVec3::Z * 4.);
                if f > 0 {
                    assert_eq!([q[0], q[3]], [m.face(f - 1)[1], m.face(f - 1)[2]]);
                }
            }
        }
    }
    #[test]
    fn rejects_fold_boundary_miss_and_excessive_counts() {
        let a = DVec3::new(1., 5., 0.);
        let b = DVec3::new(9., 5., 0.);
        for (p, w, s) in [
            (vec![a, a], 1., 1.),
            (vec![a, b, a], 1., 1.),
            (vec![a, b], 25., 2.),
            (vec![a, b], 1., 0.001),
            (vec![a, b], f64::NAN, 1.),
        ] {
            assert!(plane(p, w, s).is_err());
        }
    }
    #[test]
    fn curved_reference_and_hidden_triangles() {
        let mut p = Vec::new();
        let mut tri = Vec::new();
        let mut path = Vec::new();
        for i in 0..=12u32 {
            let (s, c) = (f64::from(i) * 0.1).sin_cos();
            let q = DVec3::new(10. * c, 10. * s, 0.);
            path.push(q);
            for z in [-2., 2.] {
                p.push((q + DVec3::Z * z).as_vec3().to_array());
            }
            if i > 0 {
                let j = 2 * i - 2;
                tri.extend([j, j + 2, j + 3, j, j + 3, j + 1]);
            }
        }
        let tree = TriangleBvh::build(&p, &tri);
        let r = Reference::new(&tree, &p, &tri);
        let paths = [path];
        let m = build(&r, &paths, 2., 1.5, |_| true).unwrap();
        assert_eq!(m.face_count(), 8);
        for v in m.positions() {
            let a = DVec3::from_array(v.map(f64::from));
            assert!(r.snap(a).unwrap().point.distance(a) < 1e-5);
        }
        assert!(build(&r, &paths, 2., 1.5, |t| t < 10).is_err());
    }
}
