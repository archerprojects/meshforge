//! MeshForge — Contours (M16) | v1.0.0 | Thursday 31 December 2026
use crate::draw::Reference;
use forge_geom::{DVec3, bvh::TriangleBvh, predicates::crossing_pairs};
use forge_mesh::{promotion, raw::RawMesh};
use std::collections::HashMap;

const OPEN: &str = "No closed contour here · Try a different cut";
const FOLD: &str = "Contours overlap or twist · Undo and draw the next loop closer";
const MISS: &str = "Contour left the active surface";
/// Interactive limit for vertices around one contour.
pub const MAX_POINTS: usize = 128;
/// Maximum number of successive contours in one preview.
pub const MAX_LOOPS: usize = 64;

/// Follow just the connected section under the pen. Never join an open
/// chain across a hole, or switch to a different outline of the same cut.
pub fn trace(segments: &[[DVec3; 2]], anchor: DVec3) -> Result<Vec<DVec3>, &'static str> {
    let key = |p: DVec3| p.to_array().map(|v| if v == 0. { 0 } else { v.to_bits() });
    let mut links = HashMap::new();
    let mut distance = f64::INFINITY;
    let mut first = None;
    for &[a, b] in segments {
        if a == b {
            continue;
        }
        links.entry(key(a)).or_insert_with(Vec::new).push(b);
        links.entry(key(b)).or_insert_with(Vec::new).push(a);
        let d = b - a;
        let q = a + d * ((anchor - a).dot(d) / d.length_squared()).clamp(0., 1.);
        let gap = q.distance_squared(anchor);
        if gap < distance {
            first = Some((a, b, q));
            distance = gap;
        }
    }
    let (a, b, q) = first.ok_or(OPEN)?;
    // A tangent touch can produce no segment at the hit. Do not fall
    // back to an unrelated contour elsewhere on the section plane.
    if distance.sqrt() > 1e-7 * anchor.abs().max_element().max(a.distance(b)).max(1.) {
        return Err(OPEN);
    }
    let mut ring = vec![q];
    let (mut prev, mut cur) = (a, b);
    loop {
        let adjacent = links.remove(&key(cur)).ok_or(OPEN)?;
        let [x, y] = adjacent.as_slice() else {
            return Err(OPEN);
        };
        if cur != q {
            ring.push(cur);
        }
        if cur == a {
            break;
        }
        let next = if *x == prev { *y } else { *x };
        prev = cur;
        cur = next;
    }
    if ring.len() < 3 {
        return Err(OPEN);
    }
    Ok(ring)
}

/// Equal arc length samples, including the closing edge exactly once.
pub fn sample(
    reference: &Reference,
    ring: &[DVec3],
    count: usize,
    allowed: &impl Fn(usize) -> bool,
) -> Result<Vec<DVec3>, &'static str> {
    if !(3..=MAX_POINTS).contains(&count) || ring.len() < 3 {
        return Err(OPEN);
    }
    let edges = ring
        .iter()
        .copied()
        .zip(ring.iter().copied().cycle().skip(1));
    let length = edges.clone().map(|(a, b)| a.distance(b)).sum::<f64>();
    if !length.is_finite() || length <= 0. {
        return Err(OPEN);
    }
    let step = length / count as f64;
    let mut samples = Vec::with_capacity(count);
    let mut start = 0.;
    for (a, b) in edges {
        let span = a.distance(b);
        if span == 0. {
            continue;
        }
        while samples.len() < count {
            let offset = step * samples.len() as f64 - start;
            if offset >= span {
                break;
            }
            let p = a.lerp(b, (offset / span).max(0.));
            let hit = reference.snap_on(p, allowed).ok_or(MISS)?;
            if p.distance(hit.point) > step * 0.01 {
                return Err(MISS);
            }
            samples.push(hit.point);
        }
        start += span;
    }
    if samples.len() != count {
        return Err(OPEN);
    }
    Ok(samples)
}

/// Match both directions and every cyclic offset to avoid a spiral seam
/// when the camera moves or the next stroke runs in reverse.
fn align(prev: &[DVec3], row: &mut [DVec3]) {
    let n = row.len();
    let mut best = (f64::INFINITY, false, 0);
    for reverse in [false, true] {
        for shift in 0..n {
            let cost = prev
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let j = (i + shift) % n;
                    p.distance_squared(row[if reverse { n - 1 - j } else { j }])
                })
                .sum::<f64>();
            if cost < best.0 {
                best = (cost, reverse, shift);
            }
        }
    }
    if best.1 {
        row.reverse();
    }
    row.rotate_left(best.2);
}

/// Produce an uncapped band. A single closed loop is preview-only.
pub fn build(
    reference: &Reference,
    rings: &[Vec<DVec3>],
    count: usize,
    allowed: impl Fn(usize) -> bool,
) -> Result<RawMesh, &'static str> {
    if !(2..=MAX_LOOPS).contains(&rings.len()) {
        return Err("Draw two or more contours");
    }
    let mut mesh = RawMesh::new("Retopo Contours");
    let mut prev = Vec::new();
    let mut reverse = None;
    for ring in rings {
        let mut row = sample(reference, ring, count, &allowed)?;
        if !prev.is_empty() {
            align(&prev, &mut row);
        }
        let base = mesh.vertex_count();
        for p in &mut row {
            let v = p.as_vec3();
            *p = v.as_dvec3();
            mesh.add_vertex(v.to_array());
        }
        if base > 0 {
            for i in 0..count {
                let j = (i + 1) % count;
                let p = [prev[i], prev[j], row[j], row[i]];
                let center = p.iter().sum::<DVec3>() * 0.25;
                let hit = reference.snap_on(center, &allowed).ok_or(MISS)?;
                let flip = (p[2] - p[0]).cross(p[3] - p[1]).dot(hit.normal) < 0.;
                if *reverse.get_or_insert(flip) != flip {
                    return Err(FOLD);
                }
                let normal = if flip { -hit.normal } else { hit.normal };
                for k in 0..4 {
                    let a = p[(k + 1) % 4] - p[k];
                    let b = p[(k + 3) % 4] - p[k];
                    if a.cross(b).dot(normal) <= 1e-6 * a.length() * b.length() {
                        return Err(FOLD);
                    }
                }
                let mut face =
                    [base - count + i, base - count + j, base + j, base + i].map(|v| v as u32);
                if flip {
                    face.swap(1, 3);
                }
                mesh.add_face(&face);
            }
        }
        prev = row;
    }
    let report = promotion::validate(&mesh);
    if !report.can_promote()
        || report.boundary_edges != 2 * count
        || mesh.coincident_groups().1 != mesh.vertex_count()
    {
        return Err(FOLD);
    }
    let t = mesh.triangles();
    let tree = TriangleBvh::build(mesh.positions(), &t);
    let mut crosses = false;
    crossing_pairs(mesh.positions(), &t, &tree, |_, _| crosses = true);
    if crosses {
        return Err(FOLD);
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ring(x: f64, z: f64) -> Vec<DVec3> {
        (0..32)
            .map(|i| {
                let (s, c) = (std::f64::consts::TAU * i as f64 / 32.).sin_cos();
                DVec3::new(x + c, s, z)
            })
            .collect()
    }
    fn edges(r: &[DVec3]) -> Vec<[DVec3; 2]> {
        (0..r.len()).map(|i| [r[i], r[(i + 1) % r.len()]]).collect()
    }

    #[test]
    fn traces_only_the_touched_loop_and_rejects_open_or_branched_cuts() {
        let r = ring(0., 0.);
        let mut lines = edges(&ring(3., 0.));
        lines.extend(edges(&r));
        lines.reverse();
        lines[4].reverse();
        assert!(trace(&lines, DVec3::ZERO).is_err());
        let result = trace(&lines, r[0]).unwrap();
        assert_eq!(result.len(), 32);
        assert!(result.iter().all(|p| p.x <= 1.));
        assert!(trace(&lines[1..], r[4]).is_err());
        lines.push([r[3], r[8]]);
        assert!(trace(&lines, r[4]).is_err());
    }

    #[test]
    fn three_rings_make_two_uncapped_bands_with_outward_faces() {
        let mut m = RawMesh::new("Tube");
        for z in [0., 4.] {
            for p in ring(0., z) {
                m.add_vertex(p.as_vec3().to_array());
            }
        }
        for i in 0..32 {
            let j = (i + 1) % 32;
            m.add_face(&[i, j, j + 32, i + 32]);
        }
        let tris = m.triangles();
        let bvh = TriangleBvh::build(m.positions(), &tris);
        let reference = Reference::new(&bvh, m.positions(), &tris);
        let mut rows = [ring(0., 1.), ring(0., 2.), ring(0., 3.)];
        rows[1].reverse();
        rows[2].rotate_left(8);
        for count in [3, 8, 16, 31, 128] {
            let out = build(&reference, &rows, count, |_| true).unwrap();
            assert_eq!(
                (out.vertex_count(), out.face_count()),
                (3 * count, 2 * count)
            );
            assert_eq!(promotion::validate(&out).boundary_edges, 2 * count);
            for &v in out.positions() {
                let p = DVec3::from_array(v.map(f64::from));
                assert!(reference.snap(p).unwrap().point.distance(p) < 1e-6);
            }
            for f in 0..out.face_count() {
                let q = out.face(f);
                assert_eq!(q.len(), 4);
                let p = |i: usize| DVec3::from_array(out.positions()[q[i] as usize].map(f64::from));
                assert!((p(1) - p(0)).cross(p(3) - p(0)).dot(p(0)) > 0.);
            }
        }
        assert!(build(&reference, &rows, 16, |_| false).is_err());
        assert!(build(&reference, &rows[..1], 16, |_| true).is_err());
        rows.swap(1, 2);
        assert!(build(&reference, &rows, 16, |_| true).is_err());
    }
}
