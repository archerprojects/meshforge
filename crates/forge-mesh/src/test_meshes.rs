//! MeshForge — generated test meshes | v1.0.0 | Thursday 31 December 2026
//!
//! Meshes generated in code, for the canvas and the automated tests until
//! imports arrive (production notes §4.1): a wavy surface of any size, for
//! scan-scale display, a box of quads, a box cracked round its middle, for
//! Zip, two boxes wound wrong, for Orient, a sphere with its top cut away,
//! for Faired fill, a box with one corner pushed out, for Make Planar
//! Faces, two boxes overlapping, for Resolve Self-Intersections, a block
//! with a thin flange, for Hollow, and an open curved sheet with a hole, for
//! Thicken Shell.

use crate::raw::RawMesh;

/// Side of the wavy surface, in millimetres.
const SURFACE_SIZE: f32 = 200.0;
/// Height of its waves, in millimetres.
const WAVE_HEIGHT: f32 = 8.0;
/// Length of its waves, in millimetres.
const WAVE_LENGTH: f32 = 50.0;

/// A square wavy surface of at least `triangles` triangles (two per grid
/// cell), centred on the origin, 200 mm across.
pub fn wavy_surface(triangles: usize) -> RawMesh {
    let cells = ((triangles.max(2) as f64 / 2.0).sqrt().ceil() as usize).max(1);
    let side = cells + 1;
    let mut m = RawMesh::with_capacity(
        format!("Wavy Surface ({} Triangles)", cells * cells * 2),
        side * side,
        cells * cells * 2,
        3,
    );
    let step = SURFACE_SIZE / cells as f32;
    let k = std::f32::consts::TAU / WAVE_LENGTH;
    for j in 0..side {
        for i in 0..side {
            let x = i as f32 * step - SURFACE_SIZE / 2.0;
            let y = j as f32 * step - SURFACE_SIZE / 2.0;
            let z = WAVE_HEIGHT * (k * x).sin() * (k * y).cos();
            m.add_vertex([x, y, z]);
        }
    }
    for j in 0..cells {
        for i in 0..cells {
            let a = (j * side + i) as u32;
            let b = a + 1;
            let c = a + side as u32 + 1;
            let d = a + side as u32;
            m.add_face(&[a, b, c]);
            m.add_face(&[a, c, d]);
        }
    }
    m
}

/// A closed box of six quads, `size` millimetres a side, standing on the
/// ground plane, faces turned outward.
pub fn quad_box(size: f32) -> RawMesh {
    let mut m = RawMesh::with_capacity("Quad Box", 8, 6, 4);
    let h = size / 2.0;
    for z in [0.0, size] {
        for (x, y) in [(-h, -h), (h, -h), (h, h), (-h, h)] {
            m.add_vertex([x, y, z]);
        }
    }
    for face in [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ] {
        m.add_face(&face);
    }
    m
}

/// A box `size` millimetres a side, standing on the ground plane, cracked
/// round its middle: a lower and an upper half, open where they meet, `gap`
/// millimetres apart. The lower rim has a point midway along each side, the
/// upper rim points a quarter and three quarters along, so every rim point
/// faces the middle of an edge across the crack (T-vertices). Faces turned
/// outward; the walls are triangles, the top and bottom quads.
pub fn cracked_box(size: f32, gap: f32) -> RawMesh {
    let mut m = RawMesh::new("Cracked Box");
    let h = size / 2.0;
    let corners = [[-h, -h], [h, -h], [h, h], [-h, h]];
    // A face from `points`, turned to face along `out`.
    let mut face = |points: Vec<[f32; 3]>, out: [f32; 3]| {
        let mut normal = [0.0f32; 3];
        for (k, p) in points.iter().enumerate() {
            let q = points[(k + 1) % points.len()];
            normal[0] += (p[1] - q[1]) * (p[2] + q[2]);
            normal[1] += (p[2] - q[2]) * (p[0] + q[0]);
            normal[2] += (p[0] - q[0]) * (p[1] + q[1]);
        }
        let mut points = points;
        if normal[0] * out[0] + normal[1] * out[1] + normal[2] * out[2] < 0.0 {
            points.reverse();
        }
        let v: Vec<u32> = points.into_iter().map(|p| m.add_vertex(p)).collect();
        m.add_face(&v);
    };
    let along = |a: [f32; 2], b: [f32; 2], t: f32, z: f32| {
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, z]
    };
    face(
        corners.iter().map(|c| [c[0], c[1], 0.0]).collect(),
        [0.0, 0.0, -1.0],
    );
    face(
        corners.iter().map(|c| [c[0], c[1], size]).collect(),
        [0.0, 0.0, 1.0],
    );
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        let out = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0, 0.0];
        // Lower wall: from the ground up to the rim at half height.
        let (a0, b0) = (along(a, b, 0.0, 0.0), along(a, b, 1.0, 0.0));
        let [ra, rm, rb] = [0.0, 0.5, 1.0].map(|t| along(a, b, t, h));
        for t in [[a0, b0, rm], [a0, rm, ra], [b0, rb, rm]] {
            face(t.to_vec(), out);
        }
        // Upper wall: from the rim, `gap` higher, up to the top.
        let (a1, b1) = (along(a, b, 0.0, size), along(a, b, 1.0, size));
        let [qa, q1, q3, qb] = [0.0, 0.25, 0.75, 1.0].map(|t| along(a, b, t, h + gap));
        for t in [[qa, q1, a1], [q1, b1, a1], [q1, q3, b1], [q3, qb, b1]] {
            face(t.to_vec(), out);
        }
    }
    m
}

/// Two boxes of quads, `size` millimetres a side, side by side: the first
/// with two of its faces wound the wrong way, the second inside out as a
/// whole. For Orient.
pub fn flipped_boxes(size: f32) -> RawMesh {
    let mut m = RawMesh::new("Flipped Boxes");
    let one = quad_box(size);
    for (shift, wrong) in [
        (-size, [true, false, true, false, false, false]),
        (size, [true; 6]),
    ] {
        let base = m.vertex_count() as u32;
        for p in one.positions() {
            m.add_vertex([p[0] + shift, p[1], p[2]]);
        }
        for (f, &turned) in wrong.iter().enumerate() {
            let mut c: Vec<u32> = one.face(f).iter().map(|&v| v + base).collect();
            if turned {
                c.reverse();
            }
            m.add_face(&c);
        }
    }
    m
}

/// A sphere `diameter` millimetres across, centred on the origin, of
/// triangles (24 bands of 48), with its top cut away: every face whose
/// middle is higher than half the radius. For Faired fill: the true
/// surface over the hole is known.
pub fn holed_sphere(diameter: f32) -> RawMesh {
    const BANDS: usize = 24;
    const SEGMENTS: usize = 48;
    let mut m = RawMesh::new("Holed Sphere");
    let r = diameter / 2.0;
    let top = m.add_vertex([0.0, 0.0, r]);
    let mut band = vec![vec![top; SEGMENTS]];
    for i in 1..BANDS {
        let theta = std::f32::consts::PI * i as f32 / BANDS as f32;
        band.push(
            (0..SEGMENTS)
                .map(|j| {
                    let phi = std::f32::consts::TAU * j as f32 / SEGMENTS as f32;
                    m.add_vertex([
                        r * theta.sin() * phi.cos(),
                        r * theta.sin() * phi.sin(),
                        r * theta.cos(),
                    ])
                })
                .collect(),
        );
    }
    let bottom = m.add_vertex([0.0, 0.0, -r]);
    band.push(vec![bottom; SEGMENTS]);
    let mut faces = Vec::new();
    for i in 0..BANDS {
        for j in 0..SEGMENTS {
            let k = (j + 1) % SEGMENTS;
            // Down, then round: wound outward.
            let (a, b, c, d) = (band[i][j], band[i + 1][j], band[i + 1][k], band[i][k]);
            if i > 0 {
                faces.push([a, b, d]);
            }
            if i + 1 < BANDS {
                faces.push([b, c, d]);
            }
        }
    }
    for f in faces {
        let z = |v: u32| m.positions()[v as usize][2];
        if (z(f[0]) + z(f[1]) + z(f[2])) / 3.0 <= r / 2.0 {
            m.add_face(&f);
        }
    }
    m
}

/// The box of quads, `size` millimetres a side, with one top corner pushed
/// out by `push` millimetres along each axis, so the three quads meeting
/// there bend. For Make Planar Faces.
pub fn bent_box(size: f32, push: f32) -> RawMesh {
    let mut m = quad_box(size);
    m.name = "Bent Box".into();
    let q = m.positions()[6].map(|c| c + push);
    m.set_position(6, q);
    m
}

/// An open sheet, 40 × 30 mm, curved up like a shallow saddle (up to 6 mm),
/// of 40 × 30 quads facing up, with a 5 × 5 mm hole near one corner: for
/// Thicken Shell.
pub fn curved_sheet() -> RawMesh {
    let (nx, ny) = (40u32, 30u32);
    let mut m = RawMesh::with_capacity("Curved Sheet", 41 * 31, 1200, 4);
    for j in 0..=ny {
        for i in 0..=nx {
            let (x, y) = (i as f32, j as f32);
            let (u, v) = (x / 40.0 - 0.5, y / 30.0 - 0.5);
            m.add_vertex([x, y, 12.0 * (u * u - 0.5 * v * v) + 3.0]);
        }
    }
    let at = |i: u32, j: u32| j * (nx + 1) + i;
    for j in 0..ny {
        for i in 0..nx {
            if (8..13).contains(&i) && (8..13).contains(&j) {
                continue;
            }
            m.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    m
}

/// A 20 mm block with a flange 3 mm thick running 20 mm out from its
/// foot, 20 mm deep, of quads: an L-shaped prism. Hollowed at a 2 mm wall,
/// the block hollows and the flange, thinner than two walls, stays solid.
pub fn flanged_block() -> RawMesh {
    // The L's outline in x and z, round from the origin (a normal of −y),
    // with points where the caps' quads meet.
    let outline: [(f32, f32); 8] = [
        (0.0, 0.0),
        (20.0, 0.0),
        (40.0, 0.0),
        (40.0, 3.0),
        (20.0, 3.0),
        (20.0, 20.0),
        (0.0, 20.0),
        (0.0, 3.0),
    ];
    let mut m = RawMesh::with_capacity("Flanged Block", 16, 16, 4);
    for y in [0.0, 20.0] {
        for (x, z) in outline {
            m.add_vertex([x, y, z]);
        }
    }
    // Caps: three quads each, the far one turned round.
    for q in [[0, 1, 4, 7], [1, 2, 3, 4], [7, 4, 5, 6]] {
        m.add_face(&q);
        m.add_face(&[q[3] + 8, q[2] + 8, q[1] + 8, q[0] + 8]);
    }
    // Sides round the outline, facing out.
    for i in 0..8u32 {
        let j = (i + 1) % 8;
        m.add_face(&[i, i + 8, j + 8, j]);
    }
    m
}

/// Two boxes of triangles, `size` millimetres a side, the second shifted
/// by half a side along every axis, in one mesh: they cross. Joined, they
/// make one solid of 1.875 times a box's volume. For Resolve
/// Self-Intersections.
pub fn overlapping_boxes(size: f32) -> RawMesh {
    let one = quad_box(size);
    let mut m = RawMesh::new("Overlapping Boxes");
    let half = size / 2.0;
    for shift in [[0.0; 3], [half; 3]] {
        let base = m.vertex_count() as u32;
        for p in one.positions() {
            m.add_vertex([p[0] + shift[0], p[1] + shift[1], p[2] + shift[2]]);
        }
        for f in 0..one.face_count() {
            let c: Vec<u32> = one.face(f).iter().map(|&v| v + base).collect();
            m.add_face(&[c[0], c[1], c[2]]);
            m.add_face(&[c[0], c[2], c[3]]);
        }
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_surface_reaches_the_triangle_count() {
        let m = wavy_surface(1000);
        assert!(m.face_count() >= 1000);
        assert!(m.face_count() < 1200);
        assert_eq!(m.triangle_count(), m.face_count());
        let (lo, hi) = m.bounds().unwrap();
        assert_eq!((lo[0], hi[0]), (-100.0, 100.0));
        assert!(hi[2] <= WAVE_HEIGHT && lo[2] >= -WAVE_HEIGHT);
    }

    #[test]
    fn the_box_is_six_quads_facing_out() {
        let m = quad_box(20.0);
        assert_eq!((m.vertex_count(), m.face_count()), (8, 6));
        assert_eq!(m.triangle_count(), 12);
        // Each face's normal points away from the box's centre.
        let c = [0.0f32, 0.0, 10.0];
        let p = m.positions();
        for f in 0..6 {
            let v = m.face(f);
            let (a, b, d) = (p[v[0] as usize], p[v[1] as usize], p[v[3] as usize]);
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let w = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
            let n = [
                u[1] * w[2] - u[2] * w[1],
                u[2] * w[0] - u[0] * w[2],
                u[0] * w[1] - u[1] * w[0],
            ];
            let out = [a[0] - c[0], a[1] - c[1], a[2] - c[2]];
            assert!(
                n[0] * out[0] + n[1] * out[1] + n[2] * out[2] > 0.0,
                "face {f}"
            );
        }
    }

    #[test]
    fn the_flanged_block_is_closed_and_faces_out() {
        let m = flanged_block();
        let mut edges = std::collections::HashMap::new();
        let mut volume = 0.0f64;
        for f in 0..m.face_count() {
            let c = m.face(f);
            for i in 0..c.len() {
                let (a, b) = (c[i], c[(i + 1) % c.len()]);
                *edges.entry((a.min(b), a.max(b))).or_insert(0i32) += if a < b { 1 } else { -1 };
            }
            let p = |v: u32| m.positions()[v as usize].map(f64::from);
            for i in 1..c.len() - 1 {
                let (a, b, d) = (p(c[0]), p(c[i]), p(c[i + 1]));
                volume += (a[0] * (b[1] * d[2] - b[2] * d[1]) - a[1] * (b[0] * d[2] - b[2] * d[0])
                    + a[2] * (b[0] * d[1] - b[1] * d[0]))
                    / 6.0;
            }
        }
        assert!(edges.values().all(|&n| n == 0), "every edge once each way");
        // 20 × 20 × 20 plus 20 × 3 × 20.
        assert!((volume - 9200.0).abs() < 1e-6, "{volume}");
    }
}
