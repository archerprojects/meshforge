//! MeshForge — Section | v1.0.0 | Thursday 31 December 2026
//!
//! The cross-section of a mesh at a plane (M08, production notes §4.8): the
//! outline where the plane meets the surface, with its enclosed area and its
//! perimeter. Free of UI.
//!
//! Each triangle the plane crosses contributes one segment of the outline,
//! between the two points where its edges meet the plane. The perimeter is the
//! total of those segment lengths. The area is the projected shoelace of the
//! closed outline, Σ ½ (s × e)·n over the directed segments — order-independent
//! for closed loops, and inner loops (holes), wound the other way, subtract.

use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;

/// A mesh's cross-section at a plane.
#[derive(Clone, Debug, Default)]
pub struct Section {
    /// The enclosed area, mm².
    pub area: f64,
    /// The outline's total length, mm.
    pub perimeter: f64,
    /// The outline segments (each a crossed triangle's piece), mm.
    pub segments: Vec<[DVec3; 2]>,
}

/// The cross-section of `mesh` at the plane through `point` with `normal`
/// (its direction only orients the area, which is returned unsigned).
pub fn section(mesh: &RawMesh, point: DVec3, normal: DVec3) -> Section {
    slice(mesh, point, normal, false)
}

/// Contours uses visible faces of the active object only. Half-open
/// intersections join exactly even on a cut through a row of vertices.
pub fn active_section(mesh: &RawMesh, point: DVec3, normal: DVec3) -> Section {
    slice(mesh, point, normal, true)
}

fn slice(mesh: &RawMesh, point: DVec3, normal: DVec3, active: bool) -> Section {
    let Some(n) = normal.try_normalize() else {
        return Section::default();
    };
    let p = mesh.positions();
    let at = |v: u32| {
        let q = p[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };

    let mut out = Section::default();
    let mut area2 = 0.0;
    for (f, t) in mesh.display_triangles() {
        if active && (!mesh.face_visible(f) || mesh.object_of(f) != mesh.active_object()) {
            continue;
        }
        let v = [at(t[0]), at(t[1]), at(t[2])];
        let d = [
            (v[0] - point).dot(n),
            (v[1] - point).dot(n),
            (v[2] - point).dot(n),
        ];
        // The crossing points, collected in the triangle's winding order so the
        // outline comes out consistently oriented across triangles.
        let mut pts: [DVec3; 2] = [DVec3::ZERO; 2];
        let mut k = 0usize;
        for i in 0..3 {
            let j = (i + 1) % 3;
            let (di, dj) = (d[i], d[j]);
            if active {
                if (di < 0.) != (dj < 0.) {
                    // Evaluate a shared edge from the same end in both triangles.
                    let (a, b) = if di < 0. { (i, j) } else { (j, i) };
                    pts[k] = if d[b] == 0. {
                        v[b]
                    } else {
                        v[a] + (v[b] - v[a]) * (d[a] / (d[a] - d[b]))
                    };
                    k += 1;
                }
            } else if (di > 0.0 && dj < 0.0) || (di < 0.0 && dj > 0.0) {
                if k < 2 {
                    pts[k] = v[i] + (v[j] - v[i]) * (di / (di - dj));
                }
                k += 1;
            }
        }
        if k == 2 && (!active || pts[0] != pts[1]) {
            let (s, e) = (pts[0], pts[1]);
            out.perimeter += (e - s).length();
            area2 += s.cross(e).dot(n);
            out.segments.push([s, e]);
        }
    }
    out.area = 0.5 * area2.abs();
    out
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
    fn contours_at_exact_vertex_row_ignore_hidden_and_other_objects() {
        let mut m = RawMesh::new("Two tubes");
        let other = m.insert_object(1, "Other".into());
        for x in [0., 10.] {
            let base = m.vertex_count() as u32;
            for z in [-1., 0., 1.] {
                for [dx, y] in [[0., 0.], [1., 0.], [1., 1.], [0., 1.]] {
                    m.add_vertex([x + dx, y, z]);
                }
            }
            for level in [base, base + 4] {
                for i in 0..4 {
                    let a = level + i;
                    let b = level + (i + 1) % 4;
                    m.add_face(&[a, b, b + 4, a + 4]);
                    m.set_object_of(m.face_count() - 1, if base == 0 { 0 } else { other });
                }
            }
        }
        m.set_active_object(0);
        for n in [DVec3::Z, -DVec3::Z] {
            let cut = active_section(&m, DVec3::ZERO, n);
            assert_eq!(cut.segments.len(), 4);
            assert_eq!(cut.perimeter, 4.);
            assert!(
                cut.segments
                    .iter()
                    .flatten()
                    .all(|p| p.z == 0. && p.x <= 1.)
            );
        }
        let mut h = forge_mesh::history::History::default();
        h.apply(
            &mut m,
            forge_mesh::history::Edit {
                toggled_hidden: vec![0],
                ..Default::default()
            },
        );
        let cut = active_section(&m, DVec3::ZERO, DVec3::Z);
        assert_eq!(cut.segments.len(), 3);
    }

    #[test]
    fn a_cube_sections_to_a_square() {
        // A 10 mm cube cut at z = 5: a 10 × 10 square — area 100, perimeter 40.
        let mut m = RawMesh::new("cube");
        add_box(&mut m, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let s = section(&m, DVec3::new(0.0, 0.0, 5.0), DVec3::Z);
        assert!(!s.segments.is_empty(), "a section exists");
        assert!((s.area - 100.0).abs() < 1e-6, "area {}", s.area);
        assert!(
            (s.perimeter - 40.0).abs() < 1e-6,
            "perimeter {}",
            s.perimeter
        );
    }

    #[test]
    fn a_plane_that_misses_is_empty() {
        let mut m = RawMesh::new("cube");
        add_box(&mut m, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let s = section(&m, DVec3::new(0.0, 0.0, 50.0), DVec3::Z);
        assert!(s.segments.is_empty());
        assert_eq!(s.area, 0.0);
    }
}
