//! MeshForge — Measure | v1.0.0 | Thursday 31 December 2026
//!
//! Selection measurements, free of UI (M08, production notes §4.8): the area
//! and perimeter of a set of faces. Point-to-point distance and wall thickness
//! at a point are driven from the canvas (the latter reuses
//! [`crate::thickness::thickness_at`]).

use std::collections::HashMap;

use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;

use crate::thickness::face_area;

/// The area (mm²) and perimeter (mm) of the live faces in `faces`: the area is
/// their total; the perimeter is the length of the selection's boundary — each
/// edge on exactly one of the faces. An edge shared by two of them, inside the
/// selection, cancels.
pub fn area_perimeter(mesh: &RawMesh, faces: &[u32]) -> (f64, f64) {
    let mut area = 0.0;
    let mut edges: HashMap<(u32, u32), u32> = HashMap::new();
    for &f in faces {
        let fi = f as usize;
        if !mesh.is_live(fi) {
            continue;
        }
        area += face_area(mesh, fi);
        let c = mesh.face(fi);
        for k in 0..c.len() {
            let (a, b) = (c[k], c[(k + 1) % c.len()]);
            *edges.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let at = |v: u32| {
        let q = mesh.positions()[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let perimeter = edges
        .iter()
        .filter(|&(_, &n)| n == 1)
        .map(|(&(a, b), _)| at(a).distance(at(b)))
        .sum();
    (area, perimeter)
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
    fn one_face_reads_its_area_and_perimeter() {
        // The z = 0 face of a 40 × 30 × 2 box: area 1200, perimeter 140.
        let mut m = RawMesh::new("plate");
        add_box(&mut m, [0.0, 0.0, 0.0], [40.0, 30.0, 2.0]);
        let (area, perim) = area_perimeter(&m, &[0]);
        assert!((area - 1200.0).abs() < 1e-6, "area {area}");
        assert!((perim - 140.0).abs() < 1e-6, "perimeter {perim}");
    }

    #[test]
    fn two_faces_drop_their_shared_edge() {
        // Two 10 × 10 faces of a cube sharing one edge: area 200; the shared
        // edge (length 10) is interior, so perimeter = 2·40 − 2·10 = 60.
        let mut m = RawMesh::new("cube");
        add_box(&mut m, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
        let (area, perim) = area_perimeter(&m, &[0, 2]);
        assert!((area - 200.0).abs() < 1e-6, "area {area}");
        assert!((perim - 60.0).abs() < 1e-6, "perimeter {perim}");
    }
}
