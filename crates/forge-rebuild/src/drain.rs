//! MeshForge — drain holes | v1.0.0 | Thursday 31 December 2026
//!
//! Drain holes for Hollow (SD-MF-005; Overwatch, Monday 23 November 2026).
//! A hole runs from a point on the outer surface along the way in (the
//! surface's inward normal there) to the cavity behind the wall. This module
//! works out each hole's cylinder; the caller cuts it out of the hollowed
//! mesh with Resolve Self-Intersections (`forge_repair::resolve`), which
//! keeps only the outer skin of the solid: the cylinder is made inside out,
//! so inside it there is no solid, and what is left is the wall round a
//! tube. The cut belongs to the caller as this crate depends only on
//! `forge-geom` and `forge-mesh`.
//!
//! **The rules** (both apps follow them; SketchSmith's Drain Hole tool,
//! SD-SS-003):
//! * a hole is at least the Minimum Drain Hole across (typed in
//!   Preferences, 2.5 mm to start: Formlabs' Form 3 design specification);
//! * a hole must reach a cavity: the first surface its axis meets behind
//!   the outer surface is a cavity's wall, else it is refused.
//!
//! **Proposed holes** ([`propose`]): for a print direction (the way down as
//! the part prints), two holes on each cavity (Overwatch): one at the
//! cavity's lowest point to drain, one at its highest to vent. Each goes
//! through the wall where it is thinnest there: from the nearest point of
//! the outer surface to the cavity's point.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection::triangle_faces;

/// Sides round a hole's cylinder.
pub const SEGMENTS: usize = 32;

/// A drain hole: a point on the outer surface and the way in, mm.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hole {
    /// Where it starts, on the outer surface.
    pub at: [f64; 3],
    /// The way in (unit).
    pub inward: [f64; 3],
}

/// A hole's cylinder: from `start` (outside the part) through `middle`
/// (halfway through the wall) to `end` (inside the cavity), `radius`
/// across. The ring at the middle keeps some of the cylinder's own points
/// in what the cut keeps, as Resolve asks of every piece.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    /// The end outside the part.
    pub start: DVec3,
    /// Halfway through the wall.
    pub middle: DVec3,
    /// The end inside the cavity.
    pub end: DVec3,
    /// Its radius, mm.
    pub radius: f64,
}

/// Why a hole cannot be cut.
pub const TOO_SMALL: &str = "Drain Hole Smaller Than The Minimum";
/// Why a hole cannot be cut.
pub const NO_CAVITY: &str = "Drain Hole Does Not Reach A Cavity";

/// The hollowed mesh's triangles, which face each is, and their BVH.
pub struct Surface {
    triangles: Vec<u32>,
    faces: Vec<u32>,
    bvh: TriangleBvh,
}

impl Surface {
    /// Builds it for `mesh`.
    pub fn new(mesh: &RawMesh) -> Self {
        let triangles = mesh.triangles();
        let bvh = TriangleBvh::build(mesh.positions(), &triangles);
        Self {
            faces: triangle_faces(mesh),
            triangles,
            bvh,
        }
    }

    /// The hits along a ray, nearest first: distance and face.
    fn hits(&self, mesh: &RawMesh, origin: DVec3, dir: DVec3) -> Vec<(f64, u32)> {
        let mut out: Vec<(f64, u32)> = self
            .bvh
            .ray_hits(mesh.positions(), &self.triangles, origin, dir)
            .into_iter()
            .map(|(d, t)| (d, self.faces[t as usize]))
            .collect();
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    }
}

/// The cylinder for `hole` in `mesh`, hollowed, whose cavity walls are the
/// faces from `inner_from` on; `diameter` across, refused under `minimum`
/// or when it reaches no cavity.
pub fn cylinder(
    mesh: &RawMesh,
    surface: &Surface,
    inner_from: usize,
    hole: &Hole,
    diameter: f64,
    minimum: f64,
) -> Result<Cylinder, &'static str> {
    if !(diameter >= minimum && diameter > 0.0) {
        return Err(TOO_SMALL);
    }
    let r = diameter / 2.0;
    let (at, dir) = (DVec3::from(hole.at), DVec3::from(hole.inward));
    let Some(dir) = dir.try_normalize() else {
        return Err(NO_CAVITY);
    };
    let eps = 1e-3;
    // Along the way in: the outer surface itself, then the cavity's wall.
    let ahead: Vec<(f64, u32)> = surface
        .hits(mesh, at - dir * eps, dir)
        .into_iter()
        .filter(|&(d, _)| d > 2.0 * eps)
        .collect();
    let Some(&(wall, face)) = ahead.first() else {
        return Err(NO_CAVITY);
    };
    if (face as usize) < inner_from {
        return Err(NO_CAVITY);
    }
    let q = at - dir * eps + dir * wall;
    // Into the cavity no further than halfway across it.
    let across = ahead.get(1).map_or(r, |&(d, _)| d - wall);
    let end = q + dir * r.min(across / 2.0);
    // Out from the surface no further than halfway to anything behind.
    let behind = surface
        .hits(mesh, at + dir * eps, -dir)
        .into_iter()
        .find(|&(d, _)| d > 2.0 * eps)
        .map_or(r, |(d, _)| d);
    let start = at - dir * r.min(behind / 2.0);
    Ok(Cylinder {
        start,
        middle: (at + q) / 2.0,
        end,
        radius: r,
    })
}

/// `c` as a closed, inside-out mesh of [`SEGMENTS`] sides (its faces turned
/// toward its axis): points and faces, the faces numbered from `base`.
pub fn cylinder_mesh(c: &Cylinder, base: u32) -> (Vec<[f32; 3]>, Vec<Vec<u32>>) {
    let axis = (c.end - c.start).normalize_or(DVec3::Z);
    let u = axis.any_orthonormal_vector();
    let v = axis.cross(u);
    let n = SEGMENTS as u32;
    let mut points = Vec::with_capacity(3 * SEGMENTS);
    for end in [c.start, c.middle, c.end] {
        for k in 0..SEGMENTS {
            let a = k as f64 / SEGMENTS as f64 * std::f64::consts::TAU;
            let p = end + (u * a.cos() + v * a.sin()) * c.radius;
            points.push([p.x as f32, p.y as f32, p.z as f32]);
        }
    }
    let mut faces = Vec::with_capacity(2 * SEGMENTS + 2);
    for ring in 0..2 {
        for k in 0..n {
            let (a, b) = (base + ring * n + k, base + ring * n + (k + 1) % n);
            // Turned inward: the outward winding would be a, b, b + n, a + n.
            faces.push(vec![a, a + n, b + n, b]);
        }
    }
    // The caps face into the cylinder too.
    faces.push((0..n).map(|k| base + k).collect());
    faces.push((0..n).rev().map(|k| base + 2 * n + k).collect());
    (points, faces)
}

/// Two holes on each cavity for print direction `down` (unit, the way
/// down as the part prints): at its lowest point and its highest. The
/// cavity walls are the faces of `mesh` from `inner_from` on; the outer
/// surface the live faces before.
pub fn propose(mesh: &RawMesh, inner_from: usize, down: DVec3) -> Vec<Hole> {
    let live = |f: usize| mesh.is_live(f);
    let p = |v: u32| DVec3::from(mesh.positions()[v as usize].map(f64::from));
    // The outer surface, for the nearest point.
    let mut outer = Vec::new();
    for f in (0..inner_from.min(mesh.face_count())).filter(|&f| live(f)) {
        let c = mesh.face(f);
        for i in 1..c.len() - 1 {
            outer.extend_from_slice(&[c[0], c[i], c[i + 1]]);
        }
    }
    if outer.is_empty() {
        return Vec::new();
    }
    let bvh = TriangleBvh::build(mesh.positions(), &outer);
    // The cavities: the inner faces joined through shared points.
    let count = mesh.vertex_count();
    let mut parent: Vec<u32> = (0..count as u32).collect();
    fn root(parent: &mut [u32], mut x: u32) -> u32 {
        while parent[x as usize] != x {
            parent[x as usize] = parent[parent[x as usize] as usize];
            x = parent[x as usize];
        }
        x
    }
    let inner: Vec<usize> = (inner_from..mesh.face_count())
        .filter(|&f| live(f))
        .collect();
    for &f in &inner {
        let c = mesh.face(f);
        let a = root(&mut parent, c[0]);
        for &q in &c[1..] {
            let b = root(&mut parent, q);
            parent[b as usize] = a;
        }
    }
    // Each cavity's lowest and highest point.
    let mut ends: std::collections::BTreeMap<u32, (u32, f64, u32, f64)> =
        std::collections::BTreeMap::new();
    for &f in &inner {
        for &v in mesh.face(f) {
            let r = root(&mut parent, v);
            let h = p(v).dot(down);
            let e = ends.entry(r).or_insert((v, h, v, h));
            if h > e.1 {
                (e.0, e.1) = (v, h);
            }
            if h < e.3 {
                (e.2, e.3) = (v, h);
            }
        }
    }
    let mut holes = Vec::new();
    for (low, _, high, _) in ends.into_values() {
        for v in [low, high] {
            let q = p(v);
            let Some(near) = bvh.nearest(mesh.positions(), &outer, q, f64::INFINITY) else {
                continue;
            };
            if let Some(inward) = (q - near.point).try_normalize() {
                holes.push(Hole {
                    at: near.point.to_array(),
                    inward: inward.to_array(),
                });
            }
        }
    }
    holes
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hollow::{Values, hollow};
    use forge_mesh::history::History;

    /// A closed box of quads, `s` mm, from the origin, facing out.
    fn cube(s: f32) -> RawMesh {
        let mut m = RawMesh::new("cube");
        for i in 0..8u32 {
            let b = |k: u32| if i & (1 << k) != 0 { s } else { 0.0 };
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
            m.add_face(&f);
        }
        m
    }

    fn hollowed() -> (RawMesh, usize) {
        let mut m = cube(20.0);
        let first = m.face_count();
        let done = hollow(
            &m,
            &Values {
                wall: 2.0,
                grid: 1.0,
                preserved: Vec::new(),
            },
        )
        .unwrap();
        History::default().apply(&mut m, done.edit);
        (m, first)
    }

    #[test]
    fn a_hole_through_the_floor_reaches_the_cavity() {
        let (m, first) = hollowed();
        let s = Surface::new(&m);
        let hole = Hole {
            at: [10.0, 10.0, 0.0],
            inward: [0.0, 0.0, 1.0],
        };
        let c = cylinder(&m, &s, first, &hole, 3.0, 2.5).unwrap();
        assert!(c.start.z < 0.0, "starts outside");
        assert!(c.end.z > 2.0 && c.end.z < 18.0, "ends in the cavity");
        assert_eq!(cylinder(&m, &s, first, &hole, 2.0, 2.5), Err(TOO_SMALL));
        // Pointing out of the part, it meets no cavity.
        let out = Hole {
            inward: [0.0, 0.0, -1.0],
            ..hole
        };
        assert_eq!(cylinder(&m, &s, first, &out, 3.0, 2.5), Err(NO_CAVITY));
    }

    #[test]
    fn the_cylinder_is_closed_and_inside_out() {
        let c = Cylinder {
            start: DVec3::ZERO,
            middle: DVec3::new(0.0, 0.0, 1.0),
            end: DVec3::new(0.0, 0.0, 4.0),
            radius: 1.0,
        };
        let (points, faces) = cylinder_mesh(&c, 0);
        let mut m = RawMesh::new("c");
        for p in points {
            m.add_vertex(p);
        }
        for f in &faces {
            m.add_face(f);
        }
        let mut vol = 0.0;
        let p = |v: u32| DVec3::from(m.positions()[v as usize].map(f64::from));
        for t in m.triangles().as_chunks::<3>().0 {
            vol += p(t[0]).dot(p(t[1]).cross(p(t[2]))) / 6.0;
        }
        assert!(vol < -12.0 && vol > -12.6, "{vol}");
    }

    #[test]
    fn two_holes_on_each_cavity() {
        let (m, first) = hollowed();
        let holes = propose(&m, first, DVec3::NEG_Z);
        assert_eq!(holes.len(), 2);
        let s = Surface::new(&m);
        for h in &holes {
            assert!(cylinder(&m, &s, first, h, 3.0, 2.5).is_ok(), "{h:?}");
        }
        assert!(holes[0].at[2] < holes[1].at[2] + 1e-9 || holes[0].at[2] < 1.0);
    }
}
