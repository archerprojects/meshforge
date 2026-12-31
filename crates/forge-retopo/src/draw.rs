//! MeshForge — manual quad drawing (M16) | v1.0.0 | Thursday 31 December 2026
//!
//! **Draw Quads**, the first manual-retopology tool. The user clicks corners
//! on the reference surface; every four make a quad. The drawing keeps its
//! quads as plain corner points ([`Draw::quads`]), each already on the
//! reference, so undo is a pop and the finished mesh is built on demand —
//! coincident corners welded into shared vertices, each face turned to face
//! the same way as the reference surface beneath it.
//!
//! The reference is only consulted to snap a point onto the surface
//! ([`Reference::snap`]) and to read the facing there; the tool itself holds
//! no borrow of it, so the caller is free to edit the reference between
//! clicks.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::raw::RawMesh;

/// A reference surface: its BVH and the display triangles it was built over.
pub struct Reference<'a> {
    bvh: &'a TriangleBvh,
    points: &'a [[f32; 3]],
    triangles: &'a [u32],
}

/// The nearest point on a reference surface, and the facing there.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// The point on the surface, mm.
    pub point: DVec3,
    /// The outward facing of the triangle it lies on (unit length).
    pub normal: DVec3,
}

impl<'a> Reference<'a> {
    /// A reference over `bvh`, which was built over `points` and `triangles`.
    pub fn new(bvh: &'a TriangleBvh, points: &'a [[f32; 3]], triangles: &'a [u32]) -> Self {
        Self {
            bvh,
            points,
            triangles,
        }
    }

    /// The nearest point on the surface to `p`, and the facing of the
    /// triangle it lies on; `None` only when the surface has no triangles.
    pub fn snap(&self, p: DVec3) -> Option<Hit> {
        self.snap_on(p, &|_| true)
    }

    pub(crate) fn snap_on(&self, p: DVec3, allowed: &impl Fn(usize) -> bool) -> Option<Hit> {
        let near = self
            .bvh
            .nearest(self.points, self.triangles, p, f64::INFINITY)?;
        let t = near.triangle as usize;
        if !allowed(t) {
            return None;
        }
        let c =
            |j: usize| DVec3::from(self.points[self.triangles[t * 3 + j] as usize].map(f64::from));
        let normal = (c(1) - c(0)).cross(c(2) - c(0));
        Some(Hit {
            point: near.point,
            normal: normal.try_normalize().unwrap_or(DVec3::Z),
        })
    }
}

/// A manual quad drawing in progress.
#[derive(Debug, Clone, PartialEq)]
pub struct Draw {
    /// The finished quads, each four corners on the reference surface in the
    /// order they were placed.
    quads: Vec<[DVec3; 4]>,
    /// The corners placed toward the next quad: nought to three of them.
    pending: Vec<DVec3>,
    /// How near two corners must be to weld into one shared vertex, mm.
    weld: f64,
}

impl Default for Draw {
    fn default() -> Self {
        Self::new(1e-4)
    }
}

impl Draw {
    /// A new, empty drawing; corners within `weld` mm weld into one vertex.
    pub fn new(weld: f64) -> Self {
        Self {
            quads: Vec::new(),
            pending: Vec::new(),
            weld: weld.max(0.0),
        }
    }

    /// Places a corner, already snapped to the reference surface. Returns
    /// `true` when it is the fourth corner and so completes a quad.
    pub fn place(&mut self, corner: DVec3) -> bool {
        self.pending.push(corner);
        if self.pending.len() == 4 {
            let q = [
                self.pending[0],
                self.pending[1],
                self.pending[2],
                self.pending[3],
            ];
            self.quads.push(q);
            self.pending.clear();
            true
        } else {
            false
        }
    }

    /// The corners placed toward the quad now being drawn.
    pub fn pending(&self) -> &[DVec3] {
        &self.pending
    }

    /// The finished quads, each four corners on the reference surface.
    pub fn quads(&self) -> &[[DVec3; 4]] {
        &self.quads
    }

    /// Clears the quad now being drawn, keeping the finished ones.
    pub fn cancel(&mut self) {
        self.pending.clear();
    }

    /// Takes one step back: drops the last pending corner, or, if none is
    /// pending, the last finished quad. Returns whether anything was removed.
    pub fn undo(&mut self) -> bool {
        if self.pending.pop().is_some() {
            true
        } else {
            self.quads.pop().is_some()
        }
    }

    /// How many finished quads there are.
    pub fn quad_count(&self) -> usize {
        self.quads.len()
    }

    /// No finished quads and none being drawn.
    pub fn is_empty(&self) -> bool {
        self.quads.is_empty() && self.pending.is_empty()
    }

    /// Builds the quad mesh: coincident corners welded into shared vertices,
    /// each face turned to agree with the reference's facing beneath it.
    pub fn build(&self, reference: &Reference) -> RawMesh {
        let mut mesh = RawMesh::new("Retopo");
        let mut verts: Vec<DVec3> = Vec::new();
        let weld2 = self.weld * self.weld;
        for q in &self.quads {
            let idx = q.map(|p| weld_index(&mut mesh, &mut verts, p, weld2));
            // Disagree? Turn the quad. The quad's facing is the cross of its
            // diagonals; the reference's is read at the quad's centre.
            let centre = (q[0] + q[1] + q[2] + q[3]) / 4.0;
            let quad_n = (q[2] - q[0]).cross(q[3] - q[1]);
            let ref_n = reference.snap(centre).map_or(quad_n, |h| h.normal);
            let face = if quad_n.dot(ref_n) < 0.0 {
                [idx[0], idx[3], idx[2], idx[1]]
            } else {
                idx
            };
            mesh.add_face(&face);
        }
        mesh
    }
}

/// The index of `p` among `verts`, welding to an existing one within
/// `weld2` (squared mm) or adding a new vertex to `mesh`.
fn weld_index(mesh: &mut RawMesh, verts: &mut Vec<DVec3>, p: DVec3, weld2: f64) -> u32 {
    if let Some(i) = verts
        .iter()
        .position(|&q| (p - q).length_squared() <= weld2)
    {
        return i as u32;
    }
    let i = mesh.add_vertex([p.x as f32, p.y as f32, p.z as f32]);
    verts.push(p);
    i
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat 10 mm square in the z = 0 plane, facing +z (two triangles).
    fn flat() -> (TriangleBvh, Vec<[f32; 3]>, Vec<u32>) {
        let points = vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
        ];
        let triangles = vec![0, 1, 2, 0, 2, 3];
        let bvh = TriangleBvh::build(&points, &triangles);
        (bvh, points, triangles)
    }

    fn p(x: f64, y: f64, z: f64) -> DVec3 {
        DVec3::new(x, y, z)
    }

    #[test]
    fn snap_lands_on_the_surface_and_reads_plus_z() {
        let (bvh, pts, tris) = flat();
        let r = Reference::new(&bvh, &pts, &tris);
        let h = r.snap(p(3.0, 4.0, 7.0)).expect("a surface");
        assert!(
            (h.point - p(3.0, 4.0, 0.0)).length() < 1e-9,
            "{:?}",
            h.point
        );
        assert!((h.normal - DVec3::Z).length() < 1e-9, "{:?}", h.normal);
    }

    #[test]
    fn four_corners_make_one_quad_facing_the_reference() {
        let (bvh, pts, tris) = flat();
        let r = Reference::new(&bvh, &pts, &tris);
        let mut d = Draw::default();
        // Placed clockwise seen from +z, i.e. against the reference's facing.
        assert!(!d.place(p(2.0, 2.0, 0.0)));
        assert!(!d.place(p(2.0, 6.0, 0.0)));
        assert!(!d.place(p(6.0, 6.0, 0.0)));
        assert!(d.place(p(6.0, 2.0, 0.0)));
        assert_eq!(d.quad_count(), 1);
        let m = d.build(&r);
        assert_eq!(m.vertex_count(), 4);
        assert_eq!(m.face_count(), 1);
        // The built face faces +z, agreeing with the reference.
        let f = m.face(0);
        assert_eq!(f.len(), 4);
        let v = |i: usize| DVec3::from(m.positions()[f[i] as usize].map(f64::from));
        let n = (v(1) - v(0)).cross(v(2) - v(0));
        assert!(n.z > 0.0, "face turned to +z, got {n:?}");
    }

    #[test]
    fn a_shared_edge_welds_into_six_vertices() {
        let (bvh, pts, tris) = flat();
        let r = Reference::new(&bvh, &pts, &tris);
        let mut d = Draw::default();
        for c in [p(0., 0., 0.), p(0., 4., 0.), p(4., 4., 0.), p(4., 0., 0.)] {
            d.place(c);
        }
        // Second quad shares the 4,0..4,4 edge exactly.
        for c in [p(4., 0., 0.), p(4., 4., 0.), p(8., 4., 0.), p(8., 0., 0.)] {
            d.place(c);
        }
        let m = d.build(&r);
        assert_eq!(m.face_count(), 2);
        assert!((0..2).all(|f| m.face(f).len() == 4), "both are quads");
        assert_eq!(m.vertex_count(), 6, "the shared edge welds");
    }

    #[test]
    fn undo_steps_back_through_pending_then_quads() {
        let mut d = Draw::default();
        for c in [p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)] {
            d.place(c);
        }
        assert_eq!(d.quad_count(), 1);
        d.place(p(2.0, 0.0, 0.0)); // one pending toward a second quad
        assert_eq!(d.pending().len(), 1);
        assert!(d.undo()); // drops the pending corner
        assert_eq!(d.pending().len(), 0);
        assert_eq!(d.quad_count(), 1);
        assert!(d.undo()); // drops the finished quad
        assert_eq!(d.quad_count(), 0);
        assert!(!d.undo()); // nothing left
        assert!(d.is_empty());
    }

    #[test]
    fn cancel_clears_only_the_pending_quad() {
        let mut d = Draw::default();
        for c in [p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)] {
            d.place(c);
        }
        d.place(p(2.0, 0.0, 0.0));
        d.place(p(2.0, 1.0, 0.0));
        d.cancel();
        assert_eq!(d.pending().len(), 0);
        assert_eq!(d.quad_count(), 1);
    }
}
