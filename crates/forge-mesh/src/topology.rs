//! MeshForge — manifold half-edge topology | v1.0.0 | Thursday 31 December 2026
//!
//! A promotion borrows the original mesh. The borrow keeps connectivity
//! current and preserves all attributes, including distinct values on
//! coincident STL points. Handles belong to one immutable generation.
//! Rebuilding after an edit invalidates all previous handles.

use crate::promotion::{Report, checked};
use crate::raw::RawMesh;
use std::sync::atomic::{AtomicU64, Ordering};

static GENERATION: AtomicU64 = AtomicU64::new(1);
const OUTSIDE: u32 = u32::MAX;
const NONE: usize = usize::MAX;

macro_rules! handle {
    ($name:ident) => {
        #[doc=concat!("Opaque ", stringify!($name), " handle for one promotion.")]
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub struct $name {
            index: usize,
            generation: u64,
        }
    };
}
handle!(Vertex);
handle!(Edge);
handle!(HalfEdge);
handle!(Face);

// Twin indices differ only by their low bit. Boundary twins carry the
// original endpoint from the adjacent polygon, without inventing a face.
#[derive(Debug)]
struct Side {
    next: usize,
    prev: usize,
    vertex: u32,
    point: u32,
    face: u32,
}

/// Flat connectivity for the live polygons of a validated raw mesh.
#[derive(Debug)]
pub struct Topology<'a> {
    raw: &'a RawMesh,
    generation: u64,
    sides: Vec<Side>,
    outgoing: Vec<usize>,
    faces: Vec<(u32, usize)>,
    loops: Vec<usize>,
}

/// Resolved connectivity of one directed side.
#[derive(Debug, Clone, Copy)]
pub struct Links {
    /// Source vertex after exact position grouping.
    pub origin: Vertex,
    /// Source point before grouping, for corner-specific attributes.
    pub point: u32,
    /// Undirected edge.
    pub edge: Edge,
    /// Opposite direction, including the outside of an open surface.
    pub twin: HalfEdge,
    /// Next side in this polygon or boundary.
    pub next: HalfEdge,
    /// Previous side in this polygon or boundary.
    pub prev: HalfEdge,
    /// Incident polygon, absent on an outside side.
    pub face: Option<Face>,
}

impl<'a> Topology<'a> {
    /// Reject all blockers before constructing any half-edges.
    pub fn promote(raw: &'a RawMesh) -> Result<Self, Report> {
        let data = checked(raw)?;
        let w = data.welded;
        let mut slots = vec![NONE; w.places];
        let mut outgoing = Vec::new();
        let mut corners = vec![NONE; raw.corner_count()];
        let mut sides = Vec::with_capacity(data.sides.len() + data.report.boundary_edges);
        let mut exterior = Vec::with_capacity(data.report.boundary_edges);
        for run in data.sides.chunk_by(|a, b| a.0 == b.0) {
            for direction in 0..2 {
                let outside = direction == run.len();
                let c = if outside {
                    w.next(run[0].1)
                } else {
                    run[direction].1
                };
                let f = w.corner_face[c as usize] as usize;
                let point = raw.face(f)[c as usize - raw.face_offset(f)];
                let slot = &mut slots[w.corner_place(c) as usize];
                if *slot == NONE {
                    *slot = outgoing.len();
                    outgoing.push(sides.len());
                }
                if outside {
                    // A manifold boundary has exactly one outgoing exterior
                    // side at each vertex, even at a high-valence rim.
                    outgoing[*slot] = sides.len();
                    exterior.push(sides.len());
                } else {
                    corners[c as usize] = sides.len();
                }
                sides.push(Side {
                    next: NONE,
                    prev: NONE,
                    vertex: *slot as u32,
                    point,
                    face: OUTSIDE,
                });
            }
        }
        drop(data.sides);
        drop(w);
        drop(slots);
        let mut faces = Vec::with_capacity(raw.live_face_count());
        for f in (0..raw.face_count()).filter(|&f| raw.is_live(f)) {
            let start = raw.face_offset(f);
            let ring = &corners[start..start + raw.face(f).len()];
            let mut prev = ring[ring.len() - 1];
            for &h in ring {
                sides[h].face = faces.len() as u32;
                sides[h].prev = prev;
                sides[prev].next = h;
                prev = h;
            }
            faces.push((f as u32, ring[0]));
        }
        drop(corners);
        let mut loops = Vec::new();
        for first in exterior {
            if sides[first].next != NONE {
                continue;
            }
            loops.push(first);
            let mut h = first;
            loop {
                let next = outgoing[sides[h ^ 1].vertex as usize];
                debug_assert_eq!(sides[next].face, OUTSIDE);
                debug_assert_eq!(sides[h].next, NONE);
                sides[h].next = next;
                sides[next].prev = h;
                h = next;
                if h == first {
                    break;
                }
            }
        }
        let generation = GENERATION
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| n.checked_add(1))
            .expect("topology generation exhausted");
        Ok(Self {
            raw,
            generation,
            sides,
            outgoing,
            faces,
            loops,
        })
    }

    /// Original positions, object membership, feature flags, groups and paint.
    pub fn raw(&self) -> &'a RawMesh {
        self.raw
    }

    fn half(&self, index: usize) -> HalfEdge {
        HalfEdge {
            index,
            generation: self.generation,
        }
    }

    /// All referenced places, excluding loose raw points.
    pub fn vertices(&self) -> impl ExactSizeIterator<Item = Vertex> + '_ {
        (0..self.outgoing.len()).map(|index| Vertex {
            index,
            generation: self.generation,
        })
    }
    /// All undirected edges.
    pub fn edges(&self) -> impl ExactSizeIterator<Item = Edge> + '_ {
        (0..self.sides.len() / 2).map(|index| Edge {
            index,
            generation: self.generation,
        })
    }
    /// Live polygons in original order.
    pub fn faces(&self) -> impl ExactSizeIterator<Item = Face> + '_ {
        (0..self.faces.len()).map(|index| Face {
            index,
            generation: self.generation,
        })
    }
    /// Original face ID, even if earlier faces were removed.
    pub fn raw_face(&self, f: Face) -> Option<u32> {
        (f.generation == self.generation).then(|| self.faces[f.index].0)
    }
    /// Both directions of a valid edge.
    pub fn pair(&self, e: Edge) -> Option<[HalfEdge; 2]> {
        (e.generation == self.generation)
            .then(|| [self.half(2 * e.index), self.half(2 * e.index + 1)])
    }
    /// Resolve a handle, rejecting foreign and stale generations.
    pub fn links(&self, h: HalfEdge) -> Option<Links> {
        if h.generation != self.generation {
            return None;
        }
        let s = &self.sides[h.index];
        let generation = self.generation;
        Some(Links {
            origin: Vertex {
                index: s.vertex as usize,
                generation,
            },
            point: s.point,
            edge: Edge {
                index: h.index / 2,
                generation,
            },
            twin: self.half(h.index ^ 1),
            next: self.half(s.next),
            prev: self.half(s.prev),
            face: (s.face != OUTSIDE).then_some(Face {
                index: s.face as usize,
                generation,
            }),
        })
    }

    fn cycle(&self, start: usize, rotate: bool) -> impl Iterator<Item = HalfEdge> + '_ {
        std::iter::successors(Some(self.half(start)), move |h| {
            let next = self.sides[h.index ^ usize::from(rotate)].next;
            (next != start).then(|| self.half(next))
        })
    }
    /// Original corner order, starting at the first raw corner.
    pub fn polygon(&self, f: Face) -> Option<impl Iterator<Item = HalfEdge> + '_> {
        (f.generation == self.generation).then(|| self.cycle(self.faces[f.index].1, false))
    }
    /// One outgoing side per neighbour, starting outside on a boundary.
    pub fn fan(&self, v: Vertex) -> Option<impl Iterator<Item = HalfEdge> + '_> {
        (v.generation == self.generation).then(|| self.cycle(self.outgoing[v.index], true))
    }
    /// One directed cycle per boundary, including holes.
    pub fn boundaries(
        &self,
    ) -> impl ExactSizeIterator<Item = impl Iterator<Item = HalfEdge> + '_> + '_ {
        self.loops.iter().map(|&start| self.cycle(start, false))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{promotion::validate, test_meshes::quad_box};
    use std::collections::HashSet;

    // Every side occurs in exactly one fan and one polygon or exterior loop.
    fn check(t: &Topology<'_>) {
        let mut all = HashSet::new();
        for e in t.edges() {
            for h in t.pair(e).unwrap() {
                let link = t.links(h).unwrap();
                assert_eq!(link.edge, e);
                let twin = t.links(link.twin).unwrap();
                assert_eq!(twin.twin, h);
                assert_ne!(link.origin, twin.origin);
                assert_eq!(t.links(link.next).unwrap().origin, twin.origin);
                assert_eq!(t.links(link.next).unwrap().prev, h);
                assert_eq!(t.links(link.prev).unwrap().next, h);
                assert!(all.insert(h));
            }
        }
        let mut rings = HashSet::new();
        for f in t.faces() {
            let corners = t
                .polygon(f)
                .unwrap()
                .map(|h| {
                    assert!(rings.insert(h));
                    let link = t.links(h).unwrap();
                    assert_eq!(link.face, Some(f));
                    link.point
                })
                .collect::<Vec<_>>();
            assert_eq!(corners, t.raw().face(t.raw_face(f).unwrap() as usize));
        }
        for boundary in t.boundaries() {
            for h in boundary {
                assert!(rings.insert(h));
                let link = t.links(h).unwrap();
                assert!(link.face.is_none());
                assert!(t.links(link.twin).unwrap().face.is_some());
            }
        }
        assert_eq!(rings, all);
        let mut fans = HashSet::new();
        for v in t.vertices() {
            for h in t.fan(v).unwrap() {
                assert!(fans.insert(h));
                assert_eq!(t.links(h).unwrap().origin, v);
            }
        }
        assert_eq!(fans, all);
    }

    #[test]
    fn closed_box() {
        let m = quad_box(10.);
        let t = Topology::promote(&m).unwrap();
        assert_eq!(
            (t.vertices().len(), t.edges().len(), t.faces().len()),
            (8, 12, 6)
        );
        assert_eq!(t.boundaries().len(), 0);
        assert!(t.vertices().all(|v| t.fan(v).unwrap().count() == 3));
        check(&t);
    }

    #[test]
    fn two_rims_keep_raw_face_indices() {
        let mut m = quad_box(10.);
        m.set_removed(0, true);
        m.set_removed(1, true);
        let t = Topology::promote(&m).unwrap();
        assert_eq!(
            t.boundaries().map(Iterator::count).collect::<Vec<_>>(),
            [4, 4]
        );
        assert_eq!(
            t.faces()
                .map(|f| t.raw_face(f).unwrap())
                .collect::<Vec<_>>(),
            [2, 3, 4, 5]
        );
        check(&t);
    }

    #[test]
    fn ngon_and_triangle_preserve_seam_attributes() {
        let mut m = RawMesh::new("seam");
        for p in [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [-1., 0.5, 0.],
            [1., 0., 0.],
            [0., 0., 0.],
            [0., -1., 0.],
            [9., 9., 9.],
        ] {
            m.add_vertex(p);
        }
        assert!(m.add_face(&[0, 1, 2, 3, 4]));
        assert!(m.add_face(&[5, 6, 7]));
        m.flip_feature(0, 1);
        m.set_density(0, 0.25);
        m.set_density(6, 0.75);
        let g = m.insert_vertex_group(0, "seam".into());
        m.set_weight(g, 6, Some(0.8));
        m.set_selected(1, true);
        let before = m.clone();
        let t = Topology::promote(&m).unwrap();
        assert_eq!(t.vertices().len(), 6);
        assert_eq!(t.boundaries().map(Iterator::count).collect::<Vec<_>>(), [6]);
        let h = t
            .polygon(t.faces().next().unwrap())
            .unwrap()
            .next()
            .unwrap();
        let a = t.links(h).unwrap();
        let b = t.links(t.links(a.twin).unwrap().next).unwrap();
        assert_eq!(a.origin, b.origin);
        assert_eq!((a.point, b.point), (0, 6));
        assert_eq!(
            (t.raw().density(a.point), t.raw().density(b.point)),
            (0.25, 0.75)
        );
        assert_eq!(
            t.raw().vertex_groups()[g].weight(b.point as usize),
            Some(0.8)
        );
        assert!(t.raw().is_feature(0, 1));
        assert!(!t.raw().is_feature(5, 6));
        assert_eq!(t.raw(), &before);
        check(&t);
    }

    #[test]
    fn rebuilt_topology_rejects_every_old_handle() {
        let mut m = quad_box(1.);
        let old = Topology::promote(&m).unwrap();
        let v = old.vertices().next().unwrap();
        let f = old.faces().next().unwrap();
        let e = old.edges().next().unwrap();
        let h = old.pair(e).unwrap()[0];
        assert!(Topology::promote(&m).unwrap().links(h).is_none());
        m.set_removed(0, true);
        let t = Topology::promote(&m).unwrap();
        assert!(t.fan(v).is_none());
        assert!(t.polygon(f).is_none());
        assert!(t.raw_face(f).is_none());
        assert!(t.pair(e).is_none());
        assert!(t.links(h).is_none());
        check(&t);
    }

    #[test]
    fn promotion_returns_full_diagnostics_without_repair() {
        let mut m = quad_box(1.);
        assert!(m.add_face(&[0, 3, 2, 1]));
        let before = m.clone();
        let report = Topology::promote(&m).unwrap_err();
        assert_eq!(report, validate(&m));
        assert_eq!(report.issues.len(), 6);
        assert_eq!(m, before);
    }
}
