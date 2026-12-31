//! MeshForge — topology promotion validation | v1.0.0 | Thursday 31 December 2026
//!
//! Shared with the Inspector. A place is an exact position, so STL seams
//! participate in topology without welding the source or its attributes.

use crate::raw::{RawMesh, edge_key};
use forge_geom::DVec3;

/// Edges shorter than this, in mm, are Zero-Length Edges.
pub const ZERO_LENGTH: f64 = 1e-4;
/// Faces smaller than this, in mm², are Zero-Area Faces.
pub const ZERO_AREA: f64 = 1e-8;
/// Union-find over `n` items, with path halving.
pub struct Sets(Vec<u32>);

impl Sets {
    /// Start with one set per item.
    pub fn new(n: usize) -> Self {
        Self((0..n as u32).collect())
    }

    /// Return the smallest member of the set.
    pub fn find(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            let up = self.0[self.0[i as usize] as usize];
            self.0[i as usize] = up;
            i = up;
        }
        i
    }

    /// Unite two sets.
    pub fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b) as usize] = a.min(b);
        }
    }
}

/// The welded view of a mesh the checks work on.
pub struct Welded<'m> {
    /// Original geometry, including removed faces.
    pub mesh: &'m RawMesh,
    /// The place of each point.
    place: Vec<u32>,
    /// How many places.
    pub places: usize,
    /// A point at each place.
    pub at: Vec<u32>,
    /// The face of each corner.
    pub corner_face: Vec<u32>,
}

impl<'m> Welded<'m> {
    /// Group exactly coincident points without changing raw indices.
    pub fn new(mesh: &'m RawMesh) -> Self {
        let (place, places) = mesh.coincident_groups();
        let mut at = vec![0u32; places];
        for (i, &g) in place.iter().enumerate().rev() {
            at[g as usize] = i as u32;
        }
        let mut corner_face = Vec::with_capacity(mesh.corner_count());
        for f in 0..mesh.face_count() {
            corner_face.extend(std::iter::repeat_n(f as u32, mesh.face(f).len()));
        }
        Self {
            mesh,
            place,
            places,
            at,
            corner_face,
        }
    }

    /// The position of place `g`.
    pub fn pos(&self, g: u32) -> DVec3 {
        let p = self.mesh.positions()[self.at[g as usize] as usize];
        DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
    }

    /// The place of corner `c`.
    pub fn corner_place(&self, c: u32) -> u32 {
        let f = self.corner_face[c as usize] as usize;
        let k = c as usize - self.mesh.face_offset(f);
        self.place[self.mesh.face(f)[k] as usize]
    }

    /// The corner after `c` round its face.
    pub fn next(&self, c: u32) -> u32 {
        let f = self.corner_face[c as usize] as usize;
        let (o, n) = (self.mesh.face_offset(f), self.mesh.face(f).len());
        (o + (c as usize - o + 1) % n) as u32
    }

    /// Face `f`'s places, in order.
    pub fn face_places(&self, f: usize) -> impl Iterator<Item = u32> + '_ {
        self.mesh.face(f).iter().map(|&v| self.place[v as usize])
    }

    /// Face `f`'s area vector: its normal times twice its area (Newell, by
    /// a fan from the first corner).
    pub fn area_vector(&self, f: usize) -> DVec3 {
        let p: Vec<DVec3> = self.face_places(f).map(|g| self.pos(g)).collect();
        (1..p.len() - 1)
            .map(|i| (p[i] - p[0]).cross(p[i + 1] - p[0]))
            .sum()
    }

    /// Join the two corner pairs at a shared edge regardless of winding.
    pub fn join_fans(&self, corners: &mut Sets, c0: u32, c: u32) {
        for (x, y) in [(c0, c), (self.next(c0), self.next(c))] {
            // Line each corner up with the one at its place.
            let y = if self.corner_place(x) == self.corner_place(y) {
                y
            } else if y == c {
                self.next(c)
            } else {
                c
            };
            corners.join(x, y);
        }
    }

    /// All faces sharing the same multiset of places, including the first copy.
    pub fn duplicates(&self, faces: impl Iterator<Item = usize>) -> Vec<u32> {
        let mut keyed: Vec<(Vec<u32>, u32)> = faces
            .map(|f| {
                let mut k: Vec<u32> = self.face_places(f).collect();
                k.sort_unstable();
                (k, f as u32)
            })
            .collect();
        keyed.sort_unstable();
        let mut duplicates = Vec::new();
        for pair in keyed.windows(2) {
            if pair[0].0 == pair[1].0 {
                if duplicates.last() != Some(&pair[0].1) {
                    duplicates.push(pair[0].1);
                }
                duplicates.push(pair[1].1);
            }
        }
        drop(keyed);

        duplicates
    }
}
/// A reason topology construction cannot proceed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Blocker {
    /// Empty mesh or point cloud.
    NoFaces,
    /// A referenced point has a non-finite coordinate.
    NonFinite,
    /// A polygon visits a place twice.
    RepeatedPoint,
    /// An edge falls below the Inspector length threshold.
    ShortEdge,
    /// A polygon falls below the Inspector area threshold.
    ZeroArea,
    /// Another face has the same places.
    Duplicate,
    /// More than two sides meet at an edge.
    OverShared,
    /// Two sides traverse a common edge in the same direction.
    Winding,
    /// The faces around a point form separate fans.
    SplitFan,
}

/// Raw indices are stable even when earlier faces were removed.
#[derive(Debug, Clone, PartialEq)]
pub struct Issue {
    /// Failure category.
    pub kind: Blocker,
    /// Original incident face IDs.
    pub faces: Vec<u32>,
    /// Original point IDs at the fault (both endpoints for an edge).
    pub points: Vec<u32>,
    /// Local position in millimetres when finite geometry is available.
    pub location: Option<DVec3>,
}

/// Complete promotion diagnostics, independent of the overlay segment cap.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Report {
    /// One-sided edges are legal boundaries.
    pub boundary_edges: usize,
    /// All blocking findings.
    pub issues: Vec<Issue>,
}

impl Report {
    /// Whether the live faces passed the topology checks.
    pub fn can_promote(&self) -> bool {
        self.issues.is_empty()
    }

    fn record(&mut self, mesh: &RawMesh, kind: Blocker, mut faces: Vec<u32>, mut points: Vec<u32>) {
        faces.sort_unstable();
        faces.dedup();
        points.sort_unstable();
        points.dedup();
        let mut sum = DVec3::ZERO;
        let mut count = 0;
        for &v in &points {
            let p = DVec3::from_array(mesh.positions()[v as usize].map(f64::from));
            if p.is_finite() {
                sum += p;
                count += 1;
            }
        }
        self.issues.push(Issue {
            kind,
            faces,
            points,
            location: (count > 0).then(|| sum / f64::from(count)),
        });
    }
}

/// Check the live polygons without compacting, repairing or triangulating.
/// Geometric intersections between unrelated faces remain an Inspector check.
/// Faces with invalid coordinates or repeated places cannot supply reliable
/// adjacency and are reported before checking the remaining surface.
pub fn validate(mesh: &RawMesh) -> Report {
    checked(mesh).map_or_else(|report| report, |data| data.report)
}

pub(crate) struct Checked<'a> {
    pub welded: Welded<'a>,
    pub sides: Vec<([u32; 2], u32)>,
    pub report: Report,
}

// Retain the sorted sides only when every check succeeds.
pub(crate) fn checked(mesh: &RawMesh) -> Result<Checked<'_>, Report> {
    use Blocker::*;
    let mut report = Report::default();
    if mesh.live_face_count() == 0 {
        report.record(mesh, NoFaces, vec![], vec![]);
        return Err(report);
    }
    let w = Welded::new(mesh);
    let live = || (0..mesh.face_count()).filter(|&f| mesh.is_live(f));
    for f in w.duplicates(live()) {
        report.record(mesh, Duplicate, vec![f], mesh.face(f as usize).to_vec());
    }
    let mut sides = Vec::with_capacity(mesh.corner_count());
    let mut seen = vec![usize::MAX; w.places];
    for f in live() {
        let face = mesh.face(f);
        let mut repeated = false;
        let mut finite = true;
        for g in w.face_places(f) {
            repeated |= std::mem::replace(&mut seen[g as usize], f) == f;
            finite &= w.pos(g).is_finite();
        }
        if !finite || repeated {
            report.record(
                mesh,
                if finite { RepeatedPoint } else { NonFinite },
                vec![f as u32],
                face.to_vec(),
            );
            continue;
        }
        if w.area_vector(f).length() * 0.5 < ZERO_AREA {
            report.record(mesh, ZeroArea, vec![f as u32], face.to_vec());
        }
        for i in 0..face.len() {
            let c = (mesh.face_offset(f) + i) as u32;
            sides.push((edge_key(w.corner_place(c), w.corner_place(w.next(c))), c));
        }
    }
    drop(seen);
    sides.sort_unstable();
    let mut sets = Sets::new(mesh.corner_count());
    let point = |c: u32| {
        let f = w.corner_face[c as usize] as usize;
        mesh.face(f)[c as usize - mesh.face_offset(f)]
    };
    for run in sides.chunk_by(|a, b| a.0 == b.0) {
        let ([a, b], first) = run[0];
        let mut fault = |kind| {
            report.record(
                mesh,
                kind,
                run.iter()
                    .map(|&(_, c)| w.corner_face[c as usize])
                    .collect(),
                run.iter()
                    .flat_map(|&(_, c)| [point(c), point(w.next(c))])
                    .collect(),
            );
        };
        if w.pos(a).distance(w.pos(b)) < ZERO_LENGTH {
            fault(ShortEdge);
        }
        for &(_, c) in &run[1..] {
            w.join_fans(&mut sets, first, c);
        }
        match run.len() {
            1 => report.boundary_edges += 1,
            2 => {
                if w.corner_place(first) == w.corner_place(run[1].1) {
                    fault(Winding);
                }
            }
            _ => fault(OverShared),
        }
    }
    // On a manifold, each place has a single fan. Keep the edge ordering
    // for construction and only sort by fan when diagnostics need it.
    let mut roots = vec![u32::MAX; w.places];
    let split = sides.iter().any(|&(_, c)| {
        let root = sets.find(c);
        let slot = &mut roots[w.corner_place(c) as usize];
        if *slot == u32::MAX {
            *slot = root;
        }
        *slot != root
    });
    if !split {
        return if report.can_promote() {
            Ok(Checked {
                welded: w,
                sides,
                report,
            })
        } else {
            Err(report)
        };
    }
    // Reuse the edge storage for (place, fan root, original corner).
    for (key, c) in &mut sides {
        *key = [w.corner_place(*c), sets.find(*c)];
    }
    sides.sort_unstable();
    for run in sides.chunk_by(|a, b| a.0[0] == b.0[0]) {
        if run[0].0[1] != run[run.len() - 1].0[1] {
            report.record(
                mesh,
                SplitFan,
                run.iter()
                    .map(|&(_, c)| w.corner_face[c as usize])
                    .collect(),
                run.iter().map(|&(_, c)| point(c)).collect(),
            );
        }
    }
    Err(report)
}

#[cfg(test)]
mod tests {
    use super::{Blocker::*, *};
    use crate::test_meshes::quad_box;

    fn sample(faces: &[&[u32]]) -> RawMesh {
        let mut m = RawMesh::new("promotion");
        for p in [
            [0., 0., 0.],
            [1., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [-1., 0.5, 0.],
            [0., 0., 1.],
            [0., 0., 0.],
            [1., 1., 0.],
        ] {
            m.add_vertex(p);
        }
        for f in faces {
            assert!(m.add_face(f));
        }
        m
    }
    #[test]
    fn closed_quads_and_open_ngon_keep_attributes() {
        let cube = validate(&quad_box(10.));
        assert!(cube.can_promote());
        assert_eq!(cube.boundary_edges, 0);
        let mut m = sample(&[&[0, 1, 2, 3, 4], &[1, 0, 5]]);
        m.set_selected(0, true);
        let g = m.insert_vertex_group(0, "group".into());
        m.set_weight(g, 1, Some(0.4));
        let before = m.clone();
        let r = validate(&m);
        assert!(r.can_promote());
        assert_eq!(r.boundary_edges, 6);
        assert_eq!(before, m);
    }

    #[test]
    fn exact_seams_and_raw_winding_location() {
        let mut m = sample(&[&[0, 1, 2], &[6, 7, 3]]);
        assert_eq!(
            validate(&m),
            Report {
                boundary_edges: 4,
                issues: vec![]
            }
        );
        m.set_removed(1, true);
        assert!(m.add_face(&[7, 6, 3]));
        let r = validate(&m);
        assert_eq!(
            r.issues,
            vec![Issue {
                kind: Winding,
                faces: vec![0, 2],
                points: vec![0, 2, 6, 7],
                location: Some(DVec3::new(0.5, 0.5, 0.))
            }]
        );
    }

    #[test]
    fn duplicate_reversed_polygon_includes_both_live_ids() {
        let mut m = sample(&[&[0, 1, 2, 3], &[0, 1, 2, 3], &[7, 1, 6, 3]]);
        m.set_removed(0, true);
        let r = validate(&m);
        assert_eq!(
            r.issues
                .iter()
                .filter(|i| i.kind == Duplicate)
                .map(|i| i.faces[0])
                .collect::<Vec<_>>(),
            [1, 2]
        );
    }

    #[test]
    fn three_sides_and_split_fan() {
        let r = validate(&sample(&[&[0, 1, 2], &[1, 0, 3], &[0, 1, 5]]));
        assert_eq!(r.issues.len(), 1);
        assert_eq!(r.issues[0].kind, OverShared);
        assert_eq!(r.issues[0].faces, [0, 1, 2]);
        let r = validate(&sample(&[&[0, 1, 2], &[6, 4, 5]]));
        assert_eq!(
            r.issues,
            vec![Issue {
                kind: SplitFan,
                faces: vec![0, 1],
                points: vec![0, 6],
                location: Some(DVec3::ZERO)
            }]
        );
    }

    #[test]
    fn invalid_geometry_is_located() {
        let mut m = sample(&[&[0, 1, 2, 6, 3]]);
        assert_eq!(validate(&m).issues[0].kind, RepeatedPoint);
        m.set_removed(0, true);
        assert!(m.add_face(&[0, 1, 2]));
        m.set_position(2, [2., 0., 0.]);
        assert_eq!(validate(&m).issues[0].kind, ZeroArea);
        m.set_position(2, [0., 0.00001, 0.]);
        assert_eq!(validate(&m).issues[0].kind, ShortEdge);
        m.set_position(2, [f32::NAN, 0., 0.]);
        let r = validate(&m);
        assert_eq!(r.issues[0].kind, NonFinite);
        assert!(r.issues[0].location.unwrap().is_finite());
    }

    #[test]
    fn no_surface_cannot_promote() {
        let mut m = sample(&[&[0, 1, 2]]);
        m.set_removed(0, true);
        for input in [m, RawMesh::default()] {
            assert_eq!(validate(&input).issues[0].kind, NoFaces);
        }
    }
}
