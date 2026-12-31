//! MeshForge — selection operations | v1.0.0 | Thursday 31 December 2026
//!
//! The Select group's operations on a selection, as Blender 4.0.2's
//! (`graphics-suite-lead/UI_STANDARD.md` §3.5), each in a select
//! [`Kind`](crate::selection::Kind). Grow, Shrink and Select Connected
//! transform the whole selection and come back as [`Flips`] (one undo step);
//! Loop Select and Ring Select take a start edge and give the edges (and, for
//! a ring, the faces) to select. Invert already lives in
//! [`selection`](crate::selection).
//!
//! * **Grow** — one ring of neighbours more. Vertices: the selected points and
//!   those one edge away. Edges: every edge with a covered vertex. Faces:
//!   every face sharing a vertex with the selection (Blender's face step).
//! * **Shrink** — one ring less. Vertices: those not on an open border whose
//!   neighbours are all selected. Edges: those whose ends are all-selected and
//!   off the border. Faces: those whose corners' faces are all selected and
//!   off the border. A point on an open border counts as the selection's edge,
//!   so an open sheet loses its outer ring, as in Blender.
//! * **Select Connected** — everything joined to the selection across the
//!   mesh's edges (Blender's Select Linked).
//! * **Loop Select** — from an edge, on through each four-edge vertex to the
//!   edge sharing no face with the one come from; along an open border, the
//!   border's next edge; along loose edges, through two-edge vertices.
//! * **Ring Select** — from an edge, across each four-sided face to the
//!   opposite edge, both ways round, with the faces crossed.
//! * **Select by Condition** — the geometric traits as element lists (sharp
//!   edges by angle, edge length, open borders), for the suite's Select by
//!   Condition (Blender's Select All by Trait); self-intersecting faces are
//!   the app's, from the Inspector.
//!
//! Adjacency is built per call from the live faces (the mesh keeps no
//! half-edge); heavy on a huge mesh, to speed up later.

use std::collections::{BTreeSet, HashMap, HashSet, VecDeque};

use forge_geom::DVec3;

use crate::raw::{RawMesh, edge_key};
use crate::selection::{Flips, Found, Kind, Mode, change, face_edges};

/// Adjacency of the live faces, built on demand.
struct Adj {
    /// Vertex → its neighbour vertices by a live edge.
    vert_nbrs: HashMap<u32, BTreeSet<u32>>,
    /// Vertex → the live faces using it.
    vert_faces: HashMap<u32, BTreeSet<u32>>,
    /// Undirected edge → the live faces using it.
    edge_faces: HashMap<[u32; 2], Vec<u32>>,
}

impl Adj {
    fn build(mesh: &RawMesh) -> Self {
        let mut a = Adj {
            vert_nbrs: HashMap::new(),
            vert_faces: HashMap::new(),
            edge_faces: HashMap::new(),
        };
        for f in (0..mesh.face_count()).filter(|&f| mesh.face_visible(f)) {
            let c = mesh.face(f);
            for &v in c {
                a.vert_faces.entry(v).or_default().insert(f as u32);
            }
            for i in 0..c.len() {
                let (x, y) = (c[i], c[(i + 1) % c.len()]);
                a.vert_nbrs.entry(x).or_default().insert(y);
                a.vert_nbrs.entry(y).or_default().insert(x);
                a.edge_faces
                    .entry(edge_key(x, y))
                    .or_default()
                    .push(f as u32);
            }
        }
        a
    }

    /// A vertex lies on an open border when a live edge of it has fewer than
    /// two faces.
    fn on_border(&self, v: u32) -> bool {
        self.vert_nbrs.get(&v).is_some_and(|ns| {
            ns.iter().any(|&w| {
                self.edge_faces
                    .get(&edge_key(v, w))
                    .is_none_or(|f| f.len() < 2)
            })
        })
    }

    /// The incident edges of a vertex, by key.
    fn edges_at(&self, v: u32) -> Vec<[u32; 2]> {
        self.vert_nbrs
            .get(&v)
            .map(|ns| ns.iter().map(|&w| edge_key(v, w)).collect())
            .unwrap_or_default()
    }

    fn edge_face_count(&self, e: &[u32; 2]) -> usize {
        self.edge_faces.get(e).map_or(0, |f| f.len())
    }
}

/// The selected faces (live).
fn selected_faces(mesh: &RawMesh) -> Vec<u32> {
    (0..mesh.face_count())
        .filter(|&f| mesh.face_visible(f) && mesh.is_selected(f))
        .map(|f| f as u32)
        .collect()
}

/// The selected points.
fn selected_points(mesh: &RawMesh) -> BTreeSet<u32> {
    (0..mesh.vertex_count() as u32)
        .filter(|&p| mesh.is_point_selected(p as usize))
        .collect()
}

/// Grow: the selection with one ring of neighbours more.
pub fn grow(mesh: &RawMesh, kind: Kind) -> Flips {
    let adj = Adj::build(mesh);
    match kind {
        Kind::Faces => {
            let mut covered: BTreeSet<u32> = BTreeSet::new();
            for f in selected_faces(mesh) {
                covered.extend(mesh.face(f as usize).iter().copied());
            }
            let mut out: BTreeSet<u32> = BTreeSet::new();
            for v in &covered {
                if let Some(fs) = adj.vert_faces.get(v) {
                    out.extend(fs.iter().copied());
                }
            }
            change(mesh, &Found::Faces(out.into_iter().collect()), Mode::Set)
        }
        Kind::Vertices => {
            let sel = selected_points(mesh);
            let mut out = sel.clone();
            for v in &sel {
                if let Some(ns) = adj.vert_nbrs.get(v) {
                    out.extend(ns.iter().copied());
                }
            }
            change(mesh, &Found::Points(out.into_iter().collect()), Mode::Set)
        }
        Kind::Edges => {
            let mut covered: BTreeSet<u32> = BTreeSet::new();
            for e in mesh.selected_edges() {
                covered.insert(e[0]);
                covered.insert(e[1]);
            }
            let out: Vec<[u32; 2]> = adj
                .edge_faces
                .keys()
                .copied()
                .filter(|e| covered.contains(&e[0]) || covered.contains(&e[1]))
                .collect();
            change(mesh, &Found::Edges(out), Mode::Set)
        }
    }
}

/// Shrink: the selection with its outer ring taken off.
pub fn shrink(mesh: &RawMesh, kind: Kind) -> Flips {
    let adj = Adj::build(mesh);
    match kind {
        Kind::Faces => {
            let sel = selected_faces(mesh);
            let selset: HashSet<u32> = sel.iter().copied().collect();
            let inner = |v: u32| {
                !adj.on_border(v)
                    && adj
                        .vert_faces
                        .get(&v)
                        .is_some_and(|fs| fs.iter().all(|f| selset.contains(f)))
            };
            let out: Vec<u32> = sel
                .into_iter()
                .filter(|&f| mesh.face(f as usize).iter().all(|&v| inner(v)))
                .collect();
            change(mesh, &Found::Faces(out), Mode::Set)
        }
        Kind::Vertices => {
            let sel = selected_points(mesh);
            let out: Vec<u32> = sel
                .iter()
                .copied()
                .filter(|&v| {
                    !adj.on_border(v)
                        && adj
                            .vert_nbrs
                            .get(&v)
                            .is_some_and(|ns| ns.iter().all(|w| sel.contains(w)))
                })
                .collect();
            change(mesh, &Found::Points(out), Mode::Set)
        }
        Kind::Edges => {
            let selset: HashSet<[u32; 2]> = mesh.selected_edges().iter().copied().collect();
            let inner =
                |v: u32| !adj.on_border(v) && adj.edges_at(v).iter().all(|e| selset.contains(e));
            let out: Vec<[u32; 2]> = selset
                .iter()
                .copied()
                .filter(|e| inner(e[0]) && inner(e[1]))
                .collect();
            change(mesh, &Found::Edges(out), Mode::Set)
        }
    }
}

/// Select Connected: everything joined to the selection across live edges.
pub fn select_connected(mesh: &RawMesh, kind: Kind) -> Flips {
    let adj = Adj::build(mesh);
    let nv = mesh.vertex_count();
    let mut uf: Vec<u32> = (0..nv as u32).collect();
    for e in adj.edge_faces.keys() {
        union(&mut uf, e[0], e[1]);
    }
    let root: Vec<u32> = (0..nv as u32).map(|v| find(&mut uf, v)).collect();
    // Seed vertices from the current selection.
    let mut seeds: BTreeSet<u32> = BTreeSet::new();
    match kind {
        Kind::Faces => {
            for f in selected_faces(mesh) {
                seeds.extend(mesh.face(f as usize).iter().copied());
            }
        }
        Kind::Vertices => seeds = selected_points(mesh),
        Kind::Edges => {
            for e in mesh.selected_edges() {
                seeds.insert(e[0]);
                seeds.insert(e[1]);
            }
        }
    }
    let touched: HashSet<u32> = seeds
        .iter()
        .filter_map(|&v| root.get(v as usize).copied())
        .collect();
    let is_touched = |v: u32| root.get(v as usize).is_some_and(|r| touched.contains(r));
    match kind {
        Kind::Faces => {
            let out: Vec<u32> = (0..mesh.face_count())
                .filter(|&f| mesh.face_visible(f) && mesh.face(f).iter().all(|&v| is_touched(v)))
                .map(|f| f as u32)
                .collect();
            change(mesh, &Found::Faces(out), Mode::Set)
        }
        Kind::Vertices => {
            let out: Vec<u32> = adj
                .vert_nbrs
                .keys()
                .copied()
                .filter(|&v| is_touched(v))
                .collect();
            change(mesh, &Found::Points(out), Mode::Set)
        }
        Kind::Edges => {
            let out: Vec<[u32; 2]> = adj
                .edge_faces
                .keys()
                .copied()
                .filter(|e| is_touched(e[0]) && is_touched(e[1]))
                .collect();
            change(mesh, &Found::Edges(out), Mode::Set)
        }
    }
}

fn find(uf: &mut [u32], mut x: u32) -> u32 {
    while uf[x as usize] != x {
        uf[x as usize] = uf[uf[x as usize] as usize];
        x = uf[x as usize];
    }
    x
}

fn union(uf: &mut [u32], a: u32, b: u32) {
    let (ra, rb) = (find(uf, a), find(uf, b));
    if ra != rb {
        uf[ra.max(rb) as usize] = ra.min(rb);
    }
}

/// The endpoint of `e` other than `v`.
fn other(e: [u32; 2], v: u32) -> u32 {
    if e[0] == v { e[1] } else { e[0] }
}

/// The edge carrying a loop on from `cur` through vertex `v`, if exactly one.
fn loop_next(adj: &Adj, cur: [u32; 2], v: u32) -> Option<[u32; 2]> {
    let inc = adj.edges_at(v);
    let cur_faces: HashSet<u32> = adj
        .edge_faces
        .get(&cur)
        .into_iter()
        .flatten()
        .copied()
        .collect();
    match cur_faces.len() {
        // Loose edges: through a two-edge vertex.
        0 => match inc.as_slice() {
            [a, b] => Some(if *a == cur { *b } else { *a }),
            _ => None,
        },
        // Open border: the border's next edge.
        1 => {
            let border: Vec<[u32; 2]> = inc
                .into_iter()
                .filter(|e| *e != cur && adj.edge_face_count(e) == 1)
                .collect();
            match border.as_slice() {
                [b] => Some(*b),
                _ => None,
            }
        }
        // Four-edge vertex: the edge sharing no face with the one come from.
        _ => {
            if inc.len() != 4 {
                return None;
            }
            let across: Vec<[u32; 2]> = inc
                .into_iter()
                .filter(|e| {
                    *e != cur
                        && adj
                            .edge_faces
                            .get(e)
                            .is_some_and(|f| f.iter().all(|x| !cur_faces.contains(x)))
                })
                .collect();
            match across.as_slice() {
                [a] => Some(*a),
                _ => None,
            }
        }
    }
}

/// Loop Select: the edge loop through `start`, in order.
pub fn edge_loop(mesh: &RawMesh, start: [u32; 2]) -> Vec<[u32; 2]> {
    let start = edge_key(start[0], start[1]);
    let adj = Adj::build(mesh);
    if !adj.edge_faces.contains_key(&start) {
        return Vec::new();
    }
    let mut seen: BTreeSet<[u32; 2]> = BTreeSet::from([start]);
    let mut out: VecDeque<[u32; 2]> = VecDeque::from([start]);
    for (end, front) in [(1usize, false), (0usize, true)] {
        let mut cur = start;
        let mut v = start[end];
        while let Some(next) = loop_next(&adj, cur, v) {
            if !seen.insert(next) {
                break;
            }
            if front {
                out.push_front(next);
            } else {
                out.push_back(next);
            }
            v = other(next, v);
            cur = next;
        }
    }
    out.into_iter().collect()
}

/// A four-sided face of `e` other than `from`.
fn quad_across(mesh: &RawMesh, adj: &Adj, e: [u32; 2], from: Option<u32>) -> Option<u32> {
    adj.edge_faces
        .get(&e)?
        .iter()
        .copied()
        .find(|&f| Some(f) != from && mesh.face(f as usize).len() == 4)
}

/// Ring Select: the edge ring through `start` and the four-sided faces it
/// crosses, both ways round.
pub fn edge_ring(mesh: &RawMesh, start: [u32; 2]) -> (Vec<[u32; 2]>, Vec<u32>) {
    let start = edge_key(start[0], start[1]);
    let adj = Adj::build(mesh);
    let Some(first) = adj.edge_faces.get(&start).cloned() else {
        return (Vec::new(), Vec::new());
    };
    let mut edges: BTreeSet<[u32; 2]> = BTreeSet::from([start]);
    let mut faces: BTreeSet<u32> = BTreeSet::new();
    for f0 in first {
        let mut cur = start;
        let mut face = (mesh.face(f0 as usize).len() == 4).then_some(f0);
        while let Some(f) = face {
            if !faces.insert(f) {
                break;
            }
            let [a, b] = cur;
            let opp = face_edges(mesh.face(f as usize))
                .find(|e| *e != cur && e[0] != a && e[0] != b && e[1] != a && e[1] != b);
            let Some(opp) = opp else { break };
            edges.insert(opp);
            face = quad_across(mesh, &adj, opp, Some(f));
            cur = opp;
        }
    }
    (edges.into_iter().collect(), faces.into_iter().collect())
}

/// Unit Newell normal of a polygon, or zero for degenerate faces.
pub fn face_normal(mesh: &RawMesh, f: u32) -> DVec3 {
    let p = mesh.positions();
    let c = mesh.face(f as usize);
    let mut n = DVec3::ZERO;
    for i in 0..c.len() {
        let a = DVec3::from_array(p[c[i] as usize].map(f64::from));
        let b = DVec3::from_array(p[c[(i + 1) % c.len()] as usize].map(f64::from));
        n += DVec3::new(
            (a.y - b.y) * (a.z + b.z),
            (a.z - b.z) * (a.x + b.x),
            (a.x - b.x) * (a.y + b.y),
        );
    }
    n.normalize_or_zero()
}

/// Angle between unit face normals, in degrees.
pub fn fold_angle(a: DVec3, b: DVec3) -> f64 {
    a.dot(b).clamp(-1.0, 1.0).acos().to_degrees()
}

/// Select by Condition — sharp edges: interior edges whose two faces meet at
/// `degrees` or more (the angle between their normals). Suite-owned.
pub fn sharp_edges(mesh: &RawMesh, degrees: f64) -> Vec<[u32; 2]> {
    let adj = Adj::build(mesh);
    let mut out: Vec<[u32; 2]> = adj
        .edge_faces
        .iter()
        .filter(|(_, f)| f.len() == 2)
        .filter(|(_, f)| {
            let (a, b) = (face_normal(mesh, f[0]), face_normal(mesh, f[1]));
            fold_angle(a, b) >= degrees
        })
        .map(|(e, _)| *e)
        .collect();
    out.sort_unstable();
    out
}

/// Select by Condition — edges longer (or shorter) than `value` mm.
/// Suite-owned.
pub fn edges_by_length(mesh: &RawMesh, longer: bool, value: f64) -> Vec<[u32; 2]> {
    let p = mesh.positions();
    let adj = Adj::build(mesh);
    let len = |e: &[u32; 2]| {
        let a = DVec3::from_array(p[e[0] as usize].map(f64::from));
        let b = DVec3::from_array(p[e[1] as usize].map(f64::from));
        (a - b).length()
    };
    let mut out: Vec<[u32; 2]> = adj
        .edge_faces
        .keys()
        .copied()
        .filter(|e| {
            let l = len(e);
            if longer { l > value } else { l < value }
        })
        .collect();
    out.sort_unstable();
    out
}

/// Select by Condition — open border edges: an edge one live face uses.
/// Suite-owned.
pub fn border_edges(mesh: &RawMesh) -> Vec<[u32; 2]> {
    let adj = Adj::build(mesh);
    let mut out: Vec<[u32; 2]> = adj
        .edge_faces
        .iter()
        .filter(|(_, f)| f.len() == 1)
        .map(|(e, _)| *e)
        .collect();
    out.sort_unstable();
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::history::History;

    /// An `n`×`n` grid of 10 mm quads on the ground; `(n+1)²` vertices.
    fn grid(n: usize) -> RawMesh {
        let mut m = RawMesh::new("grid");
        let w = n + 1;
        for i in 0..w {
            for j in 0..w {
                m.add_vertex([i as f32 * 10.0, j as f32 * 10.0, 0.0]);
            }
        }
        let id = |i: usize, j: usize| (i * w + j) as u32;
        for i in 0..n {
            for j in 0..n {
                m.add_face(&[id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        m
    }

    fn apply(m: &mut RawMesh, flips: Flips) {
        History::default().apply(m, flips.into_edit());
    }

    fn sel(m: &mut RawMesh, found: Found) {
        let flips = change(m, &found, Mode::Set);
        apply(m, flips);
    }

    fn n_faces(m: &RawMesh) -> usize {
        (0..m.face_count()).filter(|&f| m.is_selected(f)).count()
    }
    fn n_points(m: &RawMesh) -> usize {
        (0..m.vertex_count())
            .filter(|&p| m.is_point_selected(p))
            .count()
    }

    #[test]
    fn grow_and_shrink_faces_by_a_ring() {
        let mut m = grid(3); // 9 faces; centre is face 4 (i=1, j=1).
        assert_eq!(m.face_count(), 9);
        sel(&mut m, Found::Faces(vec![4]));
        let g = grow(&m, Kind::Faces);
        apply(&mut m, g);
        assert_eq!(n_faces(&m), 9, "face step grows the centre to all nine");
        let s = shrink(&m, Kind::Faces);
        apply(&mut m, s);
        assert_eq!(n_faces(&m), 1, "shrinks back to the interior face");
        assert!(m.is_selected(4));
    }

    #[test]
    fn grow_vertices_adds_the_four_neighbours() {
        let mut m = grid(3); // interior vertex id(1,1) = 1*4+1 = 5.
        sel(&mut m, Found::Points(vec![5]));
        let g = grow(&m, Kind::Vertices);
        apply(&mut m, g);
        assert_eq!(n_points(&m), 5, "the point and its four neighbours");
    }

    #[test]
    fn select_connected_takes_the_whole_sheet() {
        let mut m = grid(3);
        sel(&mut m, Found::Faces(vec![0]));
        let c = select_connected(&m, Kind::Faces);
        apply(&mut m, c);
        assert_eq!(n_faces(&m), 9);
    }

    #[test]
    fn a_loop_runs_across_and_a_ring_round() {
        let m = grid(3);
        // A horizontal interior edge at j=1: id(1,1)=5 to id(2,1)=9.
        let l = edge_loop(&m, [5, 9]);
        assert_eq!(l.len(), 3, "a loop across a three-wide grid: {l:?}");
        // A vertical interior edge: id(1,1)=5 to id(1,2)=6.
        let (edges, faces) = edge_ring(&m, [5, 6]);
        assert_eq!(faces.len(), 3, "the ring crosses the row's three faces");
        assert_eq!(edges.len(), 4, "and the four parallel edges: {edges:?}");
    }

    #[test]
    fn shrink_on_a_sheet_drops_the_outer_ring() {
        // Whole 3×3 selected → shrink leaves only the interior face.
        let mut m = grid(3);
        let all: Vec<u32> = (0..9).collect();
        sel(&mut m, Found::Faces(all));
        let s = shrink(&m, Kind::Faces);
        apply(&mut m, s);
        assert_eq!(n_faces(&m), 1);
        assert!(m.is_selected(4));
    }

    #[test]
    fn sharp_edges_find_a_cubes_folds() {
        let m = crate::test_meshes::quad_box(10.0);
        assert_eq!(sharp_edges(&m, 30.0).len(), 12, "a cube's twelve 90° edges");
        assert!(sharp_edges(&m, 100.0).is_empty(), "none fold past 100°");
    }

    #[test]
    fn edge_length_and_borders_on_a_grid() {
        let m = grid(3); // every edge 10 mm; 24 edges, 12 on the border.
        assert_eq!(
            edges_by_length(&m, true, 5.0).len(),
            24,
            "all longer than 5"
        );
        assert!(
            edges_by_length(&m, false, 5.0).is_empty(),
            "none shorter than 5"
        );
        assert_eq!(
            edges_by_length(&m, false, 15.0).len(),
            24,
            "all shorter than 15"
        );
        assert_eq!(border_edges(&m).len(), 12, "the grid's rim");
    }
}
