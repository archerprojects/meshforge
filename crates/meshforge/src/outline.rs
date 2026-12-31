//! MeshForge — Outline and Select Inside | v1.0.0 | Thursday 31 December 2026
//!
//! **Outline** (Overwatch, Tuesday 10 November 2026): a line drawn on the
//! surface itself. Its points ([`Outline::anchors`]) are mesh points; each
//! pair is joined by the shortest way along the mesh's own edges
//! ([`path`]), so the line follows curves and round edges and stays put as
//! the view turns. Clicking near the start closes it.
//!
//! **Select Inside** ([`inside`]): the faces reachable from a clicked face
//! without crossing the line. Faces are taken whole: the line runs along
//! edges, so the mesh is never split. An outline that is not closed, or
//! has a gap (two points with no way between them along the mesh), gives
//! [`NotClosed`] instead.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};

use forge_mesh::raw::{RawMesh, edge_key};

/// Each point's live faces, for walking the mesh.
pub struct Links {
    /// Where each point's faces start in `faces`; one more than points.
    start: Vec<u32>,
    /// The faces, point by point.
    faces: Vec<u32>,
}

impl Links {
    /// Works out `mesh`'s point-to-face links.
    pub fn of(mesh: &RawMesh) -> Self {
        let mut count = vec![0u32; mesh.vertex_count() + 1];
        let live = || (0..mesh.face_count()).filter(|&f| mesh.is_live(f));
        for f in live() {
            for &v in mesh.face(f) {
                count[v as usize + 1] += 1;
            }
        }
        for i in 1..count.len() {
            count[i] += count[i - 1];
        }
        let mut fill = count.clone();
        let mut faces = vec![0u32; count[count.len() - 1] as usize];
        for f in live() {
            for &v in mesh.face(f) {
                faces[fill[v as usize] as usize] = f as u32;
                fill[v as usize] += 1;
            }
        }
        Self {
            start: count,
            faces,
        }
    }

    /// Point `v`'s live faces.
    fn faces(&self, v: u32) -> &[u32] {
        let v = v as usize;
        self.start
            .get(v..v + 2)
            .map_or(&[], |s| &self.faces[s[0] as usize..s[1] as usize])
    }
}

/// A heap entry: estimated length, point.
#[derive(PartialEq)]
struct Step(f64, u32);

impl Eq for Step {}

impl Ord for Step {
    fn cmp(&self, other: &Self) -> Ordering {
        // Shortest first.
        other.0.total_cmp(&self.0).then(other.1.cmp(&self.1))
    }
}

impl PartialOrd for Step {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// The shortest way from point `from` to point `to` along the mesh's
/// edges, both ends included; `None` if they are on separate pieces.
pub fn path(mesh: &RawMesh, links: &Links, from: u32, to: u32) -> Option<Vec<u32>> {
    let p = mesh.positions();
    let dist = |a: u32, b: u32| {
        let (a, b) = (p[a as usize], p[b as usize]);
        let d = |i: usize| f64::from(a[i]) - f64::from(b[i]);
        (d(0) * d(0) + d(1) * d(1) + d(2) * d(2)).sqrt()
    };
    let mut best: HashMap<u32, (f64, u32)> = HashMap::from([(from, (0.0, from))]);
    let mut heap = BinaryHeap::from([Step(dist(from, to), from)]);
    let mut done = HashSet::new();
    while let Some(Step(_, v)) = heap.pop() {
        if v == to {
            let mut way = vec![to];
            let mut at = to;
            while at != from {
                at = best[&at].1;
                way.push(at);
            }
            way.reverse();
            return Some(way);
        }
        if !done.insert(v) {
            continue;
        }
        let here = best[&v].0;
        for &f in links.faces(v) {
            let corners = mesh.face(f as usize);
            let n = corners.len();
            let Some(i) = corners.iter().position(|&c| c == v) else {
                continue;
            };
            for w in [corners[(i + 1) % n], corners[(i + n - 1) % n]] {
                let length = here + dist(v, w);
                if best.get(&w).is_none_or(|b| length < b.0) {
                    best.insert(w, (length, v));
                    heap.push(Step(length + dist(w, to), w));
                }
            }
        }
    }
    None
}

/// Select Inside on an outline that is not closed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NotClosed;

/// The faces reachable from face `seed` without crossing an edge of
/// `line`.
pub fn inside(mesh: &RawMesh, links: &Links, line: &HashSet<[u32; 2]>, seed: u32) -> Vec<u32> {
    let mut seen = HashSet::from([seed]);
    let mut todo = vec![seed];
    let mut found = Vec::new();
    while let Some(f) = todo.pop() {
        found.push(f);
        let corners = mesh.face(f as usize);
        let n = corners.len();
        for i in 0..n {
            let (a, b) = (corners[i], corners[(i + 1) % n]);
            if line.contains(&edge_key(a, b)) {
                continue;
            }
            for &g in links.faces(a) {
                if g != f && mesh.face(g as usize).contains(&b) && seen.insert(g) {
                    todo.push(g);
                }
            }
        }
    }
    found.sort_unstable();
    found
}

/// An outline on the surface.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Outline {
    /// Its points, in order: mesh points.
    pub anchors: Vec<u32>,
    /// The way from each point to the next (the last to the first when
    /// closed), both ends included; `None` where there is no way.
    pub paths: Vec<Option<Vec<u32>>>,
    /// Joined back to its first point.
    pub closed: bool,
}

impl Outline {
    /// How many joins there are: one fewer than points, or as many when
    /// closed.
    fn joins(&self) -> usize {
        match (self.closed, self.anchors.len()) {
            (_, 0) => 0,
            (true, n) => n,
            (false, n) => n - 1,
        }
    }

    /// Works the joins out again.
    fn rejoin(&mut self, mesh: &RawMesh, links: &Links, which: &[usize]) {
        self.paths.resize(self.joins(), None);
        let n = self.anchors.len();
        for &j in which {
            if j < self.paths.len() {
                let (a, b) = (self.anchors[j], self.anchors[(j + 1) % n]);
                self.paths[j] = path(mesh, links, a, b);
            }
        }
    }

    /// Adds point `v` at the end, unless it is the last point already.
    pub fn push(&mut self, mesh: &RawMesh, links: &Links, v: u32) {
        if self.closed || self.anchors.last() == Some(&v) {
            return;
        }
        self.anchors.push(v);
        let j = self.joins().saturating_sub(1);
        self.rejoin(mesh, links, &[j]);
    }

    /// Joins the last point back to the first; needs three points.
    pub fn close(&mut self, mesh: &RawMesh, links: &Links) -> bool {
        if self.closed || self.anchors.len() < 3 {
            return false;
        }
        self.closed = true;
        let j = self.joins() - 1;
        self.rejoin(mesh, links, &[j]);
        true
    }

    /// Moves point `i` to mesh point `v`.
    pub fn move_to(&mut self, mesh: &RawMesh, links: &Links, i: usize, v: u32) {
        if i >= self.anchors.len() || self.anchors[i] == v {
            return;
        }
        self.anchors[i] = v;
        let n = self.anchors.len();
        self.rejoin(mesh, links, &[(i + n - 1) % n, i]);
    }

    /// Adds point `v` in join `j`, between its two ends.
    pub fn insert(&mut self, mesh: &RawMesh, links: &Links, j: usize, v: u32) {
        if j >= self.joins() {
            return;
        }
        self.anchors.insert(j + 1, v);
        self.paths.insert(j + 1, None);
        self.rejoin(mesh, links, &[j, j + 1]);
    }

    /// Deletes point `i`. An outline left with fewer than three points
    /// opens again.
    pub fn remove(&mut self, mesh: &RawMesh, links: &Links, i: usize) {
        if i >= self.anchors.len() {
            return;
        }
        self.anchors.remove(i);
        if self.anchors.len() < 3 {
            self.closed = false;
        }
        self.paths.clear();
        let all: Vec<usize> = (0..self.joins()).collect();
        self.rejoin(mesh, links, &all);
    }

    /// Every point the line runs through, join by join.
    pub fn lines(&self) -> impl Iterator<Item = &[u32]> {
        self.paths.iter().flatten().map(Vec::as_slice)
    }

    /// The line's edges, if it is closed with no gap.
    pub fn edges(&self) -> Result<HashSet<[u32; 2]>, NotClosed> {
        if !self.closed || self.paths.iter().any(Option::is_none) {
            return Err(NotClosed);
        }
        Ok(self
            .lines()
            .flat_map(|w| w.windows(2).map(|e| edge_key(e[0], e[1])))
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit cube of 6 quads; points 0–3 at z 0, 4–7 at z 1.
    fn cube() -> RawMesh {
        let mut m = RawMesh::new("cube");
        for z in [0.0, 1.0] {
            for (x, y) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
                m.add_vertex([x, y, z]);
            }
        }
        for f in [
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ] {
            m.add_face(&f);
        }
        m
    }

    #[test]
    fn a_closed_loop_round_a_box_selects_one_side() {
        let m = cube();
        let links = Links::of(&m);
        // Round the box's middle: the bottom's four points.
        let mut o = Outline::default();
        for v in [0, 1, 2, 3] {
            o.push(&m, &links, v);
        }
        assert!(o.close(&m, &links));
        let line = o.edges().expect("closed");
        assert_eq!(line.len(), 4);
        // From the bottom face it keeps to itself; from the top it takes
        // the other five.
        assert_eq!(inside(&m, &links, &line, 0), vec![0]);
        assert_eq!(inside(&m, &links, &line, 1), vec![1, 2, 3, 4, 5]);
    }

    #[test]
    fn a_gap_in_the_loop_is_not_closed() {
        let mut m = cube();
        // A loose triangle, on its own piece.
        let a = m.add_vertex([5.0, 0.0, 0.0]);
        let b = m.add_vertex([6.0, 0.0, 0.0]);
        let c = m.add_vertex([5.0, 1.0, 0.0]);
        m.add_face(&[a, b, c]);
        let links = Links::of(&m);
        let mut o = Outline::default();
        o.push(&m, &links, 0);
        assert_eq!(o.edges(), Err(NotClosed));
        o.push(&m, &links, 2);
        o.push(&m, &links, a);
        assert!(o.close(&m, &links));
        assert_eq!(o.edges(), Err(NotClosed));
    }

    #[test]
    fn the_path_keeps_to_edges() {
        let m = cube();
        let links = Links::of(&m);
        let way = path(&m, &links, 0, 6).expect("one piece");
        assert_eq!(way.len(), 4);
        assert_eq!((way[0], way[3]), (0, 6));
        let edges = forge_mesh::selection::live_edges(&m);
        assert!(
            way.windows(2)
                .all(|e| edges.contains(&edge_key(e[0], e[1])))
        );
    }

    #[test]
    fn points_move_add_and_go() {
        let m = cube();
        let links = Links::of(&m);
        let mut o = Outline::default();
        for v in [0, 1, 2] {
            o.push(&m, &links, v);
        }
        o.close(&m, &links);
        o.insert(&m, &links, 2, 3);
        assert_eq!(o.anchors, vec![0, 1, 2, 3]);
        assert_eq!(o.edges().map(|e| e.len()), Ok(4));
        o.move_to(&m, &links, 3, 7);
        let to_seven = o.paths[2].as_deref().expect("a way");
        assert_eq!((to_seven[0], to_seven[to_seven.len() - 1]), (2, 7));
        assert_eq!(
            o.paths[3].as_deref().map(|w| (w[0], w[w.len() - 1])),
            Some((7, 0))
        );
        o.remove(&m, &links, 3);
        o.remove(&m, &links, 2);
        assert!(!o.closed);
        assert_eq!(o.paths.len(), 1);
    }
}
